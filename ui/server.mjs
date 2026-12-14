import { createReadStream, existsSync, mkdirSync, statSync } from 'node:fs';
import { createServer } from 'node:http';
import { spawn } from 'node:child_process';
import { randomUUID } from 'node:crypto';
import { dirname, extname, join, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';
import { createInterface } from 'node:readline';
import { TetraDecoder } from './tetra.mjs';
import { TetraSearch, searchCenters } from './tetra-search.mjs';

const uiDirectory = fileURLToPath(new URL('.', import.meta.url));
const projectRoot = resolve(uiDirectory, '..');
const receiverBinary = process.env.RTL_UNIVERSAL_BIN || join(projectRoot, 'rtl-universal');
const rtlPowerBinary = process.env.RTL_POWER_BIN || 'rtl_power';
const tetraBinary = process.env.RTL_TETRA_BIN || join(projectRoot, 'build/tetra/rtl-tetra');
const host = process.env.RTL_UI_HOST || '127.0.0.1';
const port = Number.parseInt(process.env.RTL_UI_PORT || '4173', 10);

const clients = new Set();
const artifacts = new Map();
let activeSession = null;
let sessionTransition = Promise.resolve();
const stoppedRecording = Object.freeze({ active: false, path: '', format: '', bytes: 0 });
let currentState = {
  mode: 'idle',
  status: 'stopped',
  sessionId: null,
  manualGain: false,
  gainDb: 20,
  appliedGainDb: null,
  audioRecording: { ...stoppedRecording },
  iqRecording: { ...stoppedRecording },
};

const contentTypes = {
  '.html': 'text/html; charset=utf-8',
  '.css': 'text/css; charset=utf-8',
  '.js': 'text/javascript; charset=utf-8',
  '.json': 'application/json; charset=utf-8',
  '.ppm': 'image/x-portable-pixmap',
};

function sendJson(response, status, value) {
  const body = JSON.stringify(value);
  response.writeHead(status, {
    'Content-Type': 'application/json; charset=utf-8',
    'Content-Length': Buffer.byteLength(body),
    'Cache-Control': 'no-store',
  });
  response.end(body);
}

function broadcast(value) {
  const payload = `data: ${JSON.stringify(value)}\n\n`;
  for (const response of clients) {
    if (value.payload?.event === 'audio' && response.writableLength > 262144) continue;
    response.write(payload);
  }
}

function updateState(patch) {
  currentState = { ...currentState, ...patch };
  currentState.liveConfig = activeSession?.kind === 'live' ? { ...activeSession.config } : null;
  currentState.tetraSearch = activeSession?.tetraSearchState || null;
  broadcast({ type: 'state', ...currentState });
}

async function readJsonBody(request) {
  const chunks = [];
  let length = 0;
  for await (const chunk of request) {
    length += chunk.length;
    if (length > 1024 * 1024) throw new Error('Request body too large');
    chunks.push(chunk);
  }
  if (chunks.length === 0) return {};
  return JSON.parse(Buffer.concat(chunks).toString('utf8'));
}

function finiteNumber(value, name, minimum, maximum) {
  const parsed = Number(value);
  if (!Number.isFinite(parsed) || parsed < minimum || parsed > maximum) {
    throw new Error(`${name} must be between ${minimum} and ${maximum}`);
  }
  return parsed;
}

function integerNumber(value, name, minimum, maximum) {
  const parsed = finiteNumber(value, name, minimum, maximum);
  if (!Number.isInteger(parsed)) throw new Error(`${name} must be an integer`);
  return parsed;
}

function optionalText(value, fallback = '') {
  if (value === undefined || value === null) return fallback;
  return String(value).trim();
}

const recordingFormats = {
  audio: new Set(['wav-s16', 'wav-f32', 's16le', 'f32le']),
  iq: new Set(['cu8', 'cs16le', 'cf32le', 'wav-iq-s16', 'sigmf-cu8']),
};

const recordingExtensions = {
  'wav-s16': '.wav',
  'wav-f32': '.wav',
  s16le: '.s16',
  f32le: '.f32',
  cu8: '.cu8',
  cs16le: '.cs16',
  cf32le: '.cf32',
  'wav-iq-s16': '.wav',
  'sigmf-cu8': '.sigmf-data',
};

function prepareRecording(kind, requestedFormat, requestedPath) {
  const format = optionalText(requestedFormat,
    kind === 'audio' ? 'wav-s16' : 'cu8').toLowerCase();
  if (!recordingFormats[kind]?.has(format)) {
    throw new Error(kind === 'audio'
      ? 'Audio format must be wav-s16, wav-f32, s16le or f32le'
      : 'IQ format must be cu8, cs16le, cf32le, wav-iq-s16 or sigmf-cu8');
  }
  let path = optionalText(requestedPath);
  if (/[\x00\r\n]/.test(path) || path.length > 3500) {
    throw new Error('Invalid recording path');
  }
  if (!path) {
    const timestamp = new Date().toISOString().replaceAll(':', '-').replaceAll('.', '-');
    path = join('registrazioni', `${kind}-${timestamp}${recordingExtensions[format]}`);
  }
  path = resolve(projectRoot, path);
  mkdirSync(dirname(path), { recursive: true });
  return { format, path };
}

function attachLineReader(stream, handler) {
  if (!stream) return;
  const lines = createInterface({ input: stream, crlfDelay: Infinity });
  lines.on('line', handler);
}

function registerArtifact(event) {
  if (event?.protocol !== 'sstv' || event?.event !== 'image-saved' || !event.path) return event;
  const path = resolve(String(event.path));
  if (!existsSync(path)) return event;
  const id = randomUUID();
  artifacts.set(id, path);
  return { ...event, artifact_url: `/api/artifacts/${id}` };
}

function waitForChildExit(child, timeoutMs) {
  if (child.exitCode !== null || child.signalCode !== null) {
    return Promise.resolve(true);
  }
  return new Promise((resolveExit) => {
    let settled = false;
    const finish = (exited) => {
      if (settled) return;
      settled = true;
      clearTimeout(timer);
      child.off('exit', onExit);
      resolveExit(exited);
    };
    const onExit = () => finish(true);
    const timer = setTimeout(() => finish(false), timeoutMs);
    child.once('exit', onExit);
  });
}

async function terminateChild(child) {
  if (child.exitCode !== null || child.signalCode !== null) return true;
  child.kill('SIGINT');
  if (await waitForChildExit(child, 1500)) return true;
  child.kill('SIGTERM');
  if (await waitForChildExit(child, 750)) return true;
  child.kill('SIGKILL');
  return waitForChildExit(child, 500);
}

function queueSessionTransition(action) {
  const transition = sessionTransition.then(action, action);
  sessionTransition = transition.catch(() => {});
  return transition;
}

async function stopActive(reason = 'user') {
  const session = activeSession;
  if (!session) {
    updateState({
      mode: 'idle',
      status: 'stopped',
      sessionId: null,
      audioRecording: { ...stoppedRecording },
      iqRecording: { ...stoppedRecording },
    });
    return;
  }
  activeSession = null;
  session.stopping = true;
  session.tetraSearch?.stop('session-stopped');
  await session.tetra?.stop();
  updateState({ status: 'stopping', sessionId: null });
  broadcast({ type: 'diagnostic', level: 'info', message: `Stopping ${session.kind} session (${reason})` });

  if (!await terminateChild(session.child)) {
    broadcast({
      type: 'diagnostic',
      level: 'error',
      message: `${session.kind} session did not exit after SIGKILL`,
    });
  }
  updateState({
    mode: 'idle',
    status: 'stopped',
    sessionId: null,
    audioRecording: { ...stoppedRecording },
    iqRecording: { ...stoppedRecording },
  });
}

function trackChild(child, session) {
  child.on('error', (error) => {
    session.tetraSearch?.stop('receiver-error');
    void session.tetra?.stop();
    broadcast({ type: 'diagnostic', level: 'error', message: error.message });
    if (activeSession?.id === session.id) {
      activeSession = null;
      updateState({
        mode: 'idle',
        status: 'error',
        sessionId: null,
        audioRecording: { ...stoppedRecording },
        iqRecording: { ...stoppedRecording },
      });
    }
  });
  child.on('exit', (code, signal) => {
    session.tetraSearch?.stop('receiver-exit');
    void session.tetra?.stop();
    broadcast({
      type: 'process_exit',
      sessionId: session.id,
      kind: session.kind,
      code,
      signal,
      expected: session.stopping,
    });
    if (activeSession?.id === session.id) {
      activeSession = null;
      updateState({
        mode: 'idle',
        status: code === 0 ? 'complete' : 'error',
        sessionId: null,
        audioRecording: { ...stoppedRecording },
        iqRecording: { ...stoppedRecording },
        ...(session.kind === 'scan' && code === 0 ? { progress: 1 } : {}),
      });
    }
  });
}

async function startLive(config) {
  if (!existsSync(receiverBinary)) {
    throw new Error(`Receiver binary not found at ${receiverBinary}; run make first`);
  }
  const protocol = optionalText(config.protocol, 'voice').toLowerCase();
  if (!['voice', 'adsb', 'ais', 'sonde', 'sstv', 'tetra'].includes(protocol)) {
    throw new Error('Unsupported live protocol');
  }
  if (protocol === 'tetra' && !existsSync(tetraBinary)) {
    throw new Error('Decoder TETRA non installato: esegui make tetra e riavvia Live');
  }
  const tetraSlot = integerNumber(config.tetraSlot ?? 0, 'TETRA slot', 0, 4);
  const defaults = { voice: 145.5, adsb: 1090, ais: 162, sonde: 403, sstv: 145.8, tetra: 391.85 };
  const frequencyMhz = finiteNumber(config.frequencyMhz ?? defaults[protocol], 'frequency', 10, 1766);
  const fftSize = integerNumber(config.fftSize ?? 1024, 'FFT size', 256, 4096);
  if ((fftSize & (fftSize - 1)) !== 0) throw new Error('FFT size must be a power of two');
  const fps = finiteNumber(config.fps ?? 30, 'spectrum FPS', 1, 60);
  const device = optionalText(config.device, '0');
  const manualGain = Boolean(config.manualGain);
  const gainDb = integerNumber(config.gainDb ?? 20, 'gain', 0, 50);
  const args = [
    '--mode', protocol,
    '--freq', String(frequencyMhz),
    '--device', device,
    '--output', 'json',
    '--stats', '1',
    '--spectrum',
    '--spectrum-fd', '3',
    '--control-fd', '4',
    '--fft-size', String(fftSize),
    '--spectrum-fps', String(fps),
  ];

  if (manualGain) args.push('--gain', String(gainDb));
  const ppm = integerNumber(config.ppm ?? 0, 'PPM', -200, 200);
  if (ppm !== 0) args.push('--ppm', String(ppm));
  const tunerBandwidth = integerNumber(config.tunerBandwidth ?? 0, 'tuner bandwidth', 0, 3200000);
  if (tunerBandwidth > 0) args.push('--bw', String(tunerBandwidth));

  if (protocol === 'tetra') {
    args.push('--tetra-iq-fd', '5');
  } else if (protocol === 'voice') {
    const demod = optionalText(config.demod, 'fm').toLowerCase();
    if (!['fm', 'am'].includes(demod)) throw new Error('Voice demodulation must be FM or AM');
    const sampleRate = integerNumber(config.sampleRate ?? 2400000, 'sample rate', 225001, 3200000);
    const filterWidth = integerNumber(config.filterWidth ?? 15000, 'filter width', 1000, sampleRate - 1);
    args.push('--demod', demod, '--sample-rate', String(sampleRate));
    args.push('--filter-width', String(filterWidth), '--filter-type', optionalText(config.filterType, 'iir'));
    if (config.squelchEnabled) {
      args.push('--squelch', String(finiteNumber(config.squelchDbfs ?? -30, 'squelch', -120, 0)));
    } else {
      args.push('--squelch', 'off');
    }
  } else if (protocol === 'ais') {
    const channel = optionalText(config.aisChannel, 'both');
    if (!['both', 'A', 'B'].includes(channel)) throw new Error('AIS channel must be both, A or B');
    args.push('--ais-channel', channel);
  } else if (protocol === 'adsb') {
    const haveLatitude = config.latitude !== '' && config.latitude !== undefined;
    const haveLongitude = config.longitude !== '' && config.longitude !== undefined;
    if (haveLatitude !== haveLongitude) throw new Error('ADS-B latitude and longitude must be supplied together');
    if (haveLatitude) {
      args.push('--lat', String(finiteNumber(config.latitude, 'latitude', -90, 90)));
      args.push('--lon', String(finiteNumber(config.longitude, 'longitude', -180, 180)));
    }
  } else if (protocol === 'sstv') {
    const mode = optionalText(config.sstvMode, 'auto');
    if (!['auto', 'pd120', 'martin-m1'].includes(mode)) throw new Error('Invalid SSTV mode');
    args.push('--sstv-mode', mode);
    const saveDirectory = optionalText(config.saveDirectory, 'immagini-sstv');
    args.push('--save-dir', saveDirectory);
  }

  await stopActive('switch-to-live');
  const child = spawn(receiverBinary, args, {
    cwd: projectRoot,
    stdio: ['ignore', 'pipe', 'pipe', 'pipe', 'pipe', ...(protocol === 'tetra' ? ['pipe'] : [])],
  });
  const session = {
    id: randomUUID(),
    kind: 'live',
    child,
    control: child.stdio[4],
    stopping: false,
    config: {
      ...config,
      protocol,
      frequencyMhz,
      channelFrequencyMhz: frequencyMhz,
      manualGain,
      gainDb,
      appliedGainDb: null,
      tetraSlot,
    },
  };
  activeSession = session;
  if (protocol === 'tetra') {
    session.tetraCenterHz = Math.round(frequencyMhz * 1e6);
    session.tetraCarrierHz = session.tetraCenterHz;
    session.tetra = new TetraDecoder({
      binary: tetraBinary, source: child.stdio[5],
      onPayload: (payload) => {
        if (activeSession !== session || session.stopping) return;
        if (payload.event === 'status' || payload.event === 'reset') session.tetraStatus = payload;
        session.tetraSearch?.onPayload(payload);
        broadcast({ type: 'decoder', sessionId: session.id, payload });
      },
      onError: (error) => {
        if (activeSession !== session || session.stopping) return;
        session.tetraSearch?.stop('decoder-error');
        broadcast({ type: 'diagnostic', level: 'error', message: error.message });
        void queueSessionTransition(async () => {
          if (activeSession !== session) return;
          await stopActive('tetra-decoder-error');
          updateState({ status: 'error' });
        });
      },
      onDiagnostic: (message) => broadcast({ type: 'diagnostic', level: 'error', message }),
    });
    void session.tetra.retune({ centerHz: Math.round(frequencyMhz * 1e6),
      carrierHz: Math.round(frequencyMhz * 1e6), slot: tetraSlot });
  }
  trackChild(child, session);

  attachLineReader(child.stdout, (line) => {
    const trimmed = line.trim();
    if (!trimmed) return;
    try {
      const payload = registerArtifact(JSON.parse(trimmed));
      broadcast({ type: 'decoder', sessionId: session.id, payload });
    } catch {
      broadcast({ type: 'diagnostic', level: 'info', source: 'receiver', message: trimmed });
    }
  });
  attachLineReader(child.stderr, (line) => {
    const trimmed = line.trim();
    if (!trimmed) return;
    const squelchStatus = trimmed.match(/channel=([-+\d.]+) dBFS squelch_threshold=([-+\d.]+) dBFS squelch=(open|closed)/);
    if (squelchStatus) {
      broadcast({
        type: 'receiver_status',
        sessionId: session.id,
        channel_dbfs: Number(squelchStatus[1]),
        squelch_threshold_dbfs: Number(squelchStatus[2]),
        squelch_open: squelchStatus[3] === 'open',
      });
    }
    const tuned = trimmed.match(/\[CONTROL] event=tuned frequency_hz=(\d+)/);
    if (tuned) {
      session.tetraCenterHz = Number(tuned[1]);
      session.tetraCarrierHz = Number(tuned[1]);
      if (session.tetra) completeTetraTune(session, Number(tuned[1]), Number(tuned[1]));
      broadcast({ type: 'tuned', sessionId: session.id, frequency_hz: Number(tuned[1]) });
    }
    const channel = trimmed.match(/\[CONTROL] event=channel frequency_hz=(\d+) center_hz=(\d+) offset_hz=([-+\d.]+)/);
    if (channel) {
      session.tetraCenterHz = Number(channel[2]);
      session.tetraCarrierHz = Number(channel[1]);
      if (session.tetra) completeTetraTune(session, Number(channel[2]), Number(channel[1]));
      broadcast({
        type: 'channel_tuned',
        sessionId: session.id,
        frequency_hz: Number(channel[1]),
        center_hz: Number(channel[2]),
        offset_hz: Number(channel[3]),
      });
    }
    const gainChanged = trimmed.match(/\[(?:CONTROL|RX)] event=gain mode=(auto|manual)(?: requested_db=(\d+) applied_db=([-+\d.]+))?/);
    if (session.tetra && /\[CONTROL] event=(?:tune|channel)-failed/.test(trimmed)) {
      session.pendingSearchTune?.finish(new Error('Il ricevitore ha rifiutato la sintonia TETRA'));
      session.config.frequencyMhz = session.tetraCenterHz / 1e6;
      session.config.channelFrequencyMhz = session.tetraCarrierHz / 1e6;
      void session.tetra.retune({ centerHz: session.tetraCenterHz,
        carrierHz: session.tetraCarrierHz, slot: session.config.tetraSlot });
      updateState({ frequencyMhz: session.config.frequencyMhz,
        channelFrequencyMhz: session.config.channelFrequencyMhz });
    }
    if (gainChanged) {
      const manualGain = gainChanged[1] === 'manual';
      const gainDb = manualGain ? Number(gainChanged[2]) : Number(session.config.gainDb ?? 20);
      const appliedGainDb = manualGain ? Number(gainChanged[3]) : null;
      session.config.manualGain = manualGain;
      session.config.gainDb = gainDb;
      session.config.appliedGainDb = appliedGainDb;
      session.pendingGain = null;
      updateState({ manualGain, gainDb, appliedGainDb, gainError: '' });
    }
    const gainPending = trimmed.match(/\[CONTROL] event=gain-pending mode=(auto|manual) requested_db=(\d+)/);
    if (gainPending) {
      const manualGain = gainPending[1] === 'manual';
      const gainDb = Number(gainPending[2]);
      session.config.manualGain = manualGain;
      session.config.gainDb = gainDb;
      session.config.appliedGainDb = null;
      session.pendingGain = null;
      updateState({ manualGain, gainDb, appliedGainDb: null, gainError: '' });
    }
    const gainFailed = trimmed.match(/\[(?:CONTROL|RX)] event=gain-failed mode=(auto|manual)(?: .*reason=([^ ]+)| .*stage=([^ ]+) error=(-?\d+))?/);
    if (gainFailed) {
      const previous = session.pendingGain;
      session.pendingGain = null;
      if (previous) {
        session.config.manualGain = previous.manualGain;
        session.config.gainDb = previous.gainDb;
        session.config.appliedGainDb = previous.appliedGainDb;
        updateState({
          manualGain: previous.manualGain,
          gainDb: previous.gainDb,
          appliedGainDb: previous.appliedGainDb,
          gainError: 'Il tuner ha rifiutato la modifica del gain',
        });
      }
      broadcast({
        type: 'gain_failed',
        sessionId: session.id,
        message: 'Il tuner ha rifiutato la modifica del gain',
      });
    }
    const recordingFailed = trimmed.match(/\[CONTROL] event=record-failed kind=(audio|iq)/);
    if (recordingFailed) {
      const key = recordingFailed[1] === 'audio' ? 'audioRecording' : 'iqRecording';
      updateState({
        [key]: {
          ...currentState[key],
          active: false,
          stopping: false,
          error: 'Cannot start recording; check the destination path',
        },
      });
    }
    const recordingStopped = trimmed.match(/\[CONTROL] event=record-stopped kind=(audio|iq) bytes=(\d+) status=(\S+)/);
    if (recordingStopped) {
      const key = recordingStopped[1] === 'audio' ? 'audioRecording' : 'iqRecording';
      updateState({
        [key]: {
          ...currentState[key],
          active: false,
          stopping: false,
          bytes: Number(recordingStopped[2]),
          error: recordingStopped[3] === 'ok' ? '' : 'Recording ended with a write error',
        },
      });
    }
    broadcast({ type: 'diagnostic', level: /error|failed|invalid/i.test(trimmed) ? 'error' : 'info', source: 'receiver', message: trimmed });
  });
  attachLineReader(child.stdio[3], (line) => {
    try {
      const payload = JSON.parse(line);
      session.tetraSearch?.onSpectrum(payload);
      if (!session.seenSpectrum) {
        session.seenSpectrum = true;
        session.startPendingSearchTune?.();
        updateState({
          mode: 'live',
          status: 'receiving',
          sessionId: session.id,
          protocol,
          frequencyMhz,
          channelFrequencyMhz: session.config.channelFrequencyMhz,
          manualGain: session.config.manualGain,
          gainDb: session.config.gainDb,
          appliedGainDb: session.config.appliedGainDb,
          filterWidth: protocol === 'voice' ? Number(session.config.filterWidth || 15000) : null,
          filterType: protocol === 'voice' ? String(session.config.filterType || 'iir') : null,
          audioRecording: currentState.audioRecording,
          iqRecording: currentState.iqRecording,
        });
      }
      broadcast({ ...payload, sessionId: session.id });
    } catch {
      broadcast({ type: 'diagnostic', level: 'error', message: 'Invalid spectrum frame from receiver' });
    }
  });

  updateState({
    mode: 'live',
    status: 'starting',
    sessionId: session.id,
    protocol,
    frequencyMhz,
    channelFrequencyMhz: frequencyMhz,
    manualGain,
    gainDb,
    appliedGainDb: null,
    filterWidth: protocol === 'voice' ? Number(session.config.filterWidth || 15000) : null,
    filterType: protocol === 'voice' ? String(session.config.filterType || 'iir') : null,
    audioRecording: { ...stoppedRecording },
    iqRecording: { ...stoppedRecording },
  });
  return { sessionId: session.id, args };
}

function writeLiveControl(command) {
  const session = activeSession;
  if (!session || session.kind !== 'live' || !session.control?.writable) {
    throw new Error('No active Live session');
  }
  session.control.write(`${command}\n`);
  return session;
}

function completeTetraTune(session, centerHz, carrierHz) {
  const pending = session.pendingSearchTune;
  const matches = pending && pending.centerHz === centerHz && pending.carrierHz === carrierHz;
  void session.tetra.retune({ centerHz, carrierHz, slot: session.config.tetraSlot,
    grant: matches ? pending.grant : null }).then(() => {
    if (matches && session.pendingSearchTune === pending) {
      pending.finish(null, { generation: session.tetra.generation });
    }
  });
}

function tuneForTetraSearch(session, { centerHz, carrierHz, grant, signal }) {
  if (activeSession !== session || session.stopping || signal.aborted) {
    return Promise.reject(new Error('Ricerca TETRA annullata'));
  }
  const currentCenter = session.tetraCenterHz;
  centerHz ??= Math.abs(carrierHz - currentCenter) <= 1100000 ? currentCenter : carrierHz;
  return new Promise((resolveTune, rejectTune) => {
    const pending = { centerHz, carrierHz, grant };
    const cancel = () => pending.finish(new Error('Ricerca TETRA annullata'));
    const timer = setTimeout(() => pending.finish(new Error('Nessuna conferma di sintonia dal ricevitore')), 5000);
    pending.finish = (error, value) => {
      if (session.pendingSearchTune !== pending) return;
      session.pendingSearchTune = null;
      session.startPendingSearchTune = null;
      clearTimeout(timer);
      signal.removeEventListener('abort', cancel);
      if (error) rejectTune(error); else resolveTune(value);
    };
    session.pendingSearchTune = pending;
    signal.addEventListener('abort', cancel, { once: true });
    const sendTune = () => {
      if (session.pendingSearchTune !== pending || signal.aborted) return;
      try {
        if (centerHz !== currentCenter) {
          // A center change places this candidate at the center. Sweep centers
          // and out-of-span traffic grants both use this case.
          pending.carrierHz = centerHz;
          tuneLive({ frequencyMhz: centerHz / 1e6 }, { fromSearch: true });
        } else {
          selectLiveChannel({ frequencyMhz: carrierHz / 1e6 }, { fromSearch: true });
        }
      } catch (error) { pending.finish(error); }
    };
    if (session.seenSpectrum) sendTune();
    else session.startPendingSearchTune = sendTune;
  });
}

function setTetraSearch(config) {
  const session = activeSession;
  if (!session?.tetra || session.stopping) throw new Error('Avvia prima una sessione Live TETRA');
  if (config.action === 'stop') {
    session.tetraSearch?.stop('user');
    return session.tetraSearch?.snapshot() || { status: 'stopped', running: false };
  }
  if (config.action !== 'start') throw new Error('Azione di ricerca TETRA non valida');
  const startHz = Math.round(finiteNumber(config.startMhz ?? 390, 'inizio ricerca', 10, 1766) * 1e6);
  const endHz = Math.round(finiteNumber(config.endMhz ?? 395, 'fine ricerca', 10, 1766) * 1e6);
  const dwellMs = integerNumber(config.dwellSeconds ?? 8, 'tempo per canale', 3, 30) * 1000;
  searchCenters(startHz, endHz);
  session.tetraSearch?.stop('replaced');
  session.config.tetraSlot = 0;
  session.config.tetraSearchStartMhz = startHz / 1e6;
  session.config.tetraSearchEndMhz = endHz / 1e6;
  session.config.tetraSearchDwell = dwellMs / 1000;
  session.tetraSearch = new TetraSearch({ startHz, endHz, dwellMs,
    sweepMs: Math.max(900, 2000 / Number(session.config.fps || 30)),
    tune: (options) => tuneForTetraSearch(session, options),
    publish: (snapshot) => {
      if (activeSession !== session || session.stopping) return;
      session.tetraSearchState = snapshot;
      currentState.tetraSearch = snapshot;
      broadcast({ type: 'tetra_search', sessionId: session.id, payload: snapshot });
    },
  });
  updateState({});
  session.tetraSearch.start();
  return session.tetraSearch.snapshot();
}

function tuneLive(config, { fromSearch = false } = {}) {
  const frequencyMhz = finiteNumber(config.frequencyMhz, 'frequency', 10, 1766);
  const session = writeLiveControl(`TUNE ${Math.round(frequencyMhz * 1e6)}`);
  if (!fromSearch) session.tetraSearch?.stop('manual-tune');
  session.tetra?.suspend();
  session.config.frequencyMhz = frequencyMhz;
  session.config.channelFrequencyMhz = frequencyMhz;
  updateState({
    mode: 'live',
    status: 'receiving',
    sessionId: session.id,
    protocol: session.config.protocol,
    frequencyMhz,
    channelFrequencyMhz: frequencyMhz,
  });
  return { sessionId: session.id, frequencyMhz };
}

function liveSampleRate(config) {
  if (config.protocol === 'voice') return Number(config.sampleRate || 2_400_000);
  return {
    adsb: 2_000_000,
    ais: 2_400_000,
    sonde: 240_000,
    sstv: 240_000,
  }[config.protocol] || 2_400_000;
}

function selectLiveChannel(config, { fromSearch = false } = {}) {
  const frequencyMhz = finiteNumber(config.frequencyMhz, 'channel frequency', 10, 1766);
  const session = activeSession;
  if (!session || session.kind !== 'live') throw new Error('No active Live session');
  if (!fromSearch) session.tetraSearch?.stop('manual-tune');
  if (session.config.protocol === 'ais' && (session.config.aisChannel ?? 'both') === 'both') {
    throw new Error('AIS A+B decodes both channels automatically; keep the center at 162.000 MHz');
  }
  const centerMhz = Number(session.config.frequencyMhz);
  const halfSpanMhz = liveSampleRate(session.config) / 2e6;
  if (Math.abs(frequencyMhz - centerMhz) > halfSpanMhz) {
    throw new Error('Channel frequency is outside the current spectrum span');
  }
  if (session.tetra && Math.abs(frequencyMhz - centerMhz) > halfSpanMhz - 0.015) {
    throw new Error('Il canale TETRA deve distare almeno 15 kHz dal bordo dello span');
  }
  session.tetra?.suspend();
  writeLiveControl(`CHANNEL ${Math.round(frequencyMhz * 1e6)}`);
  session.config.channelFrequencyMhz = frequencyMhz;
  updateState({
    mode: 'live',
    status: 'receiving',
    sessionId: session.id,
    protocol: session.config.protocol,
    frequencyMhz: centerMhz,
    channelFrequencyMhz: frequencyMhz,
  });
  return {
    sessionId: session.id,
    frequencyMhz,
    centerMhz,
    offsetHz: Math.round((frequencyMhz - centerMhz) * 1e6),
  };
}

function setLiveSquelch(config) {
  const session = activeSession;
  if (!session || session.kind !== 'live' || session.config.protocol !== 'voice') {
    throw new Error('Squelch control requires an active Voice session');
  }
  const enabled = Boolean(config.enabled);
  const thresholdDbfs = finiteNumber(config.thresholdDbfs ?? -30, 'squelch', -120, 0);
  writeLiveControl(`SQUELCH ${enabled ? 1 : 0} ${thresholdDbfs}`);
  session.config.squelchEnabled = enabled;
  session.config.squelchDbfs = thresholdDbfs;
  updateState({});
  return { sessionId: session.id, enabled, thresholdDbfs };
}

function setLiveGain(config) {
  const session = activeSession;
  if (!session || session.kind !== 'live') throw new Error('No active Live session');
  const manualGain = Boolean(config.manualGain);
  const gainDb = integerNumber(config.gainDb ?? session.config.gainDb ?? 20,
    'gain', 0, 50);
  session.pendingGain = {
    manualGain: Boolean(session.config.manualGain),
    gainDb: Number(session.config.gainDb ?? 20),
    appliedGainDb: Number.isFinite(session.config.appliedGainDb)
      ? session.config.appliedGainDb : null,
    requestedManualGain: manualGain,
    requestedGainDb: gainDb,
  };
  writeLiveControl(manualGain ? `GAIN MANUAL ${gainDb}` : 'GAIN AUTO');
  return { sessionId: session.id, manualGain, gainDb };
}

function setLiveFilter(config) {
  const session = activeSession;
  if (!session || session.kind !== 'live' || session.config.protocol !== 'voice') {
    throw new Error('Filter control requires an active Voice session');
  }
  const sampleRate = integerNumber(session.config.sampleRate ?? 2_400_000,
    'sample rate', 225001, 3200000);
  const widthHz = integerNumber(config.widthHz, 'filter width', 1000,
    sampleRate - 1);
  const type = optionalText(config.type, session.config.filterType || 'iir').toLowerCase();
  const typeCode = { fir: 1, iir: 2 }[type];
  if (!typeCode) throw new Error('Filter type must be fir or iir');
  writeLiveControl(`FILTER ${widthHz} ${typeCode}`);
  session.config.filterWidth = widthHz;
  session.config.filterType = type;
  updateState({ filterWidth: widthHz, filterType: type });
  return { sessionId: session.id, widthHz, type };
}

function setLiveRecording(config) {
  const session = activeSession;
  if (!session || session.kind !== 'live') throw new Error('No active Live session');
  const kind = optionalText(config.kind).toLowerCase();
  const action = optionalText(config.action).toLowerCase();
  if (!['audio', 'iq'].includes(kind)) throw new Error('Recording kind must be audio or iq');
  if (!['start', 'stop'].includes(action)) throw new Error('Recording action must be start or stop');
  if (kind === 'audio' && session.config.protocol !== 'voice') {
    throw new Error('Audio recording requires an active Voice session');
  }
  const key = kind === 'audio' ? 'audioRecording' : 'iqRecording';
  const current = currentState[key] || { ...stoppedRecording };
  if (action === 'stop') {
    if (!current.active) throw new Error(`${kind.toUpperCase()} recording is not active`);
    writeLiveControl(kind === 'audio' ? 'RECORD_AUDIO STOP' : 'RECORD_IQ STOP');
    updateState({ [key]: { ...current, active: false, stopping: true } });
    return { sessionId: session.id, kind, action };
  }
  if (current.active) throw new Error(`${kind.toUpperCase()} recording is already active`);
  const recording = prepareRecording(kind, config.format, config.path);
  const command = kind === 'audio' ? 'RECORD_AUDIO' : 'RECORD_IQ';
  writeLiveControl(`${command} START ${recording.format} ${recording.path}`);
  const state = {
    active: true,
    stopping: false,
    path: recording.path,
    format: recording.format,
    bytes: 0,
    startedAt: new Date().toISOString(),
    error: '',
  };
  updateState({ [key]: state });
  return { sessionId: session.id, kind, action, ...recording };
}

function parseRtlPowerLine(line, config, session) {
  const fields = line.split(',').map((field) => field.trim());
  if (fields.length < 7) return;
  const lowHz = Number(fields[2]);
  const highHz = Number(fields[3]);
  const stepHz = Number(fields[4]);
  const samples = Number(fields[5]);
  const bins = fields.slice(6).map(Number).filter(Number.isFinite);
  if (![lowHz, highHz, stepHz, samples].every(Number.isFinite) || bins.length === 0) return;
  const progress = Math.max(0, Math.min(1, (highHz - config.startHz) / (config.endHz - config.startHz)));
  broadcast({
    type: 'scan_tile',
    sessionId: session.id,
    low_hz: lowHz,
    high_hz: highHz,
    step_hz: stepHz,
    samples,
    bins,
    progress,
  });
  updateState({ mode: 'scan', status: 'scanning', sessionId: session.id, progress });
}

async function startScan(config) {
  const startMhz = finiteNumber(config.startMhz ?? 50, 'scan start', 24, 1765);
  const endMhz = finiteNumber(config.endMhz ?? 1700, 'scan end', 25, 1766);
  if (endMhz <= startMhz) throw new Error('Scan end must be greater than scan start');
  const binHz = integerNumber(config.binHz ?? 100000, 'scan resolution', 1000, 2800000);
  const integrationSeconds = integerNumber(config.integrationSeconds ?? 1, 'integration', 1, 60);
  const device = optionalText(config.device, '0');
  const startHz = Math.round(startMhz * 1e6);
  const endHz = Math.round(endMhz * 1e6);
  const args = [
    '-f', `${startHz}:${endHz}:${binHz}`,
    '-i', String(integrationSeconds),
    '-1',
    '-w', 'blackman-harris',
    '-c', '0.2',
    '-d', device,
  ];
  if (config.manualGain) args.push('-g', String(finiteNumber(config.gainDb ?? 20, 'gain', 0, 50)));
  const ppm = integerNumber(config.ppm ?? 0, 'PPM', -200, 200);
  if (ppm !== 0) args.push('-p', String(ppm));

  await stopActive('switch-to-scan');
  const child = spawn(rtlPowerBinary, args, { cwd: projectRoot, stdio: ['ignore', 'pipe', 'pipe'] });
  const normalizedConfig = { ...config, startMhz, endMhz, startHz, endHz, binHz };
  const session = { id: randomUUID(), kind: 'scan', child, stopping: false, config: normalizedConfig };
  activeSession = session;
  trackChild(child, session);
  attachLineReader(child.stdout, (line) => parseRtlPowerLine(line, normalizedConfig, session));
  attachLineReader(child.stderr, (line) => {
    const trimmed = line.trim();
    if (trimmed) broadcast({ type: 'diagnostic', level: /error|failed|no supported/i.test(trimmed) ? 'error' : 'info', source: 'rtl_power', message: trimmed });
  });
  updateState({ mode: 'scan', status: 'starting', sessionId: session.id, progress: 0, startMhz, endMhz });
  return { sessionId: session.id, args };
}

function listDevices() {
  return new Promise((resolveDevices) => {
    if (!existsSync(receiverBinary)) {
      resolveDevices([]);
      return;
    }
    const child = spawn(receiverBinary, ['--list-devices'], { cwd: projectRoot });
    let stdout = '';
    child.stdout.on('data', (chunk) => { stdout += chunk.toString('utf8'); });
    child.on('error', () => resolveDevices([]));
    child.on('exit', () => {
      const devices = [];
      for (const line of stdout.split(/\r?\n/)) {
        const match = line.match(/^\s*\[(\d+)]\s+([^|]+)(?:\|.*serial=([^|]+))?/);
        if (match) devices.push({ index: match[1], name: match[2].trim(), serial: match[3]?.trim() || '' });
      }
      resolveDevices(devices);
    });
  });
}

function serveStatic(pathname, response) {
  const paths = {
    '/': 'index.html',
    '/index.html': 'index.html',
    '/styles.css': 'styles.css',
    '/app.js': 'app.js',
    '/preferences.js': 'preferences.js',
    '/tetra-audio.js': 'tetra-audio.js',
    '/tetra-status.js': 'tetra-status.js',
  };
  const name = paths[pathname];
  if (!name) return false;
  const path = join(uiDirectory, name);
  const stats = statSync(path);
  response.writeHead(200, {
    'Content-Type': contentTypes[extname(path)] || 'application/octet-stream',
    'Content-Length': stats.size,
    'Cache-Control': 'no-cache',
  });
  createReadStream(path).pipe(response);
  return true;
}

const server = createServer(async (request, response) => {
  const url = new URL(request.url || '/', `http://${request.headers.host || `${host}:${port}`}`);
  try {
    if (request.method === 'GET' && serveStatic(url.pathname, response)) return;
    if (request.method === 'GET' && url.pathname === '/api/events') {
      response.writeHead(200, {
        'Content-Type': 'text/event-stream',
        'Cache-Control': 'no-cache',
        Connection: 'keep-alive',
      });
      response.write(`data: ${JSON.stringify({ type: 'state', ...currentState })}\n\n`);
      if (activeSession?.tetraStatus) response.write(`data: ${JSON.stringify({
        type: 'decoder', sessionId: activeSession.id, payload: activeSession.tetraStatus,
      })}\n\n`);
      if (activeSession?.tetraSearchState) response.write(`data: ${JSON.stringify({
        type: 'tetra_search', sessionId: activeSession.id, payload: activeSession.tetraSearchState,
      })}\n\n`);
      clients.add(response);
      request.on('close', () => clients.delete(response));
      return;
    }
    if (request.method === 'GET' && url.pathname === '/api/status') {
      sendJson(response, 200, { ...currentState, receiverBinary, rtlPowerBinary });
      return;
    }
    if (request.method === 'GET' && url.pathname === '/api/devices') {
      sendJson(response, 200, { devices: await listDevices() });
      return;
    }
    if (request.method === 'GET' && url.pathname.startsWith('/api/artifacts/')) {
      const id = url.pathname.slice('/api/artifacts/'.length);
      const path = artifacts.get(id);
      if (!path || !existsSync(path)) {
        sendJson(response, 404, { error: 'Artifact not found' });
        return;
      }
      const stats = statSync(path);
      response.writeHead(200, {
        'Content-Type': contentTypes[extname(path).toLowerCase()] || 'application/octet-stream',
        'Content-Length': stats.size,
        'Content-Disposition': `inline; filename="${path.split('/').pop()}"`,
        'Cache-Control': 'no-store',
      });
      createReadStream(path).pipe(response);
      return;
    }
    if (request.method === 'POST' && url.pathname === '/api/live/start') {
      const config = await readJsonBody(request);
      sendJson(response, 202, await queueSessionTransition(() => startLive(config)));
      return;
    }
    if (request.method === 'POST' && url.pathname === '/api/tetra/search') {
      const config = await readJsonBody(request);
      sendJson(response, 202, await queueSessionTransition(() => setTetraSearch(config)));
      return;
    }
    if (request.method === 'POST' && url.pathname === '/api/live/tune') {
      sendJson(response, 202, tuneLive(await readJsonBody(request)));
      return;
    }
    if (request.method === 'POST' && url.pathname === '/api/live/channel') {
      sendJson(response, 202, selectLiveChannel(await readJsonBody(request)));
      return;
    }
    if (request.method === 'POST' && url.pathname === '/api/live/squelch') {
      sendJson(response, 202, setLiveSquelch(await readJsonBody(request)));
      return;
    }
    if (request.method === 'POST' && url.pathname === '/api/live/gain') {
      sendJson(response, 202, setLiveGain(await readJsonBody(request)));
      return;
    }
    if (request.method === 'POST' && url.pathname === '/api/live/filter') {
      sendJson(response, 202, setLiveFilter(await readJsonBody(request)));
      return;
    }
    if (request.method === 'POST' && url.pathname === '/api/live/recording') {
      sendJson(response, 202, setLiveRecording(await readJsonBody(request)));
      return;
    }
    if (request.method === 'POST' && url.pathname === '/api/scan/start') {
      const config = await readJsonBody(request);
      sendJson(response, 202, await queueSessionTransition(() => startScan(config)));
      return;
    }
    if (request.method === 'POST' && url.pathname === '/api/stop') {
      await queueSessionTransition(() => stopActive('user'));
      sendJson(response, 200, { ok: true });
      return;
    }
    if (request.method === 'GET' && url.pathname === '/favicon.ico') {
      response.writeHead(204);
      response.end();
      return;
    }
    sendJson(response, 404, { error: 'Not found' });
  } catch (error) {
    sendJson(response, 400, { error: error instanceof Error ? error.message : String(error) });
  }
});

const heartbeat = setInterval(() => {
  for (const response of clients) response.write(': heartbeat\n\n');
}, 15000);

async function shutdown() {
  clearInterval(heartbeat);
  await stopActive('server-shutdown');
  for (const response of clients) response.end();
  clients.clear();
  server.close();
}

process.on('SIGINT', shutdown);
process.on('SIGTERM', shutdown);
server.listen(port, host, () => {
  console.log(`RTL Universal Studio: http://${host}:${server.address().port}`);
  console.log(`Receiver: ${receiverBinary}`);
});
