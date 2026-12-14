const RASTER = 6250;
const SPAN = 2400000;
const COVERAGE = 2100000;
const nominal = (hz) => Math.round(hz / RASTER) * RASTER;

export function searchCenters(startHz, endHz) {
  if (!Number.isFinite(startHz) || !Number.isFinite(endHz) || startHz < 10000000
      || endHz > 1766000000 || endHz <= startHz || endHz - startHz > 20000000) {
    throw new Error('La ricerca TETRA richiede un intervallo da 10 a 1766 MHz, largo al massimo 20 MHz');
  }
  const count = Math.ceil((endHz - startHz) / COVERAGE);
  return Array.from({ length: count }, (_, i) =>
    Math.round(startHz + (i + 0.5) * (endHz - startHz) / count));
}

// Spectrum power is only a way to choose candidates. A carrier is confirmed by
// decoded TETRA signalling; clear voice is confirmed exclusively by PCM output.
export function spectrumCandidates(frame, startHz, endHz) {
  const bins = frame.bins;
  if (!Array.isArray(bins) || bins.length < 64 || bins.some((value) => !Number.isFinite(value))
      || !Number.isFinite(frame.center_hz) || frame.sample_rate !== SPAN) return [];
  const floor = [...bins].sort((a, b) => a - b)[Math.floor(bins.length / 2)];
  const step = SPAN / bins.length;
  const half = Math.max(1, Math.round(6000 / step));
  const scores = Array(bins.length).fill(-Infinity);
  for (let i = half; i < bins.length - half; i++) {
    let power = 0;
    for (let j = i - half; j <= i + half; j++) power += 10 ** (bins[j] / 10);
    scores[i] = 10 * Math.log10(power / (2 * half + 1)) - floor;
  }
  const peaks = [];
  for (let i = half + 1; i < bins.length - half - 1; i++) {
    const frequencyHz = nominal(frame.center_hz - SPAN / 2 + i * step);
    if (frequencyHz < startHz || frequencyHz > endHz
        || Math.abs(frequencyHz - frame.center_hz) > SPAN / 2 - 20000) continue;
    const score = scores[i];
    if (score >= 8 && score >= scores[i - 1] && score >= scores[i + 1]) peaks.push({ frequencyHz, score });
  }
  const selected = [];
  for (const peak of peaks.sort((a, b) => b.score - a.score)) {
    if (!selected.some((other) => Math.abs(other.frequencyHz - peak.frequencyHz) < 25000)) {
      selected.push(peak);
    }
    if (selected.length >= 128) break;
  }
  return selected;
}

export function isClearGrant(payload, startHz, endHz) {
  return payload.event === 'grant' && payload.encryption === 0 && payload.e2ee === 0
    && payload.speech === 1 && Number.isInteger(payload.frequency_hz)
    && payload.frequency_hz >= startHz && payload.frequency_hz <= endHz
    && Number.isInteger(payload.slot) && payload.slot >= 1 && payload.slot <= 4
    && Number.isInteger(payload.usage_marker) && payload.usage_marker >= -1
    && payload.usage_marker <= 63;
}

export class TetraSearch {
  constructor({ startHz, endHz, dwellMs = 8000, sweepMs = 900, tune, publish }) {
    this.centers = searchCenters(startHz, endHz);
    if (!Number.isFinite(dwellMs) || dwellMs < 3000 || dwellMs > 30000) {
      throw new Error('Tempo per canale TETRA: da 3 a 30 secondi');
    }
    Object.assign(this, { startHz, endHz, dwellMs, sweepMs, tune, publish });
    this.running = false;
    this.results = new Map();
    this.candidates = new Map();
    this.followed = new Map();
    this.state = { status: 'stopped', pass: 0, checked: 0, total: 0, frequencyHz: null };
    this.generation = null;
  }

  snapshot() {
    return { ...this.state, running: this.running, startHz: this.startHz, endHz: this.endHz,
      dwellSeconds: this.dwellMs / 1000, results: [...this.results.values()].slice(-128) };
  }

  update(patch = {}) {
    Object.assign(this.state, patch);
    this.publish(this.snapshot());
  }

  start() {
    if (this.running) return;
    this.abort = new AbortController();
    this.running = true;
    this.task = this.run().catch((error) => {
      if (!this.running) return;
      this.running = false;
      this.update({ status: 'error', message: error.message });
    });
  }

  stop(reason = 'user') {
    if (!this.running) return;
    this.running = false;
    this.abort.abort();
    this.wake?.();
    this.update({ status: 'stopped', reason });
  }

  wait(ms) {
    if (!this.running) return Promise.resolve();
    return new Promise((resolve) => {
      const finish = () => {
        clearTimeout(timer);
        this.abort.signal.removeEventListener('abort', finish);
        if (this.wake === finish) this.wake = null;
        resolve();
      };
      const timer = setTimeout(finish, ms);
      this.wake = finish;
      this.abort.signal.addEventListener('abort', finish, { once: true });
    });
  }

  async select(options) {
    this.generation = null;
    const result = await this.tune({ ...options, signal: this.abort.signal });
    if (!this.running) return;
    this.generation = result.generation;
  }

  onSpectrum(frame) {
    if (!this.running || this.state.status !== 'sweeping' || !this.collectSpectrum
        || Math.abs(frame.center_hz - this.sweepCenter) > 1000
        || frame.sample_rate !== SPAN || !Array.isArray(frame.bins) || frame.bins.length < 64
        || frame.bins.some((value) => !Number.isFinite(value))) return;
    if (!this.sweepPower || this.sweepPower.length !== frame.bins.length) {
      this.sweepPower = new Float64Array(frame.bins.length);
      this.sweepSamples = 0;
    }
    for (let i = 0; i < frame.bins.length; i++) this.sweepPower[i] += 10 ** (frame.bins[i] / 10);
    this.sweepSamples++;
  }

  onPayload(payload) {
    if (!this.running || !['checking', 'following'].includes(this.state.status)
        || payload.generation !== this.generation) return;
    const hz = this.state.frequencyHz;
    if (payload.event === 'audio' && payload.sample_rate === 8000
        && typeof payload.pcm_s16le === 'string' && payload.pcm_s16le.length > 0) {
      this.results.set(hz, { frequencyHz: hz, status: 'clear', slot: payload.slot });
      this.running = false;
      this.update({ status: 'found', slot: payload.slot,
        checked: Math.min(this.state.total, this.state.checked + 1), message: 'Voce in chiaro decodificata' });
      this.wake?.();
    } else if (payload.event === 'status' && payload.synchronized) {
      const old = this.results.get(hz) || { frequencyHz: hz };
      const encrypted = payload.slots?.some((slot) => slot.encryption > 0 || slot.e2ee === 1);
      this.results.set(hz, { ...old, status: encrypted ? 'encrypted' : 'tetra',
        mcc: payload.mcc, mnc: payload.mnc });
      this.update();
    } else if (isClearGrant(payload, this.startHz, this.endHz)) {
      const key = `${payload.frequency_hz}:${payload.slot}:${payload.usage_marker}`;
      if (Date.now() - (this.followed.get(key) || 0) < 15000) return;
      this.pendingGrant = { ...payload, receivedAt: Date.now(), key };
      this.wake?.();
    }
  }

  async check(candidate, grant = null) {
    const frequencyHz = nominal(candidate.frequencyHz);
    this.pendingGrant = null;
    this.update({ status: grant ? 'following' : 'checking', frequencyHz, message: '' });
    await this.select({ carrierHz: frequencyHz, grant });
    if (!this.running) return;
    if (!this.results.has(frequencyHz)) this.results.set(frequencyHz, { frequencyHz, status: 'candidate' });
    await this.wait(this.dwellMs);
    if (!this.running) return;
    const row = this.results.get(frequencyHz);
    if (row?.status === 'candidate') this.results.set(frequencyHz, { ...row, status: 'unconfirmed' });
  }

  async run() {
    while (this.running) {
      this.candidates.clear();
      this.update({ status: 'sweeping', pass: this.state.pass + 1, checked: 0, total: 0, message: '' });
      for (const centerHz of this.centers) {
        this.collectSpectrum = false;
        this.sweepCenter = centerHz;
        this.update({ status: 'sweeping', frequencyHz: centerHz });
        await this.select({ centerHz, carrierHz: centerHz });
        if (!this.running) return;
        await this.wait(200);
        if (!this.running) return;
        this.sweepPower = null;
        this.sweepSamples = 0;
        this.collectSpectrum = true;
        await this.wait(this.sweepMs);
        this.collectSpectrum = false;
        if (!this.running) return;
        // Average linear power before finding local maxima: a single noisy FFT
        // peak can move within a 25 kHz TETRA channel or create false shoulders.
        if (this.sweepSamples >= 2) {
          const frame = { center_hz: centerHz, sample_rate: SPAN,
            bins: Array.from(this.sweepPower, (power) => 10 * Math.log10(power / this.sweepSamples)) };
          for (const peak of spectrumCandidates(frame, this.startHz, this.endHz)) {
            const previous = this.candidates.get(peak.frequencyHz);
            if (!previous || peak.score > previous.score) this.candidates.set(peak.frequencyHz, peak);
          }
        }
      }
      const candidates = [];
      for (const peak of [...this.candidates.values()].sort((a, b) => b.score - a.score)) {
        if (!candidates.some((other) => Math.abs(other.frequencyHz - peak.frequencyHz) < 25000)) candidates.push(peak);
        if (candidates.length === 128) break;
      }
      this.update({ total: candidates.length });
      for (const candidate of candidates) {
        await this.check(candidate);
        while (this.running && this.pendingGrant) {
          const grant = this.pendingGrant;
          this.pendingGrant = null;
          if (Date.now() - grant.receivedAt > 1500) break;
          this.followed.set(grant.key, Date.now());
          if (this.followed.size > 256) this.followed.delete(this.followed.keys().next().value);
          await this.check({ frequencyHz: grant.frequency_hz }, grant);
        }
        if (!this.running) return;
        this.update({ checked: this.state.checked + 1 });
      }
      this.update({ status: 'waiting', message: candidates.length
        ? 'Nessuna voce in chiaro decodificata in questo passaggio; riprovo'
        : 'Nessun segnale candidato; riprovo' });
      await this.wait(1200);
    }
  }
}
