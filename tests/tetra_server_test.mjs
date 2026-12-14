import assert from 'node:assert/strict';
import test from 'node:test';
import { spawn } from 'node:child_process';
import { createInterface } from 'node:readline';
import { mkdtempSync, writeFileSync, rmSync, existsSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join, resolve } from 'node:path';
import { setTimeout as delay } from 'node:timers/promises';
import { scanFixture } from './fixtures/tetra_scan.mjs';

test('Live search finds a carrier, transfers a clear traffic grant and holds only after decoded PCM', async (t) => {
  const { base, close } = await scanFixture();
  t.after(close);
  const post = (path, body) => fetch(base + path, { method: 'POST',
    headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body) });
  assert.equal((await post('/api/live/start', { protocol: 'tetra', frequencyMhz: 390.5 })).status, 202);
  // Start immediately, before the first spectrum frame: the backend must wait
  // for receiver readiness rather than sending a command it could lose.
  assert.equal((await post('/api/tetra/search', { action: 'start', startMhz: 390,
    endMhz: 391, dwellSeconds: 3 })).status, 202);
  const deadline = Date.now() + 7000;
  let state;
  do {
    await delay(50);
    state = await (await fetch(base + '/api/status')).json();
  } while (state.tetraSearch?.running && Date.now() < deadline);
  assert.equal(state.tetraSearch?.status, 'found', JSON.stringify(state));
  assert.equal(state.tetraSearch.frequencyHz, 390900000);
  assert.equal(state.tetraSearch.slot, 3);
  assert.equal(state.channelFrequencyMhz, 390.9);
  assert.equal(state.mode, 'live');
  assert.ok(state.tetraSearch.results.some((row) => row.frequencyHz === 390600000 && row.status === 'tetra'));
  assert.ok(state.tetraSearch.results.some((row) => row.frequencyHz === 390900000 && row.status === 'clear'));
  await delay(250);
  state = await (await fetch(base + '/api/status')).json();
  assert.equal(state.channelFrequencyMhz, 390.9);
  assert.equal(state.tetraSearch.running, false);
});

test('Live API connects the wide IQ stream to TETRA, retunes it and stops both processes', {
  skip: !existsSync(resolve('build/tetra/rtl-tetra')),
}, async (t) => {
  const dir = mkdtempSync(join(tmpdir(), 'rtl-tetra-server-'));
  const receiver = join(dir, 'receiver.mjs');
  writeFileSync(receiver, `#!/usr/bin/env node
import fs from 'node:fs';
import readline from 'node:readline';
let center = 391862000;
const timer = setInterval(() => {
  fs.writeSync(5, Buffer.alloc(8192, 128));
  fs.writeSync(3, JSON.stringify({ type:'spectrum',center_hz:center,sample_rate:2400000,fft_size:256,bins:Array(256).fill(-80) })+'\\n');
}, 40);
readline.createInterface({input:fs.createReadStream(null,{fd:4})}).on('line',line=>{
  const [cmd,hz] = line.split(' ');
  if(cmd==='CHANNEL') console.error('[CONTROL] event=channel frequency_hz='+hz+' center_hz='+center+' offset_hz='+(Number(hz)-center));
  if(cmd==='TUNE') {center=Number(hz);console.error('[CONTROL] event=tuned frequency_hz='+hz);}
});
process.on('SIGINT',()=>{clearInterval(timer);process.exit(0)});
`, { mode: 0o755 });
  const server = spawn(process.execPath, ['ui/server.mjs'], {
    cwd: resolve('.'), env: { ...process.env, RTL_UI_PORT: '0', RTL_UNIVERSAL_BIN: receiver },
    stdio: ['ignore', 'pipe', 'pipe'],
  });
  t.after(async () => {
    server.kill('SIGTERM');
    await new Promise((done) => {
      if (server.exitCode !== null) return done();
      const timeout = setTimeout(() => server.kill('SIGKILL'), 4000);
      server.once('close', () => { clearTimeout(timeout); done(); });
    });
    rmSync(dir, { recursive: true });
  });
  const base = await new Promise((done, reject) => {
    const timer = setTimeout(() => reject(new Error('Server did not start')), 5000);
    createInterface({ input: server.stdout }).on('line', (line) => {
      const url = line.match(/http:\/\/127\.0\.0\.1:\d+/)?.[0];
      if (url) { clearTimeout(timer); done(url); }
    });
    server.once('error', reject);
  });
  async function post(path, body) {
    const response = await fetch(base + path, { method: 'POST',
      headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body) });
    return { status: response.status, data: await response.json() };
  }
  async function decoderStatus() {
    const abort = new AbortController();
    const timer = setTimeout(() => abort.abort(), 5000);
    try {
      const response = await fetch(base + '/api/events', { signal: abort.signal });
      let pending = '';
      for await (const chunk of response.body) {
        pending += Buffer.from(chunk).toString();
        let boundary;
        while ((boundary = pending.indexOf('\n\n')) >= 0) {
          const line = pending.slice(0, boundary); pending = pending.slice(boundary + 2);
          if (!line.startsWith('data: ')) continue;
          const event = JSON.parse(line.slice(6));
          if (event.type === 'decoder' && event.payload.event === 'status') return event.payload;
        }
      }
      throw new Error('No TETRA status');
    } finally { clearTimeout(timer); abort.abort(); }
  }
  const started = await post('/api/live/start', { protocol: 'tetra', frequencyMhz: 391.862 });
  assert.equal(started.status, 202, JSON.stringify(started.data));
  assert.ok(started.data.args.includes('--tetra-iq-fd'));
  const first = await decoderStatus();
  assert.equal(first.synchronized, false);
  const selected = await post('/api/live/channel', { frequencyMhz: 391.85 });
  assert.equal(selected.status, 202);
  await delay(50);
  const next = await decoderStatus();
  assert.ok(next.generation > first.generation);
  assert.equal((await post('/api/live/channel', { frequencyMhz: 393.061 })).status, 400);
  assert.equal((await post('/api/tetra/search', { action: 'start', startMhz: 390, endMhz: 430 })).status, 400);
  assert.equal((await post('/api/tetra/search', { action: 'start', startMhz: 390, endMhz: 391, dwellSeconds: 3 })).status, 202);
  await delay(50);
  assert.equal((await post('/api/live/channel', { frequencyMhz: 390.6 })).status, 202);
  let live = await (await fetch(base + '/api/status')).json();
  assert.equal(live.tetraSearch.running, false);
  assert.equal(live.tetraSearch.reason, 'manual-tune');
  assert.equal((await post('/api/tetra/search', { action: 'start', startMhz: 390, endMhz: 391 })).status, 202);
  assert.equal((await post('/api/tetra/search', { action: 'stop' })).status, 202);
  live = await (await fetch(base + '/api/status')).json();
  assert.equal(live.mode, 'live');
  assert.equal(live.tetraSearch.running, false);
  assert.equal((await post('/api/stop', {})).status, 200);
  const status = await (await fetch(base + '/api/status')).json();
  assert.equal(status.status, 'stopped');
  assert.equal(status.sessionId, null);
});
