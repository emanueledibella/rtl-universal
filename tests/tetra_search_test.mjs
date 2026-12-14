import assert from 'node:assert/strict';
import test from 'node:test';
import { setTimeout as delay } from 'node:timers/promises';
import { TetraSearch, searchCenters, spectrumCandidates, isClearGrant } from '../ui/tetra-search.mjs';

const frame = (centerHz, carrierHz = centerHz + 100000) => ({
  center_hz: centerHz, sample_rate: 2400000,
  bins: Array.from({ length: 1024 }, (_, i) => {
    const distance = Math.abs(centerHz - 1200000 + i * 2400000 / 1024 - carrierHz);
    return -80 + 45 * Math.exp(-((distance / 9000) ** 4));
  }),
});

async function until(predicate) {
  const end = Date.now() + 5000;
  while (!predicate()) {
    assert.ok(Date.now() < end, 'Search did not reach expected state');
    await delay(5);
  }
}

function fixture(t) {
  let generation = 0;
  const tunes = [], states = [];
  const search = new TetraSearch({ startHz: 390000000, endHz: 391000000,
    dwellMs: 3000, sweepMs: 30,
    tune: async (options) => { tunes.push(options); return { generation: ++generation }; },
    publish: (state) => states.push(state),
  });
  const interval = setInterval(() => search.onSpectrum(frame(search.sweepCenter || 390500000)), 5);
  t.after(() => { search.stop(); clearInterval(interval); });
  return { search, tunes, states };
}

test('survey spans cover the entire range with overlap and reject unbounded requests', () => {
  const centers = searchCenters(390000000, 395000000);
  assert.equal(centers.length, 3);
  assert.ok(centers[0] - 1200000 <= 390000000);
  assert.ok(centers.at(-1) + 1200000 >= 395000000);
  for (let i = 1; i < centers.length; i++) assert.ok(centers[i] - centers[i - 1] < 2400000);
  for (const range of [[395e6, 390e6], [0, 100], [390e6, 420e6]]) {
    assert.throws(() => searchCenters(...range));
  }
});

test('spectrum detection finds a carrier on the raster but does not classify it as clear', () => {
  const candidates = spectrumCandidates(frame(390500000, 390600000), 390e6, 391e6);
  assert.ok(candidates.length);
  assert.ok(Math.abs(candidates[0].frequencyHz - 390600000) <= 6250);
  assert.equal(candidates[0].frequencyHz % 6250, 0);
  assert.equal(candidates[0].clear, undefined);
  assert.equal(candidates.length, 1, 'A strong carrier must not create candidates on its shoulders');
  assert.deepEqual(spectrumCandidates({ ...frame(390500000), bins: Array(1024).fill(-80) }, 390e6, 391e6), []);
  const first = frame(390500000, 390600000), second = frame(390500000, 390625000);
  const adjacent = { ...first, bins: first.bins.map((power, i) =>
    10 * Math.log10(10 ** (power / 10) + 10 ** (second.bins[i] / 10))) };
  assert.deepEqual(spectrumCandidates(adjacent, 390e6, 391e6).map((peak) => peak.frequencyHz).sort(),
    [390600000, 390625000]);
});

test('only an explicit clear voice allocation in the selected range can be followed', () => {
  const grant = { event: 'grant', frequency_hz: 390700000, slot: 2, usage_marker: 5,
    encryption: 0, e2ee: 0, speech: 1 };
  assert.equal(isClearGrant(grant, 390e6, 391e6), true);
  for (const patch of [{ encryption: 2 }, { e2ee: -1 }, { e2ee: 1 }, { speech: -1 },
    { speech: 0 }, { usage_marker: undefined }, { frequency_hz: 392000000 }, { slot: 9 }]) {
    assert.equal(isClearGrant({ ...grant, ...patch }, 390e6, 391e6), false);
  }
});

test('clear signalling and stale decoder audio cannot stop search; decoded PCM can', async (t) => {
  const { search, tunes } = fixture(t);
  search.start();
  await until(() => search.state.status === 'checking' && search.generation !== null);
  search.onPayload({ event: 'status', generation: search.generation, synchronized: true,
    slots: [{ active: true, encryption: 0, speech: -1, e2ee: -1 }] });
  assert.equal(search.running, true);
  search.onPayload({ event: 'status', generation: search.generation, synchronized: true,
    slots: [{ active: true, encryption: 2, speech: -1, e2ee: -1 }] });
  assert.equal(search.running, true);
  assert.equal(search.results.get(search.state.frequencyHz).status, 'encrypted');
  search.onPayload({ event: 'audio', generation: search.generation - 1,
    sample_rate: 8000, pcm_s16le: 'AAAA', slot: 1 });
  assert.equal(search.running, true);
  const count = tunes.length;
  search.onPayload({ event: 'audio', generation: search.generation,
    sample_rate: 8000, pcm_s16le: 'AAAA', slot: 2 });
  await search.task;
  assert.equal(search.state.status, 'found');
  assert.equal(search.running, false);
  assert.equal(search.state.slot, 2);
  assert.equal(tunes.length, count);
});

test('search transfers a fresh clear grant to the traffic carrier and stops after audio', async (t) => {
  const { search, tunes } = fixture(t);
  search.start();
  await until(() => search.state.status === 'checking' && search.generation !== null);
  search.onPayload({ event: 'grant', generation: search.generation,
    frequency_hz: 390900000, slot: 3, usage_marker: 9, encryption: 0, e2ee: 0, speech: 1 });
  await until(() => search.state.status === 'following' && search.generation !== null);
  assert.equal(tunes.at(-1).carrierHz, 390900000);
  assert.equal(tunes.at(-1).grant.usage_marker, 9);
  search.onPayload({ event: 'audio', generation: search.generation,
    sample_rate: 8000, pcm_s16le: 'AAAA', slot: 3 });
  await search.task;
  assert.equal(search.state.status, 'found');
  assert.equal(search.state.frequencyHz, 390900000);
});

test('manual stop cancels pending tuning and no late frame can resume or select a channel', async () => {
  let tunes = 0;
  const search = new TetraSearch({ startHz: 390e6, endHz: 391e6,
    tune: ({ signal }) => new Promise((resolve, reject) => {
      tunes++;
      signal.addEventListener('abort', () => reject(new Error('aborted')), { once: true });
    }), publish: () => {},
  });
  search.start();
  search.stop('manual-tune');
  await search.task;
  search.onPayload({ event: 'audio', generation: 1, sample_rate: 8000, pcm_s16le: 'AAAA' });
  assert.equal(search.state.status, 'stopped');
  assert.equal(search.state.reason, 'manual-tune');
  assert.equal(tunes, 1);
});
