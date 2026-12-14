import assert from 'node:assert/strict';
import test from 'node:test';
import {
  canRetuneFavorite, loadPreferences, normalizeLiveConfig, normalizePreferences,
  normalizeScanConfig, PREFERENCES_KEY, savePreferences,
} from '../ui/preferences.js';

test('favorites and receiver settings survive closing and reopening storage', () => {
  const entries = new Map();
  const storage = { getItem: (key) => entries.get(key) ?? null, setItem: (key, value) => entries.set(key, value) };
  const voice = normalizeLiveConfig({
    protocol: 'voice', frequencyMhz: 145.5, channelFrequencyMhz: 145.525,
    demod: 'am', sampleRate: 960000, filterWidth: 12500, filterType: 'fir',
    manualGain: true, gainDb: 31, ppm: -12, squelchEnabled: true, squelchDbfs: -48,
    device: 'MY-RTL', fftSize: 2048, fps: 45,
  });
  const preferences = normalizePreferences({ version: 1, favorites: [
    { id: 'one', name: 'Canale locale', group: 'Radioamatori', config: voice },
  ], settings: { live: voice, profiles: { voice }, mode: 'scan', scan: { startMhz: 400, endMhz: 406, binHz: 25000 }, iqFormat: 'sigmf-cu8' } });
  savePreferences(storage, preferences);
  assert.ok(entries.has(PREFERENCES_KEY));
  assert.deepEqual(loadPreferences(storage), preferences);
});

test('missing, corrupt and unsupported saved data do not break startup', () => {
  for (const raw of [null, 'invalid json', 'null', '[]', '{"version":999,"favorites":[{}]}']) {
    const result = loadPreferences({ getItem: () => raw });
    assert.deepEqual(result.favorites, []);
    assert.equal(result.settings.live.protocol, 'voice');
    assert.equal(result.settings.live.frequencyMhz, 145.5);
  }
  assert.equal(loadPreferences({ getItem() { throw new Error('Storage disabled'); } }).settings.mode, 'live');
  assert.throws(() => savePreferences({ setItem() { throw new Error('Quota exceeded'); } }, {}), /Quota/);
});

test('invalid favorites are skipped without losing valid entries', () => {
  const good = { id: 'one', name: '  Porto  ', group: '  Mare  ', config: { protocol: 'ais' } };
  const result = normalizePreferences({ version: 1, favorites: [null, {}, good,
    { ...good, name: 'Duplicate ID' }, { ...good, id: 'two', name: ' ' },
    { ...good, id: 'three', config: { protocol: 'unknown' } },
  ] });
  assert.equal(result.favorites.length, 1);
  assert.equal(result.favorites[0].name, 'Porto');
  assert.equal(result.favorites[0].group, 'Mare');
});

test('restored channels respect span and AIS dual-channel tuning', () => {
  assert.equal(normalizeLiveConfig({ protocol: 'voice', frequencyMhz: 145.5, channelFrequencyMhz: 150 }).channelFrequencyMhz, 145.5);
  assert.equal(normalizeLiveConfig({ protocol: 'ais', frequencyMhz: 162, channelFrequencyMhz: 161.975, aisChannel: 'both' }).channelFrequencyMhz, 162);
  const narrow = normalizeLiveConfig({ protocol: 'voice', sampleRate: 240000, filterWidth: 500000 });
  assert.ok(narrow.filterWidth < narrow.sampleRate);
  const scan = normalizeScanConfig({ startMhz: 1765 });
  assert.ok(scan.endMhz > scan.startMhz);
});

test('ADS-B preserves zero coordinates and leaves missing coordinates empty', () => {
  assert.equal(normalizeLiveConfig({ protocol: 'adsb', latitude: 0, longitude: 0 }).latitude, '0');
  assert.equal(normalizeLiveConfig({ protocol: 'adsb', latitude: null, longitude: null }).latitude, '');
  assert.equal(normalizeLiveConfig({ protocol: 'adsb', latitude: 45, longitude: '' }).longitude, '');
});

test('fast tuning requires compatible receiver and decoder settings', () => {
  const running = normalizeLiveConfig({ protocol: 'voice', frequencyMhz: 145.5 });
  const target = { ...running, frequencyMhz: 145.525, channelFrequencyMhz: 145.525 };
  assert.equal(canRetuneFavorite(running, target), true);
  for (const change of [{ demod: 'am' }, { ppm: 10 }, { sampleRate: 240000 }, { filterWidth: 12500 }, { device: 'other' }, { gainDb: 35 }, { squelchEnabled: true }]) {
    assert.equal(canRetuneFavorite(running, { ...target, ...change }), false);
  }
});
