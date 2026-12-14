export const PREFERENCES_KEY = 'rtl-universal-studio.preferences.v1';

const frequencies = { voice: 145.5, adsb: 1090, ais: 162, sonde: 403, sstv: 145.8, tetra: 391.85 };
const object = (value) => value && typeof value === 'object' && !Array.isArray(value);
const number = (value, fallback, min, max) => {
  const candidate = value !== '' && value != null && Number.isFinite(Number(value))
    ? Number(value) : fallback;
  return candidate === null ? null : Math.max(min, Math.min(max, candidate));
};
const choice = (value, choices, fallback) => choices.includes(value) ? value : fallback;
const text = (value, fallback, length = 80) =>
  typeof value === 'string' && value.trim() ? value.trim().slice(0, length) : fallback;

export function normalizeLiveConfig(value) {
  if (!object(value) || !Object.hasOwn(frequencies, value.protocol)) return null;
  const protocol = value.protocol;
  const frequencyMhz = number(value.frequencyMhz, frequencies[protocol], 10, 1766);
  const config = {
    protocol,
    frequencyMhz,
    device: text(value.device, '0', 100),
    manualGain: value.manualGain === true,
    gainDb: Math.round(number(value.gainDb, 20, 0, 50)),
    ppm: Math.round(number(value.ppm, 0, -200, 200)),
    tunerBandwidth: choice(Number(value.tunerBandwidth), [0, 200000, 1000000, 2400000], 0),
    fftSize: choice(Number(value.fftSize), [512, 1024, 2048, 4096], 1024),
    fps: Math.round(number(value.fps, 30, 5, 60) / 5) * 5,
  };
  if (protocol === 'voice') {
    config.demod = choice(value.demod, ['am', 'fm'], 'fm');
    config.sampleRate = choice(Number(value.sampleRate), [240000, 960000, 2400000], 2400000);
    config.filterWidth = Math.round(number(value.filterWidth, 15000, 1000,
      Math.min(500000, config.sampleRate - 100)) / 100) * 100;
    config.filterType = choice(value.filterType, ['fir', 'iir'], 'iir');
    config.squelchEnabled = value.squelchEnabled === true;
    config.squelchDbfs = Math.round(number(value.squelchDbfs, -30, -120, 0));
  } else if (protocol === 'tetra') {
    config.tetraSlot = Math.round(number(value.tetraSlot, 0, 0, 4));
    config.tetraSearchStartMhz = number(value.tetraSearchStartMhz, 390, 10, 1765.975);
    config.tetraSearchEndMhz = number(value.tetraSearchEndMhz,
      Math.min(1766, config.tetraSearchStartMhz + 5), config.tetraSearchStartMhz + 0.025,
      Math.min(1766, config.tetraSearchStartMhz + 20));
    config.tetraSearchDwell = Math.round(number(value.tetraSearchDwell, 8, 3, 30));
  } else if (protocol === 'adsb') {
    const latitude = number(value.latitude, null, -90, 90);
    const longitude = number(value.longitude, null, -180, 180);
    config.latitude = latitude !== null && longitude !== null ? String(latitude) : '';
    config.longitude = latitude !== null && longitude !== null ? String(longitude) : '';
  } else if (protocol === 'ais') {
    config.aisChannel = choice(value.aisChannel, ['both', 'A', 'B'], 'both');
  } else if (protocol === 'sstv') {
    config.sstvMode = choice(value.sstvMode, ['auto', 'pd120', 'martin-m1'], 'auto');
    config.saveDirectory = text(value.saveDirectory, 'immagini-sstv', 1024);
  }
  const sampleRate = config.sampleRate
    || { adsb: 2000000, ais: 2400000, sonde: 240000, sstv: 240000, tetra: 2400000 }[protocol];
  const channel = number(value.channelFrequencyMhz, frequencyMhz, 10, 1766);
  config.channelFrequencyMhz = Math.abs(channel - frequencyMhz) <= sampleRate / 2e6
    && !(protocol === 'ais' && config.aisChannel === 'both') ? channel : frequencyMhz;
  return config;
}

export function normalizeScanConfig(value) {
  const live = normalizeLiveConfig({ ...value, protocol: 'voice' });
  const startMhz = number(value?.startMhz, 50, 24, 1765);
  return {
    device: live.device,
    manualGain: live.manualGain,
    gainDb: live.gainDb,
    ppm: live.ppm,
    tunerBandwidth: live.tunerBandwidth,
    startMhz,
    endMhz: number(value?.endMhz, 1700, Math.max(25, startMhz + 1), 1766),
    binHz: choice(Number(value?.binHz), [25000, 50000, 100000, 250000, 500000, 1000000], 100000),
    integrationSeconds: 1,
  };
}

export function normalizePreferences(value) {
  const source = object(value) && value.version === 1 ? value : {};
  const settings = object(source.settings) ? source.settings : {};
  const profiles = {};
  for (const protocol of Object.keys(frequencies)) {
    const profile = normalizeLiveConfig(settings.profiles?.[protocol]);
    if (profile?.protocol === protocol) profiles[protocol] = profile;
  }
  const ids = new Set();
  const favorites = [];
  for (const item of Array.isArray(source.favorites) ? source.favorites : []) {
    const config = normalizeLiveConfig(item?.config);
    const id = typeof item?.id === 'string' ? item.id.trim().slice(0, 100) : '';
    if (!config || !id || ids.has(id)
        || typeof item.name !== 'string' || !item.name.trim()) continue;
    ids.add(id);
    favorites.push({
      id,
      name: item.name.trim().slice(0, 80),
      group: text(item.group, 'Generali'),
      config,
    });
  }
  return {
    version: 1,
    favorites,
    settings: {
      mode: settings.mode === 'scan' ? 'scan' : 'live',
      live: normalizeLiveConfig(settings.live) || normalizeLiveConfig({ protocol: 'voice' }),
      profiles,
      scan: normalizeScanConfig(settings.scan),
      audioFormat: choice(settings.audioFormat, ['wav-s16', 'wav-f32', 's16le', 'f32le'], 'wav-s16'),
      iqFormat: choice(settings.iqFormat, ['cu8', 'cs16le', 'cf32le', 'wav-iq-s16', 'sigmf-cu8'], 'cu8'),
    },
  };
}

export function loadPreferences(storage) {
  try {
    return normalizePreferences(JSON.parse(storage.getItem(PREFERENCES_KEY)));
  } catch {
    return normalizePreferences(null);
  }
}

export function savePreferences(storage, preferences) {
  storage.setItem(PREFERENCES_KEY, JSON.stringify(preferences));
}

export function canRetuneFavorite(current, target) {
  return Object.keys(target).every((key) =>
    ['frequencyMhz', 'channelFrequencyMhz'].includes(key) || target[key] === current[key]);
}
