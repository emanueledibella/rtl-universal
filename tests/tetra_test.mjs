import assert from 'node:assert/strict';
import test from 'node:test';
import { mkdtempSync, writeFileSync, rmSync, existsSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join, resolve } from 'node:path';
import { PassThrough } from 'node:stream';
import { spawnSync } from 'node:child_process';
import { setTimeout as delay } from 'node:timers/promises';
import { TetraDecoder } from '../ui/tetra.mjs';
import { tetraSlotLabel, tetraEncryptionLabel } from '../ui/tetra-status.js';
import { normalizeLiveConfig, normalizePreferences } from '../ui/preferences.js';

async function until(predicate) {
  const deadline = Date.now() + 5000;
  while (!predicate()) {
    assert.ok(Date.now() < deadline, 'Timed out waiting for decoder');
    await delay(15);
  }
}

test('TETRA does not infer clear voice from control, idle or incomplete encryption metadata', () => {
  const clear = { active: true, encryption: 0, e2ee: 0, speech: 1 };
  assert.equal(tetraSlotLabel(clear, true), 'Voce in chiaro');
  assert.equal(tetraSlotLabel(clear, false), 'Sconosciuto');
  assert.equal(tetraSlotLabel({ ...clear, active: false }, true), 'Controllo / inattivo');
  assert.equal(tetraSlotLabel({ ...clear, encryption: 1 }, true), 'Cifrato (radio)');
  assert.equal(tetraSlotLabel({ ...clear, e2ee: 1 }, true), 'Cifrato (E2EE)');
  assert.doesNotMatch(tetraSlotLabel({ ...clear, e2ee: -1 }, true), /Voce in chiaro/);
  assert.doesNotMatch(tetraSlotLabel({ ...clear, encryption: -1 }, true), /Voce in chiaro/);
  assert.equal(tetraEncryptionLabel(2, true), 'Cifrata (modo 2)');
  assert.equal(tetraEncryptionLabel(0, true), 'In chiaro (modo 0)');
  assert.equal(tetraEncryptionLabel(0, false), 'Sconosciuta');
  assert.equal(tetraEncryptionLabel(-1, true), 'Sconosciuta');
});

test('TETRA preferences preserve the slot and the channel inside the wide spectrum', () => {
  const config = normalizeLiveConfig({ protocol: 'tetra', frequencyMhz: 391.862,
    channelFrequencyMhz: 391.85, tetraSlot: 3 });
  assert.equal(config.channelFrequencyMhz, 391.85);
  assert.equal(config.tetraSlot, 3);
  const stored = normalizePreferences({ version: 1, settings: { live: config,
    profiles: { tetra: config } } });
  assert.deepEqual(normalizePreferences(JSON.parse(JSON.stringify(stored))), stored);
});

test('retunes kill the previous decoder, reject its late output and preserve CU8 pair alignment', async (t) => {
  const dir = mkdtempSync(join(tmpdir(), 'rtl-tetra-test-'));
  const binary = join(dir, 'decoder');
  writeFileSync(binary, `#!/usr/bin/env node
const args = process.argv.slice(2);
const carrier = Number(args[args.indexOf('--carrier') + 1]);
const emit = (value) => console.log(JSON.stringify({protocol:'tetra',event:'status',pid:process.pid,carrier,...value}));
emit({ready:true});
process.stdin.on('data', chunk => emit({bytes:chunk.length, first:chunk[0], second:chunk[1]}));
process.on('SIGTERM', () => { emit({late:true}); process.exit(0); });
`, { mode: 0o755 });
  const source = new PassThrough();
  const payloads = [], errors = [];
  const decoder = new TetraDecoder({ binary, source,
    onPayload: (value) => payloads.push(value), onError: (error) => errors.push(error),
    onDiagnostic: () => {} });
  t.after(async () => { await decoder.stop(); source.destroy(); rmSync(dir, { recursive: true }); });
  await decoder.retune({ centerHz: 391862000, carrierHz: 391850000 });
  await until(() => payloads.some((value) => value.ready));
  const first = payloads.find((value) => value.ready);
  source.write(Buffer.from([10]));
  source.write(Buffer.from([11, 12]));
  await until(() => payloads.some((value) => value.bytes));
  assert.ok(payloads.some((value) => value.bytes === 2 && value.first === 10 && value.second === 11));
  await decoder.retune({ centerHz: 391862000, carrierHz: 392025000 });
  await until(() => payloads.some((value) => value.ready && value.carrier === 392025000));
  source.write(Buffer.from([13]));
  await until(() => payloads.some((value) => value.bytes && value.carrier === 392025000));
  assert.ok(payloads.some((value) => value.carrier === 392025000 && value.first === 12 && value.second === 13));
  assert.ok(!payloads.some((value) => value.late));
  assert.throws(() => process.kill(first.pid, 0), /ESRCH/);
  assert.deepEqual(errors, []);
});

test('decoder spawn failures are surfaced without an unhandled pipe error', async () => {
  const source = new PassThrough();
  const errors = [];
  const decoder = new TetraDecoder({ binary: '/nonexistent/rtl-tetra', source,
    onPayload: () => {}, onError: (error) => errors.push(error), onDiagnostic: () => {} });
  try {
    await decoder.retune({ centerHz: 391850000, carrierHz: 391850000 });
    await until(() => errors.length);
    assert.equal(errors.length, 1);
    assert.equal(errors[0].code, 'ENOENT');
  } finally { await decoder.stop(); source.destroy(); }
});

const native = resolve('build/tetra/rtl-tetra');
test('native decoder accepts fragmented CU8, reports unknown on noise and rejects a partial pair', {
  skip: !existsSync(native) && 'Run make tetra to test the native decoder',
}, () => {
  const args = ['--carrier', '391850000'];
  const noise = Buffer.alloc(240000, 128);
  const result = spawnSync(native, args, { input: noise, encoding: 'utf8' });
  assert.equal(result.status, 0, result.stderr);
  const events = result.stdout.trim().split('\n').map((line) => JSON.parse(line));
  assert.ok(events.length);
  assert.ok(events.every((value) => value.event !== 'audio' && !value.synchronized));
  assert.ok(events.every((value) => value.slots.every((slot) => slot.encryption === -1)));
  assert.equal(spawnSync(native, args, { input: Buffer.from([128]) }).status, 2);
  assert.equal(spawnSync(native, ['--self-test']).status, 0);
  assert.equal(spawnSync(native, [...args, '--grant-slot', '1'], { input: noise }).status, 2);
  assert.equal(spawnSync(native, [...args, '--grant-slot', '1', '--grant-usage', '7',
    '--grant-age-ms', '1501'], { input: noise }).status, 2);
  const seeded = spawnSync(native, [...args, '--grant-slot', '1', '--grant-usage', '7',
    '--grant-age-ms', '100'], { input: noise, encoding: 'utf8' });
  assert.equal(seeded.status, 0, seeded.stderr);
  assert.ok(seeded.stdout.trim().split('\n').map(JSON.parse).every((value) => value.event !== 'audio'));
});

test('receiver TETRA replay forwards unchanged IQ without opening an audio device', {
  skip: !existsSync(resolve('rtl-universal')),
}, () => {
  const samples = Buffer.from([0, 255, 128, 127, 9, 8]);
  const result = spawnSync(resolve('rtl-universal'), ['--mode', 'tetra', '--input', '-',
    '--input-format', 'iq', '--output', 'quiet'], { input: samples });
  assert.equal(result.status, 0, result.stderr.toString());
  assert.deepEqual(result.stdout, samples);
});
