// Deterministic receiver/decoder doubles for exercising API and browser wiring.
// No RF or speech codec is simulated: audio is emitted only after the backend
// transfers the expected clear allocation to a freshly started decoder.
import { spawn } from 'node:child_process';
import { createInterface } from 'node:readline';
import { mkdtempSync, writeFileSync, rmSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join, resolve } from 'node:path';
import { pathToFileURL } from 'node:url';

export async function scanFixture() {
  const dir = mkdtempSync(join(tmpdir(), 'rtl-tetra-scan-'));
  const receiver = join(dir, 'receiver.mjs'), decoder = join(dir, 'decoder.mjs');
  writeFileSync(receiver, `#!/usr/bin/env node
import fs from 'node:fs';
import readline from 'node:readline';
let center = 390500000;
setInterval(() => {
  fs.writeSync(5, Buffer.alloc(8192, 128));
  const bins = Array.from({length:1024},(_,i)=>-80+45*Math.exp(-((Math.abs(center-1200000+i*2400000/1024-390600000)/9000)**4)));
  fs.writeSync(3,JSON.stringify({type:'spectrum',center_hz:center,sample_rate:2400000,fft_size:1024,bins})+'\\n');
},40);
readline.createInterface({input:fs.createReadStream(null,{fd:4})}).on('line',line=>{
  const [cmd,hz]=line.split(' ');
  if(cmd==='TUNE'){center=Number(hz);console.error('[CONTROL] event=tuned frequency_hz='+hz);}
  if(cmd==='CHANNEL')console.error('[CONTROL] event=channel frequency_hz='+hz+' center_hz='+center+' offset_hz='+(Number(hz)-center));
});
process.on('SIGINT',()=>process.exit(0));
`, { mode: 0o755 });
  writeFileSync(decoder, `#!/usr/bin/env node
const args=process.argv.slice(2), value=(key)=>Number(args[args.indexOf(key)+1]);
const carrier=value('--carrier'), seeded=args.includes('--grant-slot')&&value('--grant-slot')===3
  &&value('--grant-usage')===9&&value('--grant-age-ms')<=1500;
const send=(event)=>console.log(JSON.stringify({protocol:'tetra',...event}));
process.stdin.resume();
setInterval(()=>{
  send({event:'status',synchronized:carrier===390600000||carrier===390900000,
    mcc:222,mnc:1,slots:[],valid_events:10,audio_frames:0});
  if(carrier===390600000)send({event:'grant',frequency_hz:390900000,slot:3,
    usage_marker:9,encryption:0,e2ee:0,speech:1});
  if(carrier===390900000&&seeded)send({event:'audio',slot:3,sample_rate:8000,
    pcm_s16le:Buffer.alloc(960).toString('base64')});
},100);
`, { mode: 0o755 });
  const server = spawn(process.execPath, ['ui/server.mjs'], {
    cwd: resolve('.'), env: { ...process.env, RTL_UI_PORT: '0', RTL_UNIVERSAL_BIN: receiver,
      RTL_TETRA_BIN: decoder }, stdio: ['ignore', 'pipe', 'pipe'],
  });
  let errors = '';
  server.stderr.on('data', (data) => { errors += data; });
  async function close() {
    server.kill('SIGTERM');
    await new Promise((done) => {
      if (server.exitCode !== null) return done();
      const timer = setTimeout(() => server.kill('SIGKILL'), 4000);
      server.once('close', () => { clearTimeout(timer); done(); });
    });
    rmSync(dir, { recursive: true, force: true });
  }
  const base = await new Promise((done, reject) => {
    const timer = setTimeout(() => reject(new Error('Fixture did not start: ' + errors)), 5000);
    createInterface({ input: server.stdout }).on('line', (line) => {
      const url = line.match(/http:\/\/127\.0\.0\.1:\d+/)?.[0];
      if (url) { clearTimeout(timer); done(url); }
    });
    server.once('error', (error) => { clearTimeout(timer); reject(error); });
    server.once('exit', () => { clearTimeout(timer); reject(new Error(errors)); });
  }).catch(async (error) => { await close(); throw error; });
  return { base, close };
}

if (process.argv[1] && import.meta.url === pathToFileURL(resolve(process.argv[1])).href) {
  const fixture = await scanFixture();
  console.log(fixture.base);
  process.on('SIGTERM', async () => { await fixture.close(); process.exit(0); });
  process.on('SIGINT', async () => { await fixture.close(); process.exit(0); });
}
