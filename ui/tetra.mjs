import { spawn } from 'node:child_process';
import { createInterface } from 'node:readline';
import { Transform } from 'node:stream';

function terminate(child) {
  if (!child || child.exitCode !== null || child.signalCode !== null) return Promise.resolve();
  return new Promise((resolve) => {
    const timer = setTimeout(() => child.kill('SIGKILL'), 750);
    child.once('close', () => { clearTimeout(timer); resolve(); });
    child.kill('SIGTERM');
  });
}

// Owns only a decoder, never the USB device. During retunes IQ is drained so
// the receiver cannot block behind a stopped decoder or accumulate stale IQ.
export class TetraDecoder {
  constructor({ binary, source, onPayload, onError, onDiagnostic }) {
    Object.assign(this, { binary, source, onPayload, onError, onDiagnostic });
    this.upstream = source;
    let pending = null;
    this.source = new Transform({ transform(chunk, encoding, done) {
      const bytes = pending === null ? chunk : Buffer.concat([Buffer.from([pending]), chunk]);
      pending = bytes.length % 2 ? bytes[bytes.length - 1] : null;
      done(null, bytes.subarray(0, bytes.length - bytes.length % 2));
    } });
    source.pipe(this.source);
    source.on('error', (error) => this.onError(error));
    this.child = null;
    this.generation = 0;
    this.transition = Promise.resolve();
    this.source.on('error', (error) => this.onError(error));
    this.source.resume();
  }

  suspend() {
    const generation = ++this.generation;
    if (this.child) this.source.unpipe(this.child.stdin);
    this.source.resume();
    this.onPayload({ protocol: 'tetra', event: 'reset', generation });
    return generation;
  }

  retune({ centerHz, carrierHz, slot = 0, grant = null }) {
    const generation = this.suspend();
    this.transition = this.transition.then(async () => {
      await terminate(this.child);
      this.child = null;
      if (generation !== this.generation) return;
      const args = [
        '--rate', '2400000', '--offset', String(carrierHz - centerHz),
        '--carrier', String(carrierHz), '--slot', String(slot),
      ];
      const age = grant ? Date.now() - grant.receivedAt : Infinity;
      if (grant?.encryption === 0 && grant.e2ee === 0 && grant.speech === 1
          && grant.frequency_hz === carrierHz && age >= 0 && age <= 1500
          && Number.isInteger(grant.slot) && grant.slot >= 1 && grant.slot <= 4
          && Number.isInteger(grant.usage_marker) && grant.usage_marker >= -1 && grant.usage_marker <= 63) {
        args.push('--grant-slot', String(grant.slot), '--grant-usage', String(grant.usage_marker),
          '--grant-age-ms', String(age));
      }
      const child = spawn(this.binary, args, { stdio: ['pipe', 'pipe', 'pipe'] });
      this.child = child;
      let failed = false;
      const fail = (error) => {
        if (failed || generation !== this.generation) return;
        failed = true;
        this.source.unpipe(child.stdin);
        this.source.resume();
        this.onError(error);
      };
      child.on('error', fail);
      child.stdin.on('error', (error) => {
        if (error.code !== 'EPIPE') fail(error);
      });
      child.on('close', (code, signal) => {
        fail(new Error(`Decoder TETRA terminato (${code ?? signal})`));
      });
      const lines = createInterface({ input: child.stdout, crlfDelay: Infinity });
      lines.on('line', (line) => {
        if (generation !== this.generation || failed) return;
        try {
          const payload = JSON.parse(line);
          if (payload.protocol !== 'tetra') return;
          this.onPayload({ ...payload, generation });
        } catch { fail(new Error('Risposta non valida dal decoder TETRA')); }
      });
      const diagnostics = createInterface({ input: child.stderr, crlfDelay: Infinity });
      diagnostics.on('line', (line) => {
        if (generation === this.generation && /error|fail/i.test(line)) this.onDiagnostic(line);
      });
      this.source.pipe(child.stdin, { end: false });
    }).catch((error) => this.onError(error));
    return this.transition;
  }

  async stop() {
    this.suspend();
    await this.transition;
    await terminate(this.child);
    this.child = null;
    this.upstream.unpipe(this.source);
    this.upstream.resume();
    this.source.destroy();
  }
}
