// Bounded, disposable playback queue. Audio is enabled by an explicit gesture.
export class TetraAudio {
  constructor() {
    this.enabled = false;
    this.context = null;
    this.sources = new Set();
    this.nextTime = 0;
  }

  async toggle() {
    if (this.enabled) {
      this.enabled = false;
      this.clear();
    } else {
      this.context ||= new AudioContext();
      await this.context.resume();
      this.enabled = true;
    }
    return this.enabled;
  }

  clear() {
    for (const source of this.sources) source.stop();
    this.sources.clear();
    this.nextTime = 0;
  }

  play(payload) {
    if (!this.enabled || this.context?.state !== 'running'
        || payload.sample_rate !== 8000 || typeof payload.pcm_s16le !== 'string'
        || payload.pcm_s16le.length > 20000) return;
    const bytes = Uint8Array.from(atob(payload.pcm_s16le), (char) => char.charCodeAt(0));
    if (!bytes.length || bytes.length % 2) return;
    const view = new DataView(bytes.buffer);
    const buffer = this.context.createBuffer(1, bytes.length / 2, 8000);
    const samples = buffer.getChannelData(0);
    for (let i = 0; i < samples.length; i++) samples[i] = view.getInt16(i * 2, true) / 32768;
    const now = this.context.currentTime;
    if (this.nextTime > now + 0.4) this.clear();
    const source = this.context.createBufferSource();
    source.buffer = buffer;
    source.connect(this.context.destination);
    this.sources.add(source);
    source.onended = () => this.sources.delete(source);
    const start = Math.max(now + 0.04, this.nextTime);
    source.start(start);
    this.nextTime = start + buffer.duration;
  }
}
