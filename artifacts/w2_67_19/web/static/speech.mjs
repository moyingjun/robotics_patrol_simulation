// Web Speech is preferred. Windows local synthesis supplies audio when the
// browser ends an utterance before it starts or reports a synthesis error.
export function createSpeechTransport(native) {
  const audio = new Audio();
  let active = null;
  let useWave = false;

  function release(job) {
    if (active !== job) return;
    active = null;
    job.abort.abort();
    audio.onplaying = null;
    audio.onended = null;
    audio.onerror = null;
    if (job.url) {
      audio.pause();
      audio.removeAttribute('src');
      audio.load();
      URL.revokeObjectURL(job.url);
    }
  }

  async function playWave(job) {
    const fail = error => {
      if (active !== job) return;
      release(job);
      job.error({ error, transport: 'windows-winrt-wav' });
    };
    try {
      const response = await fetch('/api/voice/wav', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ text: job.utterance.text }),
        signal: job.abort.signal,
      });
      if (!response.ok) throw new Error('windows-local-voice-unavailable');
      const wave = await response.blob();
      if (active !== job) return;
      job.url = URL.createObjectURL(wave);
      audio.onplaying = () => {
        if (active !== job || job.started) return;
        job.started = true;
        useWave = true;
        job.start({ transport: 'windows-winrt-wav' });
      };
      audio.onended = () => {
        if (active !== job) return;
        const elapsedTime = audio.currentTime;
        release(job);
        job.end({ transport: 'windows-winrt-wav', elapsedTime });
      };
      audio.onerror = () => fail('windows-local-audio-playback-failed');
      audio.src = job.url;
      await audio.play();
    } catch (error) {
      fail(error.message);
    }
  }

  return {
    getVoices() {
      return native.getVoices();
    },
    speak(utterance) {
      const job = {
        utterance, start: utterance.onstart, end: utterance.onend, error: utterance.onerror,
        started: false, abort: new AbortController(), queuedAt: performance.now(),
      };
      active = job;
      if (useWave) {
        void playWave(job);
        return;
      }
      utterance.onstart = event => {
        if (active !== job) return;
        job.started = true;
        job.start(event);
      };
      utterance.onend = event => {
        if (active !== job) return;
        if (!job.started && performance.now() - job.queuedAt < 250) {
          void playWave(job);
          return;
        }
        release(job);
        job.end(event);
      };
      utterance.onerror = event => {
        if (active !== job) return;
        if (!job.started) {
          void playWave(job);
          return;
        }
        release(job);
        job.error(event);
      };
      try {
        native.speak(utterance);
      } catch {
        void playWave(job);
      }
    },
    cancel() {
      if (active) release(active);
      native.cancel();
    },
  };
}
