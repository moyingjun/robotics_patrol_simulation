import { createAnnouncer } from '/static/announcer.js';
import { createSpeechTransport } from '/static/speech.mjs';
import { createVoiceEvents } from '/static/voice-events.js';
import { createAudition } from './audition.mjs';

export function mountVoice(host) {
  const native = globalThis.speechSynthesis;
  const title = document.createElement('strong');
  title.textContent = '中文语音';
  const toggle = document.createElement('button');
  const test = document.createElement('button');
  const playback = document.createElement('p');
  const message = document.createElement('p');
  for (const button of [toggle, test]) button.type = 'button';
  toggle.id = 'voice-toggle';
  test.id = 'voice-test';
  test.textContent = '试听';
  playback.id = 'voice-state';
  playback.setAttribute('role', 'status');
  message.id = 'voice-text';
  message.textContent = '这里显示本次巡检的语音文字。';
  host.append(title, toggle, test, playback, message);

  let enabled = false, testing = false;
  const resting = () => enabled ? '已开启，只播报后续巡检事件' : '已关闭，可单独试听';
  function show(state, text) { playback.dataset.playback = state; playback.textContent = text; }
  const announcer = createAnnouncer({
    storageKey: 'w26721.voice.v1', speechSynthesis: native ? createSpeechTransport(native) : undefined,
    onText(event) { message.textContent = event.text; },
    onSpeech(state) {
      if (testing) return;
      if (state === 'start') show('playing', '正在播报本次巡检');
      else if (state === 'unavailable' || state === 'error') show('failed', '巡检播报未能播放，文字仍可查看');
      else show('idle', resting());
    },
  });
  const events = createVoiceEvents({announcer});
  const audition = createAudition({
    // The browser receives a fixed local sample, never arbitrary synthesis text.
    createAudio: () => new Audio('/api/voice/sample.wav'),
    onState(state, reason) {
      const wasTesting = testing;
      testing = state === 'preparing' || state === 'playing';
      test.disabled = testing;
      if (!wasTesting && testing) announcer.setEnabled(false);
      if (wasTesting && !testing) announcer.setEnabled(enabled);
      const text = {
        preparing: '正在准备本机试听', playing: '正在播放本机试听',
        ended: `试听播放已结束 · ${resting()}`,
        failed: ({timeout: '本机试听超时，可重试',
          ended_before_playing: '试听未开始就结束，可重试',
          play_rejected: '浏览器未能播放试听，请检查声音权限后重试',
        }[reason] || '本机试听未能播放，可重试'),
      }[state];
      show(state, text || resting());
    },
  });
  function toggleText() {
    toggle.textContent = enabled ? '关闭播报' : '开启播报';
    toggle.setAttribute('aria-pressed', String(enabled));
  }
  toggleText();
  show('idle', resting());
  toggle.onclick = () => {
    enabled = !enabled;
    if (!testing) { announcer.setEnabled(enabled); show('idle', resting()); }
    toggleText();
  };
  test.onclick = () => audition.play();
  return {
    update: (status) => events.update(status),
    reset() {
      // Reset actual mission events without treating a sample as a mission event.
      audition.stop();
      events.reset();
      message.textContent = '这里显示本次巡检的语音文字。';
    },
    destroy() { audition.destroy(); events.destroy(); announcer.destroy(); },
  };
}
