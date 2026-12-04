import { createAnnouncer } from "/static/announcer.js";
import { createSpeechTransport } from "/static/speech.mjs";
import { createVoiceEvents } from "/static/voice-events.js";

export function mountVoice(host) {
  const native = globalThis.speechSynthesis;
  const transport = native ? createSpeechTransport(native) : undefined;
  const title = document.createElement("strong");
  title.textContent = "中文语音";
  const toggle = document.createElement("button");
  const test = document.createElement("button");
  const playback = document.createElement("p");
  const message = document.createElement("p");
  for (const button of [toggle, test]) button.type = "button";
  toggle.id = "voice-toggle";
  test.id = "voice-test";
  test.textContent = "试听";
  playback.id = "voice-state";
  playback.setAttribute("role", "status");
  message.id = "voice-text";
  message.textContent = "这里显示本次巡检的语音文字。";
  host.append(title, toggle, test, playback, message);

  let enabled = false;
  let audition = false;
  let auditionTimer;
  const resting = () => enabled ? "已开启，只播报后续巡检事件" : "已关闭，可单独试听";
  const failure = "本机中文语音未能播放，文字仍可查看";
  const announcer = createAnnouncer({
    storageKey: "w26719.voice.v1", speechSynthesis: transport,
    onText(event) { message.textContent = event.text; },
    onSpeech(phase) {
      if (audition) return;
      playback.textContent = phase === "start" ? "正在播报本次巡检"
        : ["unavailable", "error"].includes(phase) ? failure : resting();
    },
  });
  const events = createVoiceEvents({ announcer });

  function renderToggle() {
    toggle.textContent = enabled ? "关闭播报" : "开启播报";
    toggle.setAttribute("aria-pressed", String(enabled));
    playback.textContent = resting();
  }
  renderToggle();
  toggle.onclick = () => {
    enabled = !enabled;
    if (!audition) announcer.setEnabled(enabled);
    renderToggle();
  };

  function endAudition(text = resting()) {
    if (!audition) return;
    audition = false;
    clearTimeout(auditionTimer);
    test.disabled = false;
    playback.textContent = text;
    announcer.setEnabled(enabled);
  }
  test.onclick = () => {
    if (audition) return;
    let voice;
    try {
      voice = native?.getVoices().find((item) => item.localService && /^zh[-_]CN$/i.test(item.lang))
        || native?.getVoices().find((item) => item.localService && /^(zh|cmn)([-_]|$)/i.test(item.lang));
    } catch { /* Show the same unavailable state. */ }
    if (!transport || !voice || typeof SpeechSynthesisUtterance !== "function") {
      playback.textContent = failure;
      return;
    }
    announcer.setEnabled(false);
    audition = true;
    test.disabled = true;
    playback.textContent = "正在准备试听";
    const utterance = new SpeechSynthesisUtterance("这是一段中文语音试听。巡检事件会在播报开启后播放。");
    utterance.voice = voice;
    utterance.lang = voice.lang;
    utterance.onstart = () => { if (audition) playback.textContent = "正在播放试听"; };
    utterance.onend = () => endAudition(`试听已播放 · ${resting()}`);
    utterance.onerror = () => endAudition(failure);
    auditionTimer = setTimeout(() => { transport.cancel(); endAudition(failure); }, 16000);
    try { transport.speak(utterance); } catch { endAudition(failure); }
  };

  return {
    update: (status) => events.update(status),
    reset() {
      if (audition) transport?.cancel();
      endAudition();
      events.reset();
      message.textContent = "这里显示本次巡检的语音文字。";
    },
    destroy() {
      if (audition) transport?.cancel();
      endAudition();
      events.destroy();
      announcer.destroy();
    },
  };
}
