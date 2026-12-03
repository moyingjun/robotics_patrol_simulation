const VOICE_ORDER = [
  "zh-cn", "zh-hans-cn", "cmn-cn", "cmn-hans-cn", "zh-hans", "cmn-hans",
  "cmn", "zh-sg", "zh-hans-sg", "cmn-tw", "zh-tw", "zh-hant-tw", "zh-hant", "zh",
];
const QUEUE_LIMIT = 8;
const SPEECH_TIMEOUT_MS = 20_000;

const TEMPLATES = new Map(Object.entries({
  SYSTEM_READY: () => "仓储巡检系统已启动。",
  MISSION_STARTED: () => "任务已开始，正在执行目标序列。",
  STATION_CAPTURING: (station) => `已到达 ${station} 观察站，正在拍照留证。`,
  STATION_SKIPPED: (station) => `${station} 观察站未能完成，已记录失败。`,
  STATION_REVIEW: (station) => `${station} 观察站结果已更新，有货位需要复核。`,
  STATION_MATCHED: (station) => `${station} 观察站的货物摆放与商品信息已对齐，照片已留证。`,
  STATION_RESULT: (station) => `${station} 观察站的货位结果已更新。`,
  STATION_ARRIVED: (station) => `已到达 ${station} 观察点，开始采集货物信息。`,
  OBSERVATION_COMPLETED: (station, status) => {
    if (status === "UNKNOWN") return `${station} 观察点检查完成，库存状态未知，无法确认。`;
    if (status === "NORMAL") return `${station} 观察点检查完成，未发现异常。`;
    return `${station} 观察点检查完成。`;
  },
  INVENTORY_ANOMALY_CONFIRMED: (station) => `注意，${station} 货位发现库存异常，请检查。`,
  NAV_RETRY: () => "导航遇到问题，正在尝试重新规划。",
  MISSION_PAUSED: () => "巡检任务已暂停。",
  MISSION_RESUMED: () => "巡检任务已恢复。",
  RETURNING_HOME: () => "机器人正在返回 HOME，实际完成情况请查看结果。",
  MISSION_STOPPED: () => "本次任务已停止，请等待停稳确认。",
  MISSION_COMPLETED: () => "本次自主巡检已经完成。",
  REPORT_READY: () => "巡检报告已经生成。",
  MISSION_FAILED: () => "本次任务未完整完成，请检查任务状态与结果。",
}));
const STATION_EVENTS = new Set([
  "STATION_ARRIVED", "OBSERVATION_COMPLETED", "INVENTORY_ANOMALY_CONFIRMED",
]);
const INTERRUPTING_TERMINALS = new Set(["MISSION_STOPPED", "MISSION_FAILED"]);

function isRecord(value) {
  return value !== null && typeof value === "object" && !Array.isArray(value);
}

function isId(value) {
  return typeof value === "string" && value.length > 0 && value.length <= 512
    && value.trim() === value && !/[\u0000-\u001f\u007f]/u.test(value);
}

function formatEvent(event, formatText) {
  if (!isRecord(event)) return null;
  const { id, type, runId, stationId, data = {} } = event;
  const template = TEMPLATES.get(type);
  if (!template || !isId(id) || !isRecord(data)) return null;
  if ((type !== "SYSTEM_READY" || runId !== undefined) && !isId(runId)) return null;
  if ((STATION_EVENTS.has(type) || stationId !== undefined)
      && (typeof stationId !== "string" || !/^[A-Za-z0-9][A-Za-z0-9_.-]{0,31}$/u.test(stationId))) {
    return null;
  }

  const status = type === "OBSERVATION_COMPLETED" ? data.status : undefined;
  if (status !== undefined && status !== "NORMAL" && status !== "UNKNOWN") return null;
  if (type === "INVENTORY_ANOMALY_CONFIRMED" && data.status === "UNKNOWN") return null;

  const terminal = INTERRUPTING_TERMINALS.has(type);
  const priority = terminal || type === "INVENTORY_ANOMALY_CONFIRMED" ? "high" : "normal";
  const fallback = template(stationId, status);
  const text = formatText?.(event, fallback) ?? fallback;
  return Object.freeze({ id, type, runId, stationId, text, priority });
}

function browserStorage() {
  try {
    return globalThis.sessionStorage;
  } catch {
    return undefined;
  }
}

function selectVoice(synthesis) {
  let selected;
  let bestRank = VOICE_ORDER.length;
  for (const voice of synthesis.getVoices()) {
    if (voice?.localService !== true || typeof voice.lang !== "string") continue;
    const rank = VOICE_ORDER.indexOf(voice.lang.toLowerCase().replaceAll("_", "-"));
    if (rank >= 0 && rank < bestRank) {
      selected = voice;
      bestRank = rank;
    }
  }
  return selected;
}

export function createAnnouncer({
  onText,
  formatText,
  onSpeech = () => {},
  enabled = false,
  storage = browserStorage(),
  storageKey = "w26717.voice.v1",
  speechSynthesis = globalThis.speechSynthesis,
  Utterance = globalThis.SpeechSynthesisUtterance,
} = {}) {
  if (typeof onText !== "function") throw new TypeError("onText must be a function");
  if (!isId(storageKey)) throw new TypeError("storageKey must be a non-empty string");

  const seenIds = new Set();
  const pending = [];
  let voiceEnabled = enabled === true;
  let destroyed = false;
  let active = null;
  let pumpScheduled = false;

  function remember(id) {
    if (seenIds.has(id)) return false;
    const key = `${storageKey}:${id}`;
    try {
      if (storage?.getItem(key) === "1") return false;
      storage?.setItem(key, "1");
    } catch {
      // Session storage can be blocked or full. Keep current-page deduplication.
    }
    seenIds.add(id);
    return true;
  }

  function releaseActive(speech) {
    active = null;
    clearTimeout(speech.timer);
    speech.utterance.onstart = null;
    speech.utterance.onend = null;
    speech.utterance.onerror = null;
  }

  function cancelActive() {
    if (!active) return;
    onSpeech("cancel", active.announcement, active.utterance.voice);
    releaseActive(active);
    try {
      speechSynthesis.cancel();
    } catch {
      // The local state is already released, even if the browser service fails.
    }
  }

  function schedulePump() {
    if (pumpScheduled || pending.length === 0) return;
    pumpScheduled = true;
    queueMicrotask(() => {
      pumpScheduled = false;
      pump();
    });
  }

  function pump() {
    if (!voiceEnabled || pending.length === 0) return;
    if (active) {
      if (active.priority === "high" || pending[0].priority !== "high") return;
      cancelActive();
    }

    let voice;
    try {
      voice = typeof Utterance === "function" && speechSynthesis && selectVoice(speechSynthesis);
    } catch {
      // Keep text delivery available when the browser cannot enumerate voices.
    }
    if (!voice) {
      onSpeech("unavailable", pending[0]);
      pending.length = 0;
      return;
    }

    const announcement = pending.shift();
    let speech;
    try {
      const utterance = new Utterance(announcement.text);
      utterance.voice = voice;
      utterance.lang = voice.lang;
      speech = { priority: announcement.priority, announcement, utterance, timer: undefined };
      active = speech;

      const finish = (phase, event) => {
        if (active !== speech) return;
        onSpeech(phase, announcement, voice, event?.error, event?.elapsedTime, event?.transport);
        releaseActive(speech);
        schedulePump();
      };
      utterance.onstart = (event) => {
        if (active === speech) onSpeech("start", announcement, voice, undefined, undefined, event?.transport);
      };
      utterance.onend = (event) => finish("end", event);
      utterance.onerror = (event) => finish("error", event);
      speech.timer = setTimeout(() => {
        if (active !== speech) return;
        cancelActive();
        schedulePump();
      }, SPEECH_TIMEOUT_MS);
      speechSynthesis.speak(utterance);
    } catch {
      if (speech && active === speech) cancelActive();
      schedulePump();
    }
  }

  function enqueue(announcement) {
    const firstNormal = pending.findIndex((item) => item.priority === "normal");
    if (pending.length === QUEUE_LIMIT) {
      if (announcement.priority === "normal" || firstNormal === -1) return;
      pending.splice(firstNormal, 1);
    }
    if (announcement.priority === "high" && firstNormal !== -1) {
      pending.splice(firstNormal, 0, announcement);
    } else {
      pending.push(announcement);
    }
    schedulePump();
  }

  function stop() {
    pending.length = 0;
    cancelActive();
  }

  return {
    notify(event) {
      if (destroyed) return false;
      const announcement = formatEvent(event, formatText);
      if (!announcement || !remember(announcement.id)) return false;

      queueMicrotask(() => {
        if (destroyed) return;
        try {
          onText(announcement);
        } catch {
          // Keep delivery independent of the caller's text renderer.
        }
      });

      if (voiceEnabled) {
        if (INTERRUPTING_TERMINALS.has(announcement.type)) {
          for (let index = pending.length - 1; index >= 0; index -= 1) {
            const item = pending[index];
            if (item.priority === "normal" && item.runId === announcement.runId) {
              pending.splice(index, 1);
            }
          }
        }
        enqueue(announcement);
      }
      return true;
    },

    setEnabled(value) {
      if (destroyed) return;
      voiceEnabled = value === true;
      if (!voiceEnabled) stop();
    },

    stop,

    destroy() {
      destroyed = true;
      voiceEnabled = false;
      stop();
      seenIds.clear();
    },
  };
}
