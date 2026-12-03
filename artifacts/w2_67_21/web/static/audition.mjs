/**
 * Audition controller for a single trusted, same-origin WAV file.
 *
 * The controller is intentionally standalone:
 *  - `createAudio` is supplied by the caller and must synchronously build a
 *    fresh, configured HTMLAudioElement (src, volume, preload, ...).
 *  - DOM events are bound before `audio.play()` is invoked.  `play()` calls
 *    `audio.play()` synchronously, so a click handler can call it directly
 *    without awaiting a network round trip first.
 *  - No Web Speech, no fetched text and no on-device settings are involved.
 *
 * State contract (`onState(state, reason)`):
 *  - `preparing` is emitted synchronously when `play()` is invoked.
 *  - `playing` is emitted only from the DOM `playing` event.
 *  - `ended` is emitted only if `playing` was seen before the DOM `ended`.
 *  - `ended` before `playing` is a failure with reason `ended_before_playing`.
 *  - playback rejection / DOM error / playback timeout are failures with clear
 *    reasons; `stop()` reports `idle` with reason `stopped`.
 *
 * Every attempt owns its audio element and closures.  A stop/failure/destroy
 * cancels that attempt (removes listeners, clears the timer, pauses the
 * element), so stale events or late promise rejections from an older attempt
 * can never update a newer one.  No callback or timer fires after destroy().
 */

const EVENTS = ['playing', 'ended', 'error'];

const REASON = Object.freeze({
  CREATE_FAILED: 'create_failed',
  PLAY_REJECTED: 'play_rejected',
  PLAY_THREW: 'play_threw',
  AUDIO_ERROR: 'audio_error',
  TIMEOUT: 'timeout',
  ENDED_BEFORE_PLAYING: 'ended_before_playing',
  STOPPED: 'stopped',
});

export function createAudition({
  createAudio,
  onState,
  timeoutMs = 15000,
  setTimer = setTimeout,
  clearTimer = clearTimeout,
} = {}) {
  if (typeof createAudio !== 'function') {
    throw new TypeError('createAudition requires a createAudio function');
  }

  // The attempt currently allowed to influence state.  stale events and
  // rejections carry an old record and compare `active === record`.
  let active = null;
  let destroyed = false;
  let currentState = 'idle';

  function emit(state, reason) {
    if (destroyed) return;
    currentState = state;
    if (typeof onState === 'function') onState(state, reason);
  }

  function isCurrent(record) {
    return !destroyed && active === record && !record.settled;
  }

  function clearAttemptTimer(record) {
    if (!record.hasTimer) return;
    record.hasTimer = false;
    const id = record.timer;
    record.timer = null;
    try {
      clearTimer(id);
    } catch (_) {
      // Timer cancellation is best-effort; the attempt is already stale.
    }
  }

  function removeAttemptListeners(record) {
    const { audio, handlers } = record;
    if (!audio || !handlers) return;
    for (const type of EVENTS) {
      try {
        audio.removeEventListener(type, handlers[type]);
      } catch (_) {
        // Ignore teardown errors from non-standard mocks.
      }
    }
    record.handlers = null;
  }

  function release(record, pause) {
    clearAttemptTimer(record);
    removeAttemptListeners(record);
    if (pause && record.audio && typeof record.audio.pause === 'function') {
      try {
        record.audio.pause();
      } catch (_) {
        // Pausing an abandoned element is best-effort.
      }
    }
    if (active === record) active = null;
  }

  function cancelActive(pause) {
    const record = active;
    if (!record) return;
    record.settled = true;
    release(record, pause);
  }

  function fail(record, reason) {
    if (!isCurrent(record)) return;
    record.settled = true;
    release(record, true);
    emit('failed', reason);
  }

  function succeed(record) {
    if (!isCurrent(record)) return;
    record.settled = true;
    release(record, false);
    emit('ended');
  }

  function handlePlaying(record) {
    if (!isCurrent(record) || record.playing) return;
    record.playing = true;
    // The fixed local clip is shorter than the deadline; a stalled clip after
    // `playing` must still reach a terminal failure rather than lock the button.
    emit('playing');
  }

  function handleEnded(record) {
    if (!isCurrent(record)) return;
    if (!record.playing) {
      fail(record, REASON.ENDED_BEFORE_PLAYING);
      return;
    }
    succeed(record);
  }

  function handleError(record) {
    fail(record, REASON.AUDIO_ERROR);
  }

  function play() {
    if (destroyed || active) return;

    // Reserve the attempt before notifying observers: if `onState` reacts by
    // calling stop()/destroy() the reservation is cancelled consistently.
    const record = {
      audio: null,
      handlers: null,
      playing: false,
      settled: false,
      timer: null,
      hasTimer: false,
    };
    active = record;

    emit('preparing');
    if (!isCurrent(record)) return;

    let audio;
    try {
      audio = createAudio();
    } catch (_) {
      fail(record, REASON.CREATE_FAILED);
      return;
    }
    if (
      !audio ||
      typeof audio.addEventListener !== 'function' ||
      typeof audio.removeEventListener !== 'function' ||
      typeof audio.play !== 'function'
    ) {
      fail(record, REASON.CREATE_FAILED);
      return;
    }
    record.audio = audio;

    // Bind before calling play(): a mock or fast local WAV may dispatch
    // `playing`/`ended` synchronously from inside play().
    record.handlers = {
      playing: () => handlePlaying(record),
      ended: () => handleEnded(record),
      error: () => handleError(record),
    };
    for (const type of EVENTS) {
      audio.addEventListener(type, record.handlers[type]);
    }

    if (!isCurrent(record)) return;

    record.hasTimer = true;
    record.timer = setTimer(() => {
      if (!isCurrent(record)) return;
      fail(record, REASON.TIMEOUT);
    }, timeoutMs);

    if (!isCurrent(record)) return;

    let result;
    try {
      // Synchronous on purpose: preserves the user-gesture/autoplay context.
      result = audio.play();
    } catch (_) {
      fail(record, REASON.PLAY_THREW);
      return;
    }

    if (result && typeof result.then === 'function') {
      result.then(undefined, () => {
        // A late rejection from a cancelled attempt is ignored because the
        // record is no longer active.
        if (isCurrent(record)) fail(record, REASON.PLAY_REJECTED);
      });
    }
  }

  function stop() {
    if (destroyed) return;
    cancelActive(true);
    if (currentState !== 'idle') emit('idle', REASON.STOPPED);
  }

  function destroy() {
    if (destroyed) return;
    destroyed = true;
    cancelActive(true);
  }

  return { play, stop, destroy };
}

export default createAudition;
