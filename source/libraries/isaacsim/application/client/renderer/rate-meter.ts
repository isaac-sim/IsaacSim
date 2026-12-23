// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// Frames per second, from a counter that only goes up.
//
// Kept apart from the viewport because the arithmetic is the part worth pinning: a rate
// derived from two samples a moment apart is noisy, one derived over too long a window
// lags, and a counter that restarts -- which is exactly what a scene switch does to a
// publisher -- must not read as a huge negative rate or a spike.

//: How much history to average over. Long enough to be steady at ~20 fps, short enough
//: that the number still reacts when a stream stalls.
const DEFAULT_WINDOW_MS = 2000;

//: Below this the rate is reported as a word rather than a number.
//:
//: A viewport with nothing to draw is not running slowly, it is running not at all, and
//: "0 fps" invites the reader to treat that as a performance number -- which is what
//: prompted this: a stopped world publishes no frames at all, correctly, and the readout
//: said "0 fps" as though something were wrong. The threshold rather than an exact zero
//: matters too, because `Math.round(0.4)` is also 0.
//:
//: Same value and same reasoning as sim_viewer_omniui's IDLE_FRAME_RATE, so the two apps
//: describe the same condition the same way.
export const IDLE_FPS = 0.5;

/**
 * Say what a measured rate means, rather than only how large it is.
 *
 * Zero frames per second is the correct and expected reading whenever the world is not
 * advancing and the camera is still: the publisher skips work nobody is waiting for. The
 * same zero during play is a fault. One number, two opposite meanings, so the run state is
 * what separates them.
 *
 * omniui's HUD stops at `idle`; this adds `stalled`, because calling a stopped stream
 * "idle" while the simulation is running would be actively misleading.
 *
 * @param state
 * @param state.fps Measured rate, or null when there is not enough to say.
 * @param state.runState The host's run state, e.g. 'playing' | 'stopped'.
 * @returns Label text and its severity.
 */
export function describeFrameRate({ fps, runState }: { fps: number | null | undefined; runState?: string | null }): {
  text: string;
  level: 'ok' | 'warn';
} {
  // Null is "no measurement yet", not "no frames": a scene switch resets the meter, and a
  // blank label is the honest thing to show until two samples exist.
  if (fps === null || fps === undefined) return { text: '', level: 'ok' };
  if (fps >= IDLE_FPS) return { text: `${Math.round(fps)} fps`, level: 'ok' };
  return runState === 'playing' ? { text: 'stalled', level: 'warn' } : { text: 'idle', level: 'ok' };
}

/**
 * A sliding-window rate meter over a monotonic counter.
 */
export function createRateMeter({ windowMs = DEFAULT_WINDOW_MS } = {}) {
  let samples: { t: number; count: number }[] = [];

  return {
    /** Record a cumulative count observed at `atMs`. */
    sample(count: number, atMs: number) {
      const last = samples[samples.length - 1];
      // A counter that went backwards is a new counter, not negative progress. The
      // publishers restart theirs when the world is rebuilt, so this is a real case.
      if (last && count < last.count) samples = [];
      samples.push({ t: atMs, count });
      const cutoff = atMs - windowMs;
      while (samples.length > 2 && samples[0]!.t < cutoff) samples.shift();
    },

    /** Frames per second over the window, or null until there is enough to say. */
    fps() {
      if (samples.length < 2) return null;
      const first = samples[0]!;
      const last = samples[samples.length - 1]!;
      const seconds = (last.t - first.t) / 1000;
      if (seconds <= 0) return null;
      return (last.count - first.count) / seconds;
    },

    reset() {
      samples = [];
    },
  };
}
