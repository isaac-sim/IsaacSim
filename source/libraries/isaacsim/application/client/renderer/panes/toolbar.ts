// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
interface PlayRequest {
  playing: boolean;
  at: number;
}
type ButtonName = 'playpause' | 'step' | 'stop';
//
// Transport controls mounted through the shared panel registry.
//
// The readouts come from /state and only from /state. The toolbar reading "playing"
// while the host is paused is exactly the class of bug that arrangement rules out.
//
// The play/pause TOGGLE is the one exception, and it has to be. /state is polled every
// 200 ms and the host takes another 136-344 ms to reconcile a transition, so a click had
// no visible effect for up to half a second -- which reads as "Play did nothing" and
// invites a second click. That second click is the damage: by then the button may have
// learned the world is playing, so the toggle sends `pause` and the simulation stops. The
// user pressed Play twice and ended up paused.
//
// So the toggle shows what was ASKED FOR until the host confirms it or a deadline passes,
// and `transportView` is that rule. The host still wins: a request that never lands is
// forgotten, and the button snaps back to whatever /state says.
//
// The buttons are icon-only -- they sit in a narrow strip beside the viewport -- so the
// play/pause toggle says which it is through its glyph and its title, and nothing here
// writes a label. Apps enable this panel through their panels list.

import * as state from './../state.js';
import { run } from './../commands.js';
import { icon } from './../icons.js';
import { mountTransformTools } from './transform-tools.js';

//: How long the toggle will show a request the host has not confirmed. Long enough to
//: cover a slow reconciliation, short enough that a command which never lands does not
//: leave the button lying about the world.
const REQUEST_GRACE_MS = 2000;

/**
 * What the play/pause toggle should show.
 *
 * The grace period is suspended while the host is resetting and its playback state is
 * unsettled. A rejected control request clears its optimistic state immediately.
 *
 * @param hostPlaying The newest run state from /state.
 * @param request The pending click, if any.
 * @param now `performance.now()`.
 * @param resetting Whether the host has a reset queued or applying.
 * @returns `pending` is true while showing a
 *   request the host has not yet confirmed.
 */
export function transportView(hostPlaying: boolean, request: PlayRequest | null, now: number, resetting = false) {
  if (!request) return { playing: hostPlaying, pending: false };
  // Confirmed, or given up on. Either way the host is the authority again.
  if (hostPlaying === request.playing) return { playing: hostPlaying, pending: false };
  if (!resetting && now - request.at >= REQUEST_GRACE_MS) {
    return { playing: hostPlaying, pending: false };
  }
  return { playing: request.playing, pending: true };
}

//: The toolbar transport controls, by name. `playpause` is the one
//: toggle submitting `play` or `pause`; the others submit their own name as the verb.
const TRANSPORT_BUTTONS: Readonly<Record<ButtonName, { title: string; icon?: string }>> = Object.freeze({
  playpause: Object.freeze({ title: 'Play (Space)' }),
  step: Object.freeze({ title: 'Step (S)', icon: 'step' }),
  stop: Object.freeze({ title: 'Stop (Ctrl+.)', icon: 'stop' }),
});

/** Mount the toolbar as an ordinary panel and return its cleanup. */
export function mount(element: HTMLElement) {
  element.classList.add('application-toolbar');
  const disposeTransforms = mountTransformTools(element);
  const strip = document.createElement('div');
  strip.className = 'transport';
  element.append(strip);
  const buttons = Object.fromEntries(
    (Object.keys(TRANSPORT_BUTTONS) as ButtonName[]).map((name) => [name, document.createElement('button')]),
  ) as Record<ButtonName, HTMLButtonElement>;
  for (const name of Object.keys(TRANSPORT_BUTTONS) as ButtonName[]) {
    const spec = TRANSPORT_BUTTONS[name];
    const button = buttons[name];
    button.id = name;
    button.title = spec.title;
    if (spec.icon) {
      button.prepend(icon(spec.icon));
      button.addEventListener('click', () => run(name));
    }
    strip.append(button);
    buttons[name] = button;
  }
  const playpause = buttons.playpause;

  // One toggle: shows Play while stopped or paused, Pause while playing, and submits
  // whichever verb is the opposite of the current run state. The host's /state is the
  // authority -- the button never tracks its own play flag, so it cannot disagree with
  // the world (the same reason the readouts come from /state).
  let ppIcon = icon('play');
  playpause.prepend(ppIcon);
  let playing = false;
  let hostPlaying = false;
  //: Whether a reset makes the polled playback state temporarily unsettled.
  let resetting = false;
  //: The click the host has not confirmed yet. See transportView.
  let request: PlayRequest | null = null;

  playpause.addEventListener('click', () => {
    // The opposite of what the BUTTON SHOWS, not of what /state last said -- those differ
    // for up to half a second, and acting on the stale one is how Play became Pause.
    const next = !playing;
    const pending = { playing: next, at: performance.now() };
    request = pending;
    apply();
    void run(next ? 'play' : 'pause').then((accepted) => {
      if (!accepted && request === pending) {
        request = null;
        apply();
      }
    });
  });

  function apply() {
    const view = transportView(hostPlaying, request, performance.now(), resetting);
    if (!view.pending) request = null;
    setPlaying(view.playing);
    playpause.classList.toggle('is-pending', view.pending);
  }

  function setPlaying(next: boolean) {
    playing = next;
    const fresh = icon(playing ? 'pause' : 'play');
    ppIcon.replaceWith(fresh);
    ppIcon = fresh;
    playpause.title = playing ? 'Pause (Space)' : 'Play (Space)';
    playpause.classList.toggle('is-playing', playing);
  }
  setPlaying(false);

  // Disabled until the host is actually up: a command submitted at "starting" would fail
  // with a connection error rather than telling the user anything useful.
  function updateEnabled() {
    const live = state.get('host').status === 'ready';
    const verbs = state.get('capabilities')?.verbs ?? [];
    for (const [name, button] of Object.entries(buttons)) {
      button.disabled =
        !live || !(name === 'playpause' ? verbs.includes('play') && verbs.includes('pause') : verbs.includes(name));
    }
  }
  const unsubscribeHost = state.subscribe('host', updateEnabled);
  const unsubscribeCapabilities = state.subscribe('capabilities', updateEnabled);

  const unsubscribeSim = state.subscribe(
    'sim',
    (sim) => {
      if (!sim) {
        hostPlaying = false;
        resetting = false;
        request = null;
        setPlaying(false);
        return;
      }
      resetting = Boolean(sim.resetting);
      hostPlaying = sim.run_state === 'playing';
      apply();
    },
    (sim) =>
      sim && [
        sim.run_state,
        sim.resetting,
        sim.sim_time_ns,
        sim.step_count,
        // Pending commands must expire even when the host state is unchanged.
        request ? performance.now() : null,
      ],
  );
  return () => {
    unsubscribeHost();
    unsubscribeCapabilities();
    unsubscribeSim();
    disposeTransforms();
  };
}
