// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// What the poll loop DECIDES, separated from the awaiting that carries it out.
//
// Its own module because `app.ts` reaches for `document` when it starts, so importing it
// from a test needs a DOM, and these rules need none.

/**
 * Whether a scene switch has just finished, and the viewports need rebinding.
 *
 * A switch replaces the world and its streams. Republish capabilities once when loading
 * finishes so managed panes can bind to the new outputs.
 *
 * @param loading Whether /state reports a switch in progress.
 * @param seen The previous poll's value; null before any.
 */
export function sceneSwitchFinished(loading: boolean | null, seen: boolean | null) {
  return seen === true && loading === false;
}

/**
 * Whether a scene switch has just STARTED, and the viewports have to stop showing pixels.
 *
 * Fires when `loading` is first seen true, including on the very first poll: a client that
 * connects during a switch is in the same position as one that watched it begin, and null
 * means "no previous value", not "was not loading".
 *
 * @param loading Whether /state reports a switch in progress.
 * @param seen The previous poll's value; null before any.
 */
export function sceneSwitchStarted(loading: boolean | null, seen: boolean | null) {
  return loading === true && seen !== true;
}

/**
 * What one /state payload asks the client to do.
 *
 * @param poll
 * @param poll.loading Whether /state reports a scene switch in progress.
 * @param poll.seenLoading The previous poll's value; null before any.
 * @param poll.generation Current world generation.
 * @param poll.seenGeneration Previous world generation.
 */
export function pollDecision({
  loading,
  seenLoading,
  generation,
  seenGeneration,
}: {
  loading: boolean;
  seenLoading: boolean | null;
  generation?: number | null;
  seenGeneration?: number | null;
}) {
  const replaced = generation != null && seenGeneration != null && generation !== seenGeneration;
  const rebind = !loading && (replaced || sceneSwitchFinished(loading, seenLoading));
  return {
    // Both edges: the start takes every pane off a dead stream, the end rebinds them.
    announceScene: rebind || sceneSwitchStarted(loading, seenLoading),
    republish: rebind,
    missedSwitch: rebind && replaced && seenLoading !== true,
  };
}

/**
 * What a supervision status change means for the session.
 *
 * `ready` is the only live status, and every other one -- including a late startup phase
 * arriving after the host is up -- means the host has gone away. That asymmetry is why
 * `startupLabel` refuses to reopen the door once startup has settled: applied blindly, a
 * late `first_frame` marker walked the status backwards and the client closed a session
 * on a working host, leaving the stage tree, content browser and play button dead.
 *
 * @param status The supervision status.
 * @param client Current client state.
 */
export function supervisionAction(status: string, { configured, polling }: { configured: boolean; polling: boolean }) {
  // The main process can report ready before it has told us the URL, and connecting
  // against a null base fails for a reason that has nothing to do with the host.
  if (!configured) return 'ignore';
  const live = status === 'ready';
  if (live && !polling) return 'open';
  if (!live && polling) return 'close';
  return 'ignore';
}
