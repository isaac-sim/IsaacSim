// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// When the poll loop should try to open a session it does not have.
//
// Under Electron this barely matters: the supervisor re-fires `ready` and the loop is
// restarted with it. A browser hears about supervision exactly ONCE -- host-bridge.ts
// publishes an `onStatus` that never fires -- so a single failed `openSession()` would
// otherwise leave `sessionId` null for the life of the page while /state polling kept
// succeeding. Every pane looks live; `commands.ts` returns early on a null session, so
// every toolbar button and menu item is a silent no-op until someone reloads.
//
// The backoff is the other half. A host that is reachable but REFUSING -- a session cap,
// a malformed body -- is not fixed by asking again in 200 ms, and asking anyway
// triples its request volume (each attempt is `/capabilities` then `/connect`) while
// republishing an error five times a second. A retry that exists to cure a silent failure
// should not introduce a loud one. A refusal of this page's own URL (`connectRefusal`) is
// not retried at all.
//
// Its own file so the rule can be tested: app.ts runs the whole client at import, so
// anything decided inside it is untestable by construction -- which is exactly how the
// retry shipped once with a race in it and nothing to catch it.
//
// Pure: takes the loop's own facts, returns a decision.

import { errorCode } from './errors.js';

//: How long to wait before another attempt after one fails. Long next to the 200 ms poll
//: for the reason above; short enough that a host which comes up is picked up promptly.
export const CONNECT_RETRY_MS = 2000;

/**
 * Should the loop attempt `openSession()` on this iteration?
 *
 * @param loop
 * @param loop.hasSession Whether a session id is currently held.
 * @param loop.now Current wall-clock time, in ms.
 * @param loop.nextAttemptAt Earliest time another attempt may be made.
 */
export function shouldOpenSession({
  hasSession,
  now = 0,
  nextAttemptAt = 0,
}: { hasSession?: boolean; now?: number; nextAttemptAt?: number } = {}) {
  if (hasSession) return false;
  return now >= nextAttemptAt;
}

/**
 * When the next attempt may be made, given how this one went.
 *
 * A success clears the backoff rather than merely not extending it: the next failure is
 * a new problem and deserves its own first-try-immediately, not the tail of an old one.
 * A refusal ends the retries: the token, origin and host name come from this page's URL, so
 * every later attempt from it is refused the same way.
 *
 * @param opened Whether the attempt produced a session.
 * @param now Current wall-clock time, in ms.
 * @param refused Whether the host refused this page rather than failing to answer.
 * @returns The earliest time to try again.
 */
export function nextAttemptAfter(opened: boolean, now = 0, refused = false) {
  if (opened) return 0;
  return refused ? Infinity : now + CONNECT_RETRY_MS;
}

//: What to do about each refusal the host makes because of this page's URL. The host only
//: prints its 127.0.0.1 URL with the token, so a retyped or reused address is the usual cause.
//: A cross-origin page never sees `forbidden_origin`: the host refuses its CORS preflight without
//: the headers a browser needs to read the code, so it keeps the ordinary retry. A same-origin
//: page, such as one reached through a proxy or an allowed host name, does see it.
const REFUSALS: Readonly<Record<string, string>> = {
  token_required:
    "The host refused this page's launch token. Open the client URL the host printed, including its token.",
  forbidden_origin:
    "The host refuses requests from this page's origin. Open the client URL the host printed, or add this " +
    'origin to ISAACSIM_APP_ALLOWED_ORIGINS, restart the host and reload this page.',
  forbidden_host: 'The host answers loopback addresses only. Open the client URL the host printed.',
};

/**
 * What the user can do about a connect error that retrying cannot fix, or null for any other error.
 *
 * @param error The error `/connect` failed with.
 * @returns The explanation to show.
 */
export function connectRefusal(error: unknown) {
  const code = errorCode(error);
  return (code && REFUSALS[code]) || null;
}
