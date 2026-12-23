// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// Whether the poll loop re-attempts a session it does not have, and how hard.
//
// This exists because the retry it governs shipped once with a race and nothing to catch
// it: the logic lived inside app.js, which runs the whole client at import and so cannot
// be loaded by a test at all.
//
// Two failures are being kept apart, and they pull in opposite directions:
//
//   NOT retrying   a browser hears about supervision exactly once, so one failed
//                  openSession() leaves every button a silent no-op until a reload
//   retrying HARD  a host that is reachable but refusing gets asked twice every 200 ms
//                  forever, and the error chip repaints five times a second

import { test } from 'node:test';
import assert from 'node:assert/strict';

import { ApiError } from '../../dist/renderer/errors.js';
import {
  CONNECT_RETRY_MS,
  connectRefusal,
  nextAttemptAfter,
  shouldOpenSession,
} from '../../dist/renderer/session-retry.js';

test('a session already held is not reopened', () => {
  // The common case, every 200 ms. It must cost nothing.
  assert.equal(shouldOpenSession({ hasSession: true, now: 10_000, nextAttemptAt: 0 }), false);
});

test('a missing session is opened immediately the first time', () => {
  // No backoff has been earned yet, so the first attempt must not wait for one.
  assert.equal(shouldOpenSession({ hasSession: false, now: 0, nextAttemptAt: 0 }), true);
});

test('a missing session is not retried until the backoff expires', () => {
  const at = 5_000;
  assert.equal(shouldOpenSession({ hasSession: false, now: 4_999, nextAttemptAt: at }), false);
  assert.equal(shouldOpenSession({ hasSession: false, now: 5_000, nextAttemptAt: at }), true);
  assert.equal(shouldOpenSession({ hasSession: false, now: 5_001, nextAttemptAt: at }), true);
});

test('a held session outranks an expired backoff', () => {
  // Ordering, not just outcome: once connected there is nothing to retry, whatever the
  // clock says.
  assert.equal(shouldOpenSession({ hasSession: true, now: 999_999, nextAttemptAt: 0 }), false);
});

test('a failure earns a backoff', () => {
  assert.equal(nextAttemptAfter(false, 1_000), 1_000 + CONNECT_RETRY_MS);
});

test('a success clears the backoff rather than extending it', () => {
  // The next failure is a new problem and deserves its own immediate first try, not the
  // tail of an old one.
  assert.equal(nextAttemptAfter(true, 1_000), 0);
});

test('the backoff is long enough to matter against a 200 ms poll', () => {
  // The number is the whole point: at one poll interval this would be a hot loop, which
  // is the failure the backoff exists to prevent.
  assert.ok(CONNECT_RETRY_MS >= 1000, `${CONNECT_RETRY_MS}ms is not a backoff`);
});

test('a refusing host is asked a handful of times a minute, not hundreds', () => {
  // The property, stated as a rate. Walk a minute of 200 ms polls against a host that
  // never accepts, and count the attempts.
  let nextAttemptAt = 0;
  let attempts = 0;
  for (let now = 0; now < 60_000; now += 200) {
    if (shouldOpenSession({ hasSession: false, now, nextAttemptAt })) {
      attempts += 1;
      nextAttemptAt = nextAttemptAfter(false, now);
    }
  }
  assert.ok(attempts <= 31, `${attempts} attempts in a minute is a hot loop`);
  assert.ok(attempts >= 2, 'a refusing host must still be retried');
});

test('a host that comes up is picked up promptly', () => {
  // The other direction: the backoff must not make recovery slow. Refuse once, then
  // accept, and check how long the client waits.
  let nextAttemptAt = nextAttemptAfter(false, 0);
  let openedAt = null;
  for (let now = 0; now < 60_000 && openedAt === null; now += 200) {
    if (shouldOpenSession({ hasSession: false, now, nextAttemptAt })) openedAt = now;
  }
  assert.ok(openedAt !== null && openedAt <= CONNECT_RETRY_MS + 200, `waited ${openedAt}ms to retry`);
});

test('a refusal about the page itself ends the retries and says what to open', () => {
  // The token, origin and host name come from the page URL, so a retry is refused the same way forever.
  const refusal = connectRefusal(new ApiError("the constructor role needs the host's launch token", 'token_required'));
  assert.match(refusal ?? '', /Open the client URL the host printed, including its token/);
  assert.match(connectRefusal(new ApiError('origin may not call this host', 'forbidden_origin')) ?? '', /reload/);
  assert.match(connectRefusal(new ApiError('loopback names only', 'forbidden_host')) ?? '', /loopback/);
  assert.equal(nextAttemptAfter(false, 1_000, true), Infinity);
  assert.equal(shouldOpenSession({ hasSession: false, now: 1e12, nextAttemptAt: Infinity }), false);
});

test('errors a retry can cure are not refusals', () => {
  assert.equal(connectRefusal(new TypeError('Failed to fetch')), null);
  assert.equal(connectRefusal(new ApiError('too many sessions', 'session_limit')), null);
  assert.equal(nextAttemptAfter(false, 1_000, false), 1_000 + CONNECT_RETRY_MS);
});
