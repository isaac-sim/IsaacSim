// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// The play/pause toggle must show what was asked for, not what was last polled.
//
// /state is polled every 200 ms and the host takes another 136-344 ms to reconcile a
// transition, so clicking Play had no visible effect for up to half a second. That reads
// as "Play did nothing" and invites a second click -- and the second click is the damage.
// Measured against a live host, clicking Play and clicking again after the poll landed:
// the toggle sent `pause` and the simulation stopped. The user pressed Play twice and
// ended up paused.
//
// The host stays the authority. A request it never confirms is forgotten after a grace
// period and the button snaps back to the world.

import { test } from 'node:test';
import assert from 'node:assert/strict';

import { transportView } from '../../dist/renderer/panes/toolbar.js';

test('with nothing pending the button shows the host', () => {
  assert.deepEqual(transportView(true, null, 0), { playing: true, pending: false });
  assert.deepEqual(transportView(false, null, 0), { playing: false, pending: false });
});

test('a fresh request shows immediately, before the host has caught up', () => {
  // The whole point: no dead half-second where the click looks ignored.
  const view = transportView(false, { playing: true, at: 0 }, 10);
  assert.deepEqual(view, { playing: true, pending: true });
});

test('the request is dropped once the host agrees', () => {
  const view = transportView(true, { playing: true, at: 0 }, 300);
  assert.deepEqual(view, { playing: true, pending: false });
});

test('a request the host never confirms is given up on', () => {
  // Otherwise a command that silently failed would leave the button lying about the world.
  const view = transportView(false, { playing: true, at: 0 }, 2000);
  assert.deepEqual(view, { playing: false, pending: false });
});

test('a second click reverses what is SHOWN, not what was last polled', () => {
  // Reversing the polled value is exactly how Play became Pause: the host is already
  // playing, the button has not heard yet, and the toggle computes `pause`.
  const shown = transportView(false, { playing: true, at: 0 }, 10);
  const next = !shown.playing;
  assert.equal(next, false, 'the next click asks to pause what it is showing as playing');
});

test('the grace period is long enough to cover a slow reconciliation', () => {
  // Measured worst case from submit to /state reporting the change: 344 ms, plus a 200 ms
  // poll. A grace period near that would flap on an ordinary slow transition.
  const view = transportView(false, { playing: true, at: 0 }, 600);
  assert.equal(view.playing, true, 'still showing the request at 600 ms');
});

// A rewind is an exclusive Runtime boundary. Measured at 47-53 s on warehouse_carter, so
// the grace period expires many times over while the host is still working. The host now
// HOLDS a transport command submitted inside that window rather than losing it, so the
// click is still going to land -- expiring it would tell the user their Play was ignored
// when it was only queued.

test('the grace period does not expire while the host is rewinding', () => {
  const view = transportView(false, { playing: true, at: 0 }, 50_000, true);
  assert.deepEqual(view, { playing: true, pending: true });
});

test('the host still wins the moment it confirms, rewinding or not', () => {
  const view = transportView(true, { playing: true, at: 0 }, 50_000, true);
  assert.deepEqual(view, { playing: true, pending: false });
});

test('once the rewind is over the ordinary grace period applies again', () => {
  const view = transportView(false, { playing: true, at: 0 }, 2000, false);
  assert.deepEqual(view, { playing: false, pending: false });
});
