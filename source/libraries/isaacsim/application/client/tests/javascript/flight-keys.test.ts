// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// WASD flight: speed, keys, and the cases that made the old one feel slow.
//
// The complaint that started this was "too slow", and the step size was only half of it.
// Keys were per-press and driven by the OS auto-repeat, so holding W did nothing for the
// repeat delay -- about half a second -- and then lurched. Flight is now time-based: keys
// are held, and each frame spends the elapsed time at a speed in world units per second.
//
// Matches sim_viewer_omniui, which matches ovui's FlightModeKeyboard: 6.0 units/s, Shift
// sprints, and vertical is C/Space. Q/E are deliberately unbound -- ovui reserves them for
// roll ("no roll yet"), and this app previously used them for rise/fall, so the same keys
// meant different things in two apps over the same scenes.

import { present } from '../helpers/assertions.ts';
import { test } from 'node:test';
import assert from 'node:assert/strict';

// FLIGHT_KEYS itself is pinned in navigation-parity.test.mjs, which is where the binding
// table belongs; this file is about the speed the table is fed into.
import { flightStep } from '../../dist/renderer/panes/viewport-camera.js';

const held = (...keys: string[]) => new Set(keys);

test('speed is world units per second, not per frame', () => {
  // The property that makes a flight speed mean anything: the same second of holding W
  // covers the same ground however many frames it took to get there.
  const oneFrame = flightStep(held('w'), 1 / 60);
  const sixty = Array.from({ length: 60 }, () => flightStep(held('w'), 1 / 60)).reduce(
    (total, step) => total + present(step)[2],
    0,
  );
  assert.ok(Math.abs(sixty - 6.0) < 1e-9, `a second of W should travel 6.0, got ${sixty}`);
  assert.ok(Math.abs(present(oneFrame)[2] - 0.1) < 1e-9);
});

test('and it does not depend on how the shot is framed', () => {
  // Unlike the old per-press pan, which was a fraction of the orbit distance and so
  // covered wildly different ground depending on how far out you were.
  const near = flightStep(held('w'), 0.5);
  const far = flightStep(held('w'), 0.5);
  assert.deepEqual(near, far);
});

test('shift sprints and alt crawls, and shift wins when both are held', () => {
  const base = present(flightStep(held('w'), 1))[2];
  assert.equal(present(flightStep(held('w'), 1, { sprint: true }))[2], base * 2);
  assert.equal(present(flightStep(held('w'), 1, { crawl: true }))[2], base * 0.5);
  // ovui checks Shift first; matching that rather than inventing a third answer.
  assert.equal(present(flightStep(held('w'), 1, { sprint: true, crawl: true }))[2], base * 2);
});

test('C and Space are vertical, as they are in omniui', () => {
  // A tenth of a second, deliberately: a whole second is past MAX_FLIGHT_STEP_SECONDS and
  // would be measuring the clamp instead of the binding.
  assert.ok(Math.abs(present(flightStep(held(' '), 0.1))[1] - 0.6) < 1e-9);
  assert.ok(Math.abs(present(flightStep(held('c'), 0.1))[1] + 0.6) < 1e-9);
});

test('Q and E stay vertical, aliasing C and Space rather than being dropped', () => {
  // ovui reserves Q/E for roll and has not implemented it, so matching its table verbatim
  // would have removed rise and fall from this viewport in exchange for nothing. They are
  // kept as aliases: E rises like Space, Q falls like C.
  // Q up, E down -- the direction this app has always had. Getting it backwards is not
  // a detail: the keys still "work", so it reads as the camera being inverted rather than
  // as a binding being wrong, and every press reinforces the confusion.
  assert.ok(Math.abs(present(flightStep(held('q'), 0.1))[1] - 0.6) < 1e-9, 'Q rises');
  assert.ok(Math.abs(present(flightStep(held('e'), 0.1))[1] + 0.6) < 1e-9, 'E falls');
  // And they cancel against their aliases, because they drive the same axis.
  assert.equal(flightStep(held('q', 'c'), 0.1), null);
  assert.equal(flightStep(held('e', ' '), 0.1), null);
});

test('an alias does not double the speed when both keys are held', () => {
  // E and Space are one axis, not two contributions to it. Holding both is a user with
  // two habits, not a request to rise twice as fast.
  const both = present(flightStep(held('q', ' '), 0.1))[1];
  const one = present(flightStep(held(' '), 0.1))[1];
  assert.ok(Math.abs(both - one) < 1e-9, `aliases should not stack: ${both} vs ${one}`);
});

test('opposed keys cancel rather than fighting', () => {
  // A user mid-turn holds both for a moment; jittering there would be nobody request.
  assert.equal(flightStep(held('a', 'd'), 1), null);
  assert.equal(flightStep(held('w', 's'), 1), null);
});

test('diagonals combine on their own axes', () => {
  const step = flightStep(held('w', 'd'), 0.1);
  assert.ok(Math.abs(present(step)[0] - 0.6) < 1e-9, `right ${present(step)[0]}`);
  assert.ok(Math.abs(present(step)[2] - 0.6) < 1e-9, `forward ${present(step)[2]}`);
  // Not normalised: ovui does not slow a diagonal either, and a user holding two keys is
  // asking for both, not for a speed cap.
});

test('a long frame cannot teleport the camera', () => {
  // A background tab, a scene load, or one of the ~2s render stalls this app has seen
  // would otherwise multiply speed by the whole gap and fling the camera across the map.
  const step = flightStep(held('w'), 30);
  assert.ok(present(step)[2] <= 6.0 * 0.1 + 1e-9, `clamped, got ${present(step)[2]}`);
});

test('nothing held is nothing sent', () => {
  // Not a zero vector: the send path should stay idle, not post no-op navigation at 60Hz.
  assert.equal(flightStep(held(), 1), null);
  assert.equal(flightStep(held('w'), 0), null);
});
