// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// Turning a click in a viewport into a point the host can pick.
//
// Two rules, and both are the kind that fail silently if they are wrong: a click that is
// really a drag would select on every orbit, and a point measured against the pane rather
// than the frame would be several percent off with nothing to show for it.

import type { CameraOperations } from '../../dist/renderer/api-contracts.js';
import { present } from '../helpers/assertions.ts';
import { test } from 'node:test';
import assert from 'node:assert/strict';

import { pickAction, contentPoint, pickFailure, composeOperations } from '../../dist/renderer/panes/viewport-camera.js';

test('a left click that barely moved is a pick', () => {
  assert.equal(pickAction({ gesture: null, movedPx: 0 }), 'pick');
  assert.equal(pickAction({ gesture: null, movedPx: 3 }), 'pick');
});

test('a left drag is navigation, not a selection', () => {
  // Without the slop, every orbit that ended near where it began would also select.
  assert.equal(pickAction({ gesture: 'orbit', movedPx: 40 }), 'navigate');
});

test('the middle and right buttons never pick', () => {
  // Releasing those is not a request to select something.
  assert.equal(pickAction({ gesture: 'pan', movedPx: 0, button: 1 }), 'navigate');
  assert.equal(pickAction({ gesture: 'dolly', movedPx: 0, button: 2 }), 'navigate');
  assert.equal(pickAction({ gesture: null, movedPx: 0, button: 2 }), 'navigate');
});

test('an Alt-left click cannot select, even when it barely moves', () => {
  assert.equal(pickAction({ gesture: 'orbit', movedPx: 0 }), 'navigate');
  assert.equal(pickAction({ gesture: 'orbit', movedPx: 3 }), 'navigate');
});

// object-fit: contain. A 16:9 frame in a square pane is letterboxed top and bottom.
const SQUARE = { left: 0, top: 0, width: 400, height: 400 };
const WIDE = { width: 1280, height: 720 };

test('the centre of the pane is the centre of the frame', () => {
  const point = contentPoint({ x: 200, y: 200 }, SQUARE, WIDE);
  assert.ok(Math.abs(present(point).x - 0.5) < 1e-9);
  assert.ok(Math.abs(present(point).y - 0.5) < 1e-9);
});

test('a point is measured against the drawn frame, not the pane', () => {
  // The frame is drawn 400x225 centred in a 400x400 pane, so it spans y 87.5..312.5.
  // Dividing by the PANE would call y=87.5 the 22% mark; it is the top edge of the image.
  const top = contentPoint({ x: 200, y: 87.5 }, SQUARE, WIDE);
  assert.ok(Math.abs(present(top).y - 0) < 1e-9, `expected the top edge, got ${present(top).y}`);
  const bottom = contentPoint({ x: 200, y: 312.5 }, SQUARE, WIDE);
  assert.ok(Math.abs(present(bottom).y - 1) < 1e-9, `expected the bottom edge, got ${present(bottom).y}`);
});

test('a click in the letterbox bars picks nothing', () => {
  // Those bars are not part of the image. Clamping instead would select whatever is
  // nearest the edge -- an answer the user did not ask for.
  assert.equal(contentPoint({ x: 200, y: 20 }, SQUARE, WIDE), null);
  assert.equal(contentPoint({ x: 200, y: 380 }, SQUARE, WIDE), null);
});

test('the pane offset is accounted for', () => {
  // The pane is not at the window origin: it sits beside a toolbar and under a bar.
  const box = { left: 100, top: 50, width: 400, height: 400 };
  const point = contentPoint({ x: 300, y: 250 }, box, WIDE);
  assert.ok(Math.abs(present(point).x - 0.5) < 1e-9);
  assert.ok(Math.abs(present(point).y - 0.5) < 1e-9);
});

test('a pane matching the frame aspect has no bars', () => {
  const box = { left: 0, top: 0, width: 1280, height: 720 };
  assert.deepEqual(contentPoint({ x: 0, y: 0 }, box, WIDE), { x: 0, y: 0 });
  assert.deepEqual(contentPoint({ x: 1280, y: 720 }, box, WIDE), { x: 1, y: 1 });
});

test('no frame yet means no point, rather than a wrong one', () => {
  // naturalWidth is 0 until the first image decodes, and videoWidth until the first
  // video frame. Dividing by that would be NaN, which the host would reject as
  // "must be a finite number" -- a confusing 400 for an ordinary startup race.
  assert.equal(contentPoint({ x: 200, y: 200 }, SQUARE, { width: 0, height: 0 }), null);
  // @ts-expect-error Exercise malformed input at the runtime boundary.
  assert.equal(contentPoint({ x: 200, y: 200 }, SQUARE, null), null);
});

test('a pane with no size yet means no point', () => {
  const collapsed = { left: 0, top: 0, width: 0, height: 0 };
  assert.equal(contentPoint({ x: 0, y: 0 }, collapsed, WIDE), null);
});

// Which pick failures the user should hear about.
//
// Two of them are ordinary states of a viewport, not faults, and both would otherwise put
// a banner on screen permanently for something the user cannot act on:
//
//   pick_superseded -- the provider refusing a frame it has already moved past, which is
//                      every pick while the simulation is playing.
//   no_frame        -- a viewport that has not presented anything yet, which is every
//                      click during the seconds after launch.

test('a superseded pick is not reported', () => {
  assert.equal(pickFailure({ code: 'pick_superseded', message: 'frame moved on' }), 'ignore');
});

test('a pick before the first frame is not reported', () => {
  // This is the one that put a banner up and left it there: a click during startup.
  assert.equal(pickFailure({ code: 'no_frame', message: 'nothing presented yet' }), 'ignore');
});

test('a real failure is reported', () => {
  assert.equal(pickFailure({ code: 'bad_pick_region', message: 'empty rectangle' }), 'report');
  assert.equal(pickFailure(new Error('NetworkError')), 'report');
});

test('the classification survives an error with no code', () => {
  // api.js rejects with different shapes depending on where the failure came from, so
  // this must not depend on `code` being present.
  assert.equal(pickFailure('ServiceError: pick_superseded'), 'ignore');
  assert.equal(pickFailure(new Error('something else')), 'report');
});

// -- how a gesture's operations compose while they wait for a frame -----------
//
// Navigation is coalesced onto an animation frame, so a fast drag contributes many times
// between flushes. The composition rule differs per operation and the difference is not
// cosmetic: orbit and pan are displacements and add, dolly is a scale factor and
// multiplies. Two 1.1x dollies are 1.21x, not 2.2x, and getting that wrong reads as the
// camera lurching rather than as an arithmetic bug.

test('nothing pending yet takes the gesture as it is', () => {
  assert.deepEqual(composeOperations(null, { orbit: [3, 4] }), { orbit: [3, 4] });
});

test('orbit and pan accumulate', () => {
  let pending = composeOperations(null, { orbit: [3, 4], pan: [1, 1] });
  pending = composeOperations(pending, { orbit: [-1, 2], pan: [2, 0] });
  assert.deepEqual(pending, { orbit: [2, 6], pan: [3, 1] });
});

test('dolly multiplies, it does not add', () => {
  let pending = composeOperations(null, { dolly: 1.1 });
  pending = composeOperations(pending, { dolly: 1.1 });
  assert.ok(Math.abs(present(pending.dolly) - 1.21) < 1e-9, `got ${pending.dolly}`);
});

test('an untouched operation is left alone', () => {
  const pending = composeOperations({ orbit: [5, 5], dolly: 2 }, { pan: [1, 1] });
  assert.deepEqual(pending.orbit, [5, 5]);
  assert.equal(pending.dolly, 2);
});

test('composing does not mutate what it was given', () => {
  // `pending` is read by the flush on the next frame; mutating it in place would let a
  // gesture edit a payload that is already being sent.
  const before: CameraOperations = { orbit: [1, 1] };
  const after = composeOperations(before, { orbit: [1, 1] });
  assert.deepEqual(before.orbit, [1, 1], 'the original was modified');
  assert.deepEqual(after.orbit, [2, 2]);
});
