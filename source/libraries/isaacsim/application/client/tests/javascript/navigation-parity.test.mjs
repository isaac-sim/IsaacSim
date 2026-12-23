// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// Pin Kit-style camera bindings and their separation from viewport selection.

import { test } from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';

import { createCamera, dragOperations, gestureFor, pickAction, FLIGHT_KEYS } from '../../dist/renderer/panes/viewport-camera.js';
import * as state from '../../dist/renderer/state.js';
import { routesToViewport } from '../../dist/renderer/panes/viewports.js';

/** A pointer event with only the fields the binding reads. */
const press = (button, modifiers = {}) => ({
  button,
  altKey: false, ctrlKey: false, metaKey: false, shiftKey: false, ...modifiers,
});

const LMB = 0;
const MMB = 1;
const RMB = 2;

test('RMB looks and Alt+RMB dollies, as in Kit', () => {
  // The right button also opens flight mode, and orbiting while flying is disorienting:
  // changing heading would circle a point ahead and slide the camera sideways through the
  // scene instead of turning it. Look turns in place, which is what RMB+WASD means.
  // Orbit did not go away; it lives on Alt+LMB.
  assert.equal(gestureFor(press(RMB)), 'look');
  assert.equal(gestureFor(press(RMB, { altKey: true })), 'dolly');
});

test('dragging right turns the view right', () => {
  // Reported from the app. The first version reasoned from orbit's comment -- "dragging
  // right swings the camera left" -- and mirrored the sign, which turned the view the
  // wrong way. Both gestures make the scene sweep the same direction under the pointer;
  // they differ in what MOVES, the eye or the target, not in which way the drag reads.
  const look = dragOperations('look', 10, 0, 800, 600).look;
  const orbit = dragOperations('orbit', 10, 0, 800, 600).orbit;
  assert.ok(look[0] < 0, 'drag right => view turns right');
  assert.ok(orbit[0] < 0, 'and orbit reads the same way round');
});

test('look and orbit read identically on BOTH axes', () => {
  // One modifier apart, so a user switches between them constantly. Matching the
  // horizontal and mirroring the vertical -- which is what this was after the first fix --
  // inverts the pitch the moment they do, which reads as the camera being broken rather
  // than as two gestures disagreeing.
  for (const [dx, dy] of [[10, 0], [0, 10], [-7, 4], [3, -9]]) {
    const look = dragOperations('look', dx, dy, 800, 600).look;
    const orbit = dragOperations('orbit', dx, dy, 800, 600).orbit;
    assert.deepEqual(look, orbit,
      `the same drag must mean the same rotation: (${dx}, ${dy})`);
  }
});

test('Alt+LMB is where orbit lives now', () => {
  assert.equal(gestureFor(press(LMB, { altKey: true })), 'orbit');
});

test('MMB pans', () => {
  assert.equal(gestureFor(press(MMB)), 'pan');
});

test('an unmodified LMB is not navigation at all -- it belongs to the pick', () => {
  // The slot has to stay free. A viewport where clicking a prim might instead swing the
  // camera is not one you can select in, and omniui reserves LMB the same way.
  assert.equal(gestureFor(press(LMB)), null);
});

test('and that click still picks, because tracking is separate from navigating', () => {
  // The regression this guards: `pointerdown` returned early on a null gesture, so no
  // travel was recorded, so `endDrag` never ran the pick. Plain LMB stopped selecting
  // anything -- while every existing test still passed.
  assert.equal(pickAction({ gesture: null, movedPx: 0, button: LMB }), 'pick');
  assert.equal(pickAction({ gesture: null, movedPx: 40, button: LMB }), 'navigate');
});

test('Shift/Ctrl/Cmd left gestures belong to selection, even without picking support', () => {
  for (const modifiers of [{ shiftKey: true }, { ctrlKey: true }, { metaKey: true }, { ctrlKey: true, shiftKey: true }]) {
    assert.equal(gestureFor(press(LMB, modifiers)), null);
    assert.equal(gestureFor(press(LMB, { ...modifiers, altKey: true })), 'orbit');
    assert.equal(gestureFor(press(MMB, modifiers)), 'pan');
  }
});

test('camera gestures never pick on release, even without movement', () => {
  for (const gesture of ['orbit', 'pan', 'dolly', 'look']) {
    assert.equal(pickAction({ gesture, movedPx: 0, button: LMB }), 'navigate');
  }
});

test('middle and right never pick, whatever they did', () => {
  for (const button of [MMB, RMB]) {
    assert.equal(pickAction({ gesture: 'orbit', movedPx: 0, button }), 'navigate');
  }
});

test('a drag with no gesture moves nothing at all', () => {
  // Reported from the app: "left mouse now does dolly zoom?". The pointer handler ended
  // in a bare `else` that meant dolly, which was correct only while every tracked button
  // had a gesture. Making the unmodified left button the pick left it tracked but with a
  // null gesture, so every click-drag fell into that default and zoomed the viewport.
  assert.equal(dragOperations(null, 10, 10, 800, 600), null);
});

test('each gesture maps to its own operation and no other', () => {
  assert.ok(dragOperations('orbit', 5, 0, 800, 600).orbit);
  assert.ok(dragOperations('pan', 5, 0, 800, 600).pan);
  assert.ok(dragOperations('dolly', 0, 5, 800, 600).dolly);
  // Nothing bleeds across: an orbit is not also a zoom.
  assert.equal(dragOperations('orbit', 5, 5, 800, 600).dolly, undefined);
  assert.equal(dragOperations('pan', 5, 5, 800, 600).orbit, undefined);
});

test('pan is a fraction of the surface, so it tracks the pointer at any size', () => {
  assert.deepEqual(dragOperations('pan', 80, 60, 800, 600).pan, [0.1, 0.1]);
});

test('every key the viewport acts on is routed to it', () => {
  // The gate runs BEFORE the handler, so a key missing from it is silently dead however
  // correct its binding is. C, Space and F were bound and unreachable: vertical flight did
  // nothing and F never framed, while the tables that define them looked right.
  const press = (key) => ({ key, ctrlKey: false, metaKey: false, altKey: false, target: null });
  for (const key of Object.keys(FLIGHT_KEYS)) {
    assert.equal(routesToViewport(press(key)), true, `flight key ${JSON.stringify(key)}`);
  }
  assert.equal(routesToViewport(press('f')), true, 'F frames the selection');
});

test('but typing in a field never steers the camera', () => {
  const typing = { key: 'w', ctrlKey: false, metaKey: false, altKey: false,
                   target: { tagName: 'INPUT' } };
  assert.equal(routesToViewport(typing), false);
});

test('a pane claims its own focus identity in the capture phase', () => {
  const listeners = [];
  const surface = () => ({
    addEventListener(name, callback, capture) { listeners.push({ target: this, name, callback, capture }); },
    classList: { toggle() {} },
  });
  const element = surface();
  const camera = createCamera({ index: 1, focusIndex: 42, element, imageCanvas: surface(), lockButton: surface() });
  const focus = listeners.find(item => item.target === element && item.name === 'pointerdown');
  assert.equal(focus.capture, true);
  focus.callback({ target: element });
  assert.equal(state.get('focusedView'), 42, 'shared outputs retain separate pane focus');
  camera.dispose();
});

test('a viewport claims a key release only if it was holding that key', () => {
  // keyUp used to report every flight key as handled, held or not, and the caller turns
  // that into preventDefault. Type "was" into the stage filter and three key-ups for keys
  // the camera never took were claimed on the text field's behalf. Nothing broke -- text
  // lands on keydown -- but claiming an event you did not act on is how a viewport starts
  // quietly eating input meant for somewhere else.
  //
  // Asserted on the source: keyUp is a closure over live DOM state inside createCamera,
  // and this suite has no DOM. What must hold is that the membership test gates the
  // return, not that it merely appears.
  const source = readFileSync(
    new URL('../../dist/renderer/panes/viewport-camera.js', import.meta.url), 'utf8');
  const opened = source.indexOf('function keyUp(');
  assert.ok(opened >= 0, 'keyUp must still exist');
  const body = source.slice(opened, source.indexOf('\n  }', opened));
  assert.match(body, /if\s*\(!held\.delete\(key\)\)\s*return false;/,
    'a release for a key this viewport was not holding is not ours to claim');
});
