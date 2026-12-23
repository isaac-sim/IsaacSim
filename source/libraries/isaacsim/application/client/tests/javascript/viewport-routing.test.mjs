// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// Focused input routing: which keystrokes steer a viewport. Pure predicate, so it is
// tested with plain objects rather than a DOM.

import { test } from 'node:test';
import assert from 'node:assert/strict';

import { routesToViewport } from '../../dist/renderer/panes/viewports.js';

const press = (key, extra = {}) => ({ key, target: { tagName: 'DIV' }, ...extra });

test('navigation keys route to the viewport', () => {
  for (const key of ['w', 'a', 's', 'd', 'q', 'e']) {
    assert.equal(routesToViewport(press(key)), true, `${key} should route`);
  }
});

test('navigation keys are case-insensitive', () => {
  // Shift+W is still forward, not a different command.
  assert.equal(routesToViewport(press('W')), true);
});

test('other keys are left alone', () => {
  // Space is NOT in this list any more. It carries vertical flight now, matching
  // sim_viewer_omniui, which is also why Play moved off the bare Space accelerator: a
  // menu accelerator is app-global while the window is focused, so leaving it there would
  // have started the simulation every time the camera rose.
  for (const key of ['z', 'Enter', 'ArrowUp']) {
    assert.equal(routesToViewport(press(key)), false, `${key} should not route`);
  }
});

test('space and C carry vertical flight, and F frames', () => {
  for (const key of [' ', 'c', 'f']) {
    assert.equal(routesToViewport(press(key)), true, `${JSON.stringify(key)} should route`);
  }
});

test('typing in a text field never steers the camera', () => {
  // The rule that matters: "was" typed into the stage filter must filter, not fly.
  assert.equal(routesToViewport(press('w', { target: { tagName: 'INPUT' } })), false);
  assert.equal(routesToViewport(press('a', { target: { tagName: 'TEXTAREA' } })), false);
  assert.equal(
    routesToViewport(press('s', { target: { tagName: 'DIV', isContentEditable: true } })),
    false);
});

test('modified keys belong to menus and the OS', () => {
  assert.equal(routesToViewport(press('w', { ctrlKey: true })), false);
  assert.equal(routesToViewport(press('w', { metaKey: true })), false);
  assert.equal(routesToViewport(press('w', { altKey: true })), false);
});

test('selects and buttons keep their native keyboard interaction', () => {
  for (const tagName of ['SELECT', 'BUTTON']) {
    for (const key of ['f', 's', ' ']) assert.equal(routesToViewport(press(key, { target: { tagName } })), false);
  }
});

test('a malformed or targetless event does not throw', () => {
  assert.equal(routesToViewport(null), false);
  assert.equal(routesToViewport({}), false);
  // No target is still a real keypress -- it should route rather than be dropped.
  assert.equal(routesToViewport({ key: 'w', target: null }), true);
});
