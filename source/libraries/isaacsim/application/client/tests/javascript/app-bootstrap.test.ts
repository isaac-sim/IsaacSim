// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// The renderer manifest startApp() accepts. startApp itself needs a DOM; what it accepts
// does not, and a typo in a pane or button name must fail at startup, not as a blank page.

import { test } from 'node:test';
import assert from 'node:assert/strict';

import { BUILTIN_COMMANDS, PANES, normalizeAppManifest } from '../../dist/renderer/app.js';

test('defaults are filled in', () => {
  assert.deepEqual(normalizeAppManifest({}), {
    id: 'app',
    title: '',
    builtinPanels: [],
    initialSources: [],
    menus: [],
    commands: {},
    routes: {},
    panels: [],
    workspace: 'default',
    workspaces: Object.assign(Object.create(null), { default: null }),
    workspaceTitles: Object.assign(Object.create(null), { default: 'Default' }),
    layoutEditing: true,
  });
});

test('layout editing must be a boolean', () => {
  assert.equal(normalizeAppManifest({ layoutEditing: false }).layoutEditing, false);
  assert.throws(() => normalizeAppManifest({ layoutEditing: 'false' as unknown as boolean }), /layoutEditing/);
});

test('every built-in pane and button is accepted', () => {
  const manifest = normalizeAppManifest({
    panels: Object.keys(PANES) as (keyof typeof PANES)[],
  });
  assert.deepEqual(manifest.builtinPanels, Object.keys(PANES));
});

test('unknown panes and buttons are refused', () => {
  // @ts-expect-error Exercise malformed input at the runtime boundary.
  assert.throws(() => normalizeAppManifest(null), /object/);
  // @ts-expect-error Exercise malformed input at the runtime boundary.
  assert.throws(() => normalizeAppManifest({ panels: ['stage', 'nope'] }), /unknown pane 'nope'/);
  // @ts-expect-error Exercise malformed input at the runtime boundary.
  assert.throws(() => normalizeAppManifest({ transport: ['rewind'] }), /manifest.transport is not supported/);
});

test('built-in commands are app-level or depend on a pane that exists', () => {
  for (const [verb, pane] of Object.entries(BUILTIN_COMMANDS)) {
    assert.ok(pane === null || pane in PANES, `${verb} needs unknown pane ${pane}`);
  }
});

test('inherited object keys are not pane or button names', () => {
  // @ts-expect-error Exercise malformed input at the runtime boundary.
  assert.throws(() => normalizeAppManifest({ panels: ['constructor'] }), /unknown pane/);
  // @ts-expect-error Exercise malformed input at the runtime boundary.
  assert.throws(() => normalizeAppManifest({ transport: ['toString'] }), /manifest.transport is not supported/);
});

test('lists must be arrays, not strings iterated by character', () => {
  // @ts-expect-error Exercise malformed input at the runtime boundary.
  assert.throws(() => normalizeAppManifest({ panels: 'stage' }), /panels must be an array/);
  // @ts-expect-error Exercise malformed input at the runtime boundary.
  assert.throws(() => normalizeAppManifest({ transport: 'stop' }), /manifest.transport is not supported/);
  // @ts-expect-error Exercise malformed input at the runtime boundary.
  assert.throws(() => normalizeAppManifest({ menus: {} }), /menus must be an array/);
});

test('a built-in menu verb needs its pane enabled', () => {
  const menus = [{ label: 'File', items: [{ label: 'Open', verb: 'browse' }] }];
  assert.throws(() => normalizeAppManifest({ panels: ['stage'], menus }), /'content' pane/);
  assert.equal(normalizeAppManifest({ panels: ['content'], menus }).menus, menus);
  const own = [{ label: 'Sim', items: [{ label: 'Go', verb: 'play' }] }];
  assert.equal(normalizeAppManifest({ menus: own }).menus, own, 'other verbs go to the host');
});

test('removed panes input is rejected instead of silently ignoring panels', () => {
  // @ts-expect-error Exercise malformed input at the runtime boundary.
  assert.throws(() => normalizeAppManifest({ panes: ['stage'] }), /manifest.panes is not supported/);
});

test('toolbar is selected as a panel and cannot be placed in a dock layout', () => {
  // @ts-expect-error Exercise malformed input at the runtime boundary.
  assert.throws(() => normalizeAppManifest({ toolbar: true }), /manifest.toolbar is not supported/);
  assert.throws(() => normalizeAppManifest({ panels: ['toolbar'], layout: { panel: 'toolbar' } }));
  assert.throws(
    () =>
      normalizeAppManifest({
        panels: [
          {
            id: 'tools',
            title: 'Tools',
            // @ts-expect-error Exercise malformed input at the runtime boundary.
            placement: 'unknown',
            mount() {},
          },
        ],
      }),
    /placement/,
  );
});
