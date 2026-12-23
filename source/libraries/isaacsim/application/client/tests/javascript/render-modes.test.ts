// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// Renderer labels and state, read from the block the host publishes with each viewport.

import { renderer } from '../helpers/host-fixtures.ts';
import { test } from 'node:test';
import assert from 'node:assert/strict';

import { rendererLabel, rendererModeKey, rendererViewState } from '../../dist/renderer/render-modes.js';

test('labels come from the renderer block the host published', () => {
  const block = renderer({ modes: [{ mode: 'A', label: 'Mode A' }] });
  assert.equal(rendererLabel('A', block), 'Mode A');
  // A token the block does not label, or no block, is shown as is.
  assert.equal(rendererLabel('B', block), 'B');
  assert.equal(rendererLabel('Whatever'), 'Whatever');
  assert.equal(rendererLabel(null), 'renderer');
});

test('a renderer name picks the label when two renderers offer a mode of the same name', () => {
  const block = renderer({
    modes: [
      { mode: 'Lit', renderer: 'lite.gl', label: 'Lit (lite.gl)' },
      { mode: 'Lit', renderer: 'full.rtx', label: 'Lit (full.rtx)' },
    ],
  });
  assert.equal(rendererLabel('Lit', block, 'full.rtx'), 'Lit (full.rtx)');
  assert.equal(rendererLabel('Lit', block, 'lite.gl'), 'Lit (lite.gl)');
  assert.equal(rendererLabel('Lit', block), 'Lit (lite.gl)');
  assert.equal(rendererLabel('Lit', block, 'metal'), 'Lit');
  // A block from a host that names no renderers still labels by mode.
  assert.equal(rendererLabel('A', renderer({ modes: [{ mode: 'A', label: 'Mode A' }] }), 'lite.gl'), 'Mode A');
});

test('mode keys keep modes of the same name from different renderers apart', () => {
  assert.notEqual(rendererModeKey('lite.gl', 'Lit'), rendererModeKey('full.rtx', 'Lit'));
  assert.equal(rendererModeKey('lite.gl', 'Lit'), rendererModeKey('lite.gl', 'Lit'));
  assert.notEqual(rendererModeKey('a:b', 'c'), rendererModeKey('a', 'b:c'));
  assert.equal(rendererModeKey(undefined, 'A'), rendererModeKey(null, 'A'));
});

test('the view state keeps the host tokens and fills an absent renderer', () => {
  assert.deepEqual(
    rendererViewState({ renderer: renderer({ current: 'A', pending: true, phase: 'idle', error: null }) }),
    {
      current: 'A',
      renderer: null,
      requested: null,
      requested_renderer: null,
      pending: true,
      phase: 'idle',
      error: null,
    },
  );
  assert.deepEqual(
    rendererViewState({
      renderer: renderer({
        current: 'A',
        renderer: 'lite.gl',
        requested: 'B',
        requested_renderer: 'full.rtx',
        pending: true,
        phase: 'preparing',
      }),
    }),
    {
      current: 'A',
      renderer: 'lite.gl',
      requested: 'B',
      requested_renderer: 'full.rtx',
      pending: true,
      phase: 'preparing',
      error: null,
    },
  );
  assert.deepEqual(rendererViewState(null), {
    current: null,
    renderer: null,
    requested: null,
    requested_renderer: null,
    pending: false,
    phase: 'idle',
    error: null,
  });
});
