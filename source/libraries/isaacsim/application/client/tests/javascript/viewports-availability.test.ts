// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import { capabilities } from '../helpers/host-fixtures.ts';

import { test } from 'node:test';
import assert from 'node:assert/strict';
import { addViewportHint, viewportCapacity } from '../../dist/renderer/panes/viewports.js';
import { viewportLabel } from '../../dist/renderer/dock.js';

test('on-demand rendering stays available regardless of existing viewport count', () => {
  for (const renderer of ['full.rtx', 'lite.gl']) {
    for (const count of [0, 1, 2, 17]) {
      const streams = Array.from({ length: count }, (_, i) => `/ViewerCameras/Viewport_${i}/Product:LdrColor`);
      assert.equal(viewportCapacity(capabilities({ renderer, view_capacity: null, streams })), Infinity);
    }
  }
  assert.equal(addViewportHint(Infinity, false), 'Open another viewport');
});

test('a host without a renderer has no renderer viewport factory', () => {
  assert.equal(viewportCapacity(capabilities({ renderer: null, view_capacity: 0 })), 0);
  assert.equal(viewportCapacity(capabilities({ renderer: null, view_capacity: null })), 0);
  assert.equal(addViewportHint(0, true), 'No viewport renderer on this host');
  assert.equal(addViewportHint(0, false), 'No viewport renderer on this host');
});

test('renderer panes wait for host capabilities during startup', () => {
  assert.equal(viewportCapacity(null), 0);
  assert.equal(viewportCapacity(capabilities({ renderer: null })), 0);
});

test('renderer panes are named by slot without the renderer', () => {
  assert.equal(viewportLabel(0), 'Viewport 1');
  assert.equal(viewportLabel(2), 'Viewport 3');
});
