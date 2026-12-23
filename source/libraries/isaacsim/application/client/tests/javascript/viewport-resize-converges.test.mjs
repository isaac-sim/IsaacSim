// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

import { test } from 'node:test';
import assert from 'node:assert/strict';
import { createResize } from '../../dist/renderer/panes/viewport-resize.js';

const settle = () => new Promise(resolve => setImmediate(resolve));
function setup(t, submit) {
  t.mock.timers.enable({ apis: ['setTimeout'] });
  const observer = globalThis.ResizeObserver;
  globalThis.ResizeObserver = class { observe() {} disconnect() {} };
  t.after(() => { globalThis.ResizeObserver = observer; });
  const resize = createResize({ element: {}, submit });
  t.after(() => resize.dispose());
  return resize;
}

test('resize coalesces changes, ignores jitter, and remembers requested sizes after clamping', async t => {
  const calls = [];
  const resize = setup(t, async size => { calls.push(size); return { width: 1280, height: 720 }; });
  resize.request(700, 400);
  resize.request(900, 500);
  t.mock.timers.tick(180); await settle();
  resize.request(902, 501);
  t.mock.timers.tick(1000); await settle();
  assert.deepEqual(calls, [{ width: 900, height: 500 }]);
  resize.request(1600, 900);
  t.mock.timers.tick(180); await settle();
  assert.deepEqual(calls[1], { width: 1600, height: 900 });
});

test('failed demand retries once ready and disposal cancels further work', async t => {
  let calls = 0;
  const resize = setup(t, async () => { if (++calls === 1) throw Error('temporarily unavailable'); });
  resize.request(900, 500);
  t.mock.timers.tick(180); await settle();
  t.mock.timers.tick(999); await settle();
  assert.equal(calls, 1);
  t.mock.timers.tick(1); await settle();
  assert.equal(calls, 2);
  resize.request(1600, 900);
  resize.dispose();
  t.mock.timers.tick(2000); await settle();
  assert.equal(calls, 2);
});
