// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import { capture as captureFixture } from '../helpers/host-fixtures.ts';
import { test } from 'node:test';
import assert from 'node:assert/strict';
import { createGpuPresentation } from '../../dist/renderer/panes/viewport-gpu.js';

const settle = () => new Promise((resolve) => setImmediate(resolve));

test('unsupported GPU keeps fallback and does not poll native frames', async () => {
  const errors = [];
  const canvas = { hidden: true, dataset: {} };
  const presenter = createGpuPresentation({
    index: 0, canvas, onFrame: () => assert.fail('Unexpected frame'), onFallback: (e) => errors.push(e),
    bridge: { gpuOpen: async () => false, gpuFrame: () => assert.fail('Unexpected poll') },
  });
  await settle();
  assert.equal(errors.length, 1);
  assert.equal(canvas.hidden, true);
  presenter.close();
});

test('close during open releases exactly the lease returned by that request', async () => {
  let finish;
  const closed = [];
  const presenter = createGpuPresentation({
    index: 2, canvas: { hidden: true, dataset: {} }, onFrame: () => assert.fail(), onFallback: () => assert.fail(),
    bridge: {
      gpuOpen: () => new Promise((resolve) => { finish = resolve; }),
      gpuClose: async (...args) => closed.push(args),
      gpuFrame: () => assert.fail('Closed viewport must not poll'),
    },
  });
  presenter.close();
  finish('old-lease');
  await settle();
  assert.deepEqual(closed, [[2, 'old-lease']]);
});

test('an image fallback arriving after close does not notify a replacement presenter', async () => {
  let finish;
  const closed = [];
  const notified = [];
  const canvas = { hidden: false, dataset: {} };
  const presenter = createGpuPresentation({
    // Record rather than assert.fail: next() swallows callback errors once the presenter is closed.
    index: 2, canvas, onFrame: (...args) => notified.push(['frame', ...args]),
    onFallback: (reason) => notified.push(['fallback', reason]),
    bridge: {
      gpuOpen: async () => 'old-lease',
      gpuClose: async (...args) => closed.push(args),
      gpuFrame: () => new Promise((resolve) => { finish = resolve; }),
    },
  });
  await settle();
  presenter.close();
  canvas.hidden = false;
  canvas.dataset.gpuLease = 'new-lease';
  finish({ imageFallback: 'This renderer published pixels without a native texture' });
  await settle();
  assert.equal(canvas.hidden, false);
  assert.equal(canvas.dataset.gpuLease, 'new-lease');
  assert.deepEqual(closed, [[2, 'old-lease']]);
  assert.deepEqual(notified, []);
});

test('runtime import failure falls back once and closes the matching native session', async () => {
  let callback;
  globalThis.requestAnimationFrame = (fn) => { callback = fn; return 1; };
  globalThis.cancelAnimationFrame = () => {};
  const errors = [], frames = [], closed = [];
  let polls = 0;
  try {
    const presenter = createGpuPresentation({
      index: 0, canvas: { hidden: false, dataset: {} }, onFrame: (count) => frames.push(count), onFallback: (e) => errors.push(e),
      bridge: {
        gpuOpen: async () => 'lease',
        gpuFrame: async () => { if (++polls === 1) return { sequence: 40 }; throw new Error('GPU lost'); },
        gpuClose: async (...args) => closed.push(args),
      },
    });
    await settle();
    assert.deepEqual(frames, [1]);
    await callback();
    await settle();
    assert.equal(errors[0].message, 'GPU lost');
    assert.deepEqual(closed, [[0, 'lease']]);
    presenter.close();
    assert.equal(errors.length, 1);
  } finally {
    delete globalThis.requestAnimationFrame;
    delete globalThis.cancelAnimationFrame;
  }
});


test('capture identity comes from the completed draw and expires with its lease', async () => {
  const canvas = { hidden: true, dataset: {} };
  const presenter = createGpuPresentation({
    index: 0, canvas, onFrame: () => assert.fail(), onFallback: () => assert.fail(),
    bridge: { gpuOpen: () => new Promise(() => {}) },
  });
  assert.equal(canvas.frameMetadata, null);
  const capture = captureFixture({ source: 'color', generation: '2', sequence: '9007199254740993' });
  canvas.dataset.frameCapture = JSON.stringify(capture);
  assert.deepEqual(canvas.frameMetadata, { capture });
  presenter.close();
  assert.equal(canvas.frameMetadata, null);
});
