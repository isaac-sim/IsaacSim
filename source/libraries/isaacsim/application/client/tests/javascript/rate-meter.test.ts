// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// The viewport's fps readout. Pure arithmetic over a monotonic counter, so it is tested
// with a fake clock rather than a running stream.

import { present } from '../helpers/assertions.ts';
import { test } from 'node:test';
import assert from 'node:assert/strict';

import { createRateMeter } from '../../dist/renderer/rate-meter.js';

test('a steady stream reads its true rate', () => {
  const meter = createRateMeter();
  for (let i = 0; i <= 20; i += 1) meter.sample(i * 3, i * 100); // 30 fps
  assert.equal(Math.round(present(meter.fps())), 30);
});

test('nothing is claimed until there are two samples', () => {
  const meter = createRateMeter();
  assert.equal(meter.fps(), null);
  meter.sample(0, 0);
  assert.equal(meter.fps(), null, 'one sample is not a rate');
  meter.sample(20, 1000);
  assert.equal(meter.fps(), 20);
});

test('a stalled stream decays towards zero rather than freezing on the last good number', () => {
  // The readout has to be able to say "nothing is arriving" -- that is half its value.
  const meter = createRateMeter({ windowMs: 2000 });
  for (let i = 0; i <= 10; i += 1) meter.sample(i * 2, i * 100);
  assert.ok(present(meter.fps()) > 15);
  for (let t = 1100; t <= 3000; t += 100) meter.sample(20, t); // counter stops moving
  assert.equal(meter.fps(), 0);
});

test('a counter that restarts is treated as a new counter, not negative progress', () => {
  // Exactly what a scene switch does to a publisher: the stream is rebuilt and its
  // frame count starts again. Differencing across that would read as a huge negative.
  const meter = createRateMeter();
  meter.sample(500, 0);
  meter.sample(520, 1000);
  meter.sample(0, 1100); // world rebuilt
  meter.sample(15, 1600);
  const fps = meter.fps();
  assert.ok(present(fps) >= 0, `rate went negative across a restart: ${fps}`);
  assert.equal(Math.round(present(fps)), 30);
});

test('the window slides, so an old burst stops counting', () => {
  const meter = createRateMeter({ windowMs: 1000 });
  meter.sample(0, 0);
  meter.sample(600, 100); // a burst
  for (let t = 1200; t <= 2200; t += 100) meter.sample(600, t);
  assert.equal(meter.fps(), 0, 'the burst should have aged out of the window');
});

test('two samples at the same instant are not an infinite rate', () => {
  const meter = createRateMeter();
  meter.sample(0, 500);
  meter.sample(10, 500);
  assert.equal(meter.fps(), null);
});

test('reset clears history', () => {
  const meter = createRateMeter();
  meter.sample(0, 0);
  meter.sample(30, 1000);
  meter.reset();
  assert.equal(meter.fps(), null);
});
