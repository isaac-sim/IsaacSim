// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// "0 fps" meant two opposite things, so it is no longer said.
//
// Reported from the app: the viewport sometimes reads 0 fps, and that is confusing. It
// was also correct. A stopped world publishes nothing at all -- measured directly against
// a running host, where frame ids advanced only when the camera moved and not once in the
// four seconds between -- because the publisher skips work nobody is waiting for.
//
// So zero is the truth while nothing is being rendered, and a fault while the simulation
// is running. A number cannot carry that difference; a word can. `idle` and the 0.5
// threshold are taken from sim_viewer_omniui's HUD, which had already reached the same
// conclusion -- "a viewport with nothing to draw is not running slowly, it is running not
// at all" -- so both apps now describe the same condition with the same word.

import { test } from 'node:test';
import assert from 'node:assert/strict';

import { describeFrameRate, IDLE_FPS } from '../../dist/renderer/rate-meter.js';

test('a real rate is still a number', () => {
  assert.deepEqual(describeFrameRate({ fps: 14.9, runState: 'playing' }), { text: '15 fps', level: 'ok' });
  assert.deepEqual(describeFrameRate({ fps: 7.48, runState: 'stopped' }), { text: '7 fps', level: 'ok' });
});

test('no frames while the world is not advancing reads as idle', () => {
  // The reported confusion, and the case that is not a fault.
  for (const runState of ['stopped', 'paused', null, undefined]) {
    assert.deepEqual(
      describeFrameRate({ fps: 0, ...(runState === undefined ? {} : { runState }) }),
      { text: 'idle', level: 'ok' },
      String(runState),
    );
  }
});

test('no frames while the simulation runs is a fault, and says so', () => {
  // Calling this "idle" would be actively misleading: something IS being rendered and
  // none of it is arriving. omniui's HUD stops at idle; this is the case it cannot say.
  assert.deepEqual(describeFrameRate({ fps: 0, runState: 'playing' }), { text: 'stalled', level: 'warn' });
});

test('a rate that merely rounds to zero is idle, not "0 fps"', () => {
  // The trap the threshold exists for: Math.round(0.4) is 0, so a fraction of a frame per
  // second used to be printed as a performance number.
  assert.equal(describeFrameRate({ fps: 0.4, runState: 'stopped' }).text, 'idle');
  assert.equal(describeFrameRate({ fps: 0.49, runState: 'playing' }).text, 'stalled');
});

test('the threshold is where the wording changes, exactly', () => {
  assert.equal(describeFrameRate({ fps: IDLE_FPS, runState: 'stopped' }).text, '1 fps');
  assert.equal(describeFrameRate({ fps: IDLE_FPS - 0.01, runState: 'stopped' }).text, 'idle');
});

test('no measurement yet shows nothing at all', () => {
  // A scene switch resets the meter, and it reports null until two samples exist. A blank
  // label is honest there; "idle" would claim knowledge the meter does not have.
  assert.deepEqual(describeFrameRate({ fps: null, runState: 'playing' }), { text: '', level: 'ok' });
  assert.deepEqual(describeFrameRate({ fps: undefined, runState: 'stopped' }), { text: '', level: 'ok' });
});

test('only a fault is styled as one', () => {
  // The level drives the warn colour, so an ordinary idle viewport must not look broken.
  assert.equal(describeFrameRate({ fps: 0, runState: 'stopped' }).level, 'ok');
  assert.equal(describeFrameRate({ fps: 0, runState: 'playing' }).level, 'warn');
  assert.equal(describeFrameRate({ fps: 30, runState: 'playing' }).level, 'ok');
});
