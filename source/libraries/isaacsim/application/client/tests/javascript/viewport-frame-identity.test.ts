// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import { view, simulation } from '../helpers/host-fixtures.ts';

import test from 'node:test';
import assert from 'node:assert/strict';

import { frameIdentityText, frameIdentityTitle } from '../../dist/renderer/panes/viewport.js';

const unavailable = 'Sim —';
const first = view({ index: 0, presented_frame: 1234, presented_sim_time_ns: 2_500_000_000 });
const second = view({ index: 1, presented_frame: 56, presented_sim_time_ns: 1_234_567_890 });

test('each viewport uses its own frame and time, not the simulation clock or fallback stream', () => {
  const fallback = { encoding: 'jpeg', frame_id: 9999, sim_time_ns: 8_000_000_000 };
  const sim = simulation({
    sim_time_ns: 9_000_000_000,
    views: [first, second],
    streams: { fallback },
  });
  assert.equal(frameIdentityText(sim, 0), 'Sim 2.500 s');
  assert.equal(frameIdentityText(sim, 1), 'Sim 1.235 s');
  sim.views[0] = view({ index: 0, presented_frame: 1235, presented_sim_time_ns: 2_600_000_000 });
  assert.equal(frameIdentityText(sim, 0), 'Sim 2.600 s');
  assert.equal(frameIdentityText(sim, 1), 'Sim 1.235 s');
});

test('frame zero and simulation time zero are valid', () => {
  assert.equal(
    frameIdentityText(simulation({ views: [view({ index: 0, presented_frame: 0, presented_sim_time_ns: 0 })] }), 0),
    'Sim 0.000 s',
  );
});

test('paused and stopped views retain their frame identity', () => {
  for (const run_state of ['paused', 'stopped'] as const) {
    assert.equal(frameIdentityText(simulation({ run_state, views: [first] }), 0), 'Sim 2.500 s');
  }
});

test('scene changes, reset, disconnection and inactive views clear old metadata', () => {
  for (const sim of [
    null,
    simulation({ views: [] }),
    simulation({ scene: { ...simulation().scene, loading: true }, views: [first] }),
    simulation({ resetting: true, views: [first] }),
  ]) {
    assert.equal(frameIdentityText(sim, 0), unavailable);
  }
  assert.equal(frameIdentityText(simulation({ views: [first] }), 1), unavailable);
  assert.equal(
    frameIdentityText(simulation({ scene: { ...simulation().scene, loading: false }, views: [second] }), 1),
    'Sim 1.235 s',
  );
});

test('the unpublished frame sentinel never produces a misleading frame identity', () => {
  for (const invalid of [-1]) {
    assert.equal(
      frameIdentityText(simulation({ views: [view({ ...first, presented_frame: invalid })] }), 0),
      unavailable,
    );
    assert.equal(
      frameIdentityText(simulation({ views: [view({ ...first, presented_sim_time_ns: invalid })] }), 0),
      unavailable,
    );
  }
});

test('the renderer frame id stays out of the label and is kept in the tooltip', () => {
  const sim = simulation({ views: [view({ index: 0, presented_frame: 553_816_666_742, presented_sim_time_ns: 0 })] });
  assert.equal(frameIdentityText(sim, 0), 'Sim 0.000 s');
  assert.match(frameIdentityTitle(sim, 0), /renderer frame 553816666742/);
  assert.doesNotMatch(frameIdentityTitle(null, 0), /renderer frame/);
});
