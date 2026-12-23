// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import { simulation } from '../helpers/host-fixtures.ts';
import { present } from '../helpers/assertions.ts';
import { test } from 'node:test';
import assert from 'node:assert/strict';
import * as state from '../../dist/renderer/state.js';

test('selected subscriptions skip diagnostic changes but retain current state', () => {
  const values = [];
  state.set('sim', null);
  const unsubscribe = state.subscribe(
    'sim',
    (value) => values.push(value),
    (value) => value?.run_state,
  );
  state.set('sim', simulation({ run_state: 'stopped', ticks: 1 }));
  state.set('sim', simulation({ run_state: 'stopped', ticks: 2 }));
  assert.equal(values.length, 2);
  assert.equal(present(state.get('sim')).ticks, 2);
  state.set('sim', simulation({ run_state: 'playing', ticks: 3 }));
  assert.equal(values.length, 3);
  unsubscribe();
  state.set('sim', null);
  assert.equal(values.length, 3);
});
