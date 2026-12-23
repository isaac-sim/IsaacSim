// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import test from 'node:test';
import assert from 'node:assert/strict';
import * as api from '../../dist/renderer/api.js';
import * as state from '../../dist/renderer/state.js';
import { mountAuthoringExport } from '../../dist/renderer/authoring.js';
import { simulation } from '../helpers/host-fixtures.ts';

const settle = () => new Promise(resolve => setImmediate(resolve));

test('authoring discovery tolerates startup, reload and unsupported hosts, then recovers', async t => {
  api.configure(null);
  state.set('sim', null);
  state.clearError();
  let reads = 0, generation = 0;
  const fetch = t.mock.method(globalThis, 'fetch', async () => {
    reads++;
    if (reads === 1) return Response.json({ code: 'reloading', message: 'Loading' }, { status: 503 });
    if (reads === 2) return Response.json({}); // A host without editing capabilities.
    return Response.json({ generation, authoring: true, paths: [], roots: [], pivot_key: null, world_matrix: null, transform: false, live: false, reason: '' });
  });
  const control = mountAuthoringExport(() => {});
  t.after(() => { api.configure(null); state.set('sim', null); state.clearError(); });
  await settle();
  assert.equal(fetch.mock.callCount(), 0);
  assert.equal(state.get('error'), null);
  api.configure('http://authoring.test');
  for (generation = 0; generation < 3; generation++) {
    state.set('sim', simulation({ generation }));
    await settle();
    assert.equal(state.get('error'), null);
    assert.equal(control.availability('save-as').canOpen, generation === 2);
  }
  state.set('sim', simulation({ generation, scene: { loading: true, path: '/next.usda', error: null } }));
  await settle();
  assert.equal(reads, 3);
  assert.equal(control.availability('save-as').canOpen, false);
  state.set('sim', simulation({ generation }));
  await settle();
  assert.equal(control.availability('save-as').canOpen, true);
  assert.equal(state.get('error'), null);
  state.report('authoring', 'Save failed');
  state.set('sim', simulation({ generation }));
  await settle();
  assert.equal(state.get('error').message, 'Save failed', 'discovery cannot clear a failed user operation');
});
