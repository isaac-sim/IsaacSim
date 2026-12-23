// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// The hierarchy filter matches the four identifying facets the host reports per node:
// name, prim path, type, and applied schemas. Pure function, so no DOM or host needed.

import { treeNode } from '../helpers/host-fixtures.ts';
import { test } from 'node:test';
import assert from 'node:assert/strict';

import { matchesFilter } from '../../dist/renderer/panes/stage.js';

const node = treeNode('/World/Physics/Block_1', {
  name: 'Block_1',
  path: '/World/Physics/Block_1',
  type_name: 'Cube',
  schemas: ['PhysicsRigidBodyAPI', 'PhysicsCollisionAPI'],
});

test('an empty filter matches everything', () => {
  assert.equal(matchesFilter(node, ''), true);
});

test('matches on name', () => {
  assert.equal(matchesFilter(node, 'block'), true);
});

test('matches on prim path', () => {
  // Path matters because prims are addressed by path everywhere else in the UI.
  assert.equal(matchesFilter(node, '/world/physics'), true);
});

test('matches on type name', () => {
  assert.equal(matchesFilter(node, 'cube'), true);
});

test('matches on an applied schema', () => {
  // "which prims are rigid bodies" is a question about the applied API, not the type.
  assert.equal(matchesFilter(node, 'rigidbody'), true);
});

test('does not match unrelated text', () => {
  assert.equal(matchesFilter(node, 'sphere'), false);
});

test('tolerates nodes missing path, type or schemas', () => {
  // The tree is fetched incrementally; a node may arrive before every facet does.
  const sparse = { name: 'Thing' };
  // @ts-expect-error Exercise malformed input at the runtime boundary.
  assert.equal(matchesFilter(sparse, 'thing'), true);
  // @ts-expect-error Exercise malformed input at the runtime boundary.
  assert.equal(matchesFilter(sparse, 'cube'), false);
});
