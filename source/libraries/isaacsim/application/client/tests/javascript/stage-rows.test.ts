// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// Flattening the prim hierarchy into the rows the stage pane draws.
//
// `buildRows` was exported and documented "Pure, so the traversal can be tested without a
// DOM or a host" -- and then never tested. These are the cases that docstring was
// promising, because depth is what makes this read as a tree rather than a list, and a
// stage can hold millions of prims.

import { present } from '../helpers/assertions.ts';
import type { TreeNode } from '../../dist/renderer/api-contracts.js';
import { treeNode } from '../helpers/host-fixtures.ts';
import { test } from 'node:test';
import assert from 'node:assert/strict';

import { buildRows } from '../../dist/renderer/panes/stage.js';

/** A tree: / -> World -> {Block_1, Block_2 -> Child}, plus a Ground beside World. */
function stage() {
  const node = (path: string, name: string, children: TreeNode[] | null, extra: Partial<TreeNode> = {}) =>
    treeNode(path, {
      path,
      name,
      children,
      has_children: children === null || children.length > 0,
      type_name: 'Cube',
      schemas: [],
      ...extra,
    });
  const child = node('/World/Block_2/Child', 'Child', []);
  const nodes = new Map([
    ['/', node('/', '/', [treeNode('/World'), treeNode('/Ground')])],
    ['/World', node('/World', 'World', [treeNode('/World/Block_1'), treeNode('/World/Block_2')])],
    ['/World/Block_1', node('/World/Block_1', 'Block_1', [])],
    ['/World/Block_2', node('/World/Block_2', 'Block_2', [treeNode('/World/Block_2/Child')])],
    ['/World/Block_2/Child', child],
    ['/Ground', node('/Ground', 'Ground', [])],
  ]);
  return nodes;
}

const paths = (result: ReturnType<typeof buildRows>) => result.rows.map((r) => r.node.path);

test('nothing fetched yet yields no rows', () => {
  assert.deepEqual(buildRows({ nodes: new Map(), expanded: new Set(), rootPath: null, filter: '' }), {
    rows: [],
    truncated: false,
  });
});

test('the pseudo-root is not drawn; its children are the top level', () => {
  // "/" is noise in a pane this narrow, and drawing it would cost a level of indent.
  const result = buildRows({ nodes: stage(), expanded: new Set(), rootPath: '/', filter: '' });
  assert.deepEqual(paths(result), ['/World', '/Ground']);
  assert.deepEqual(
    result.rows.map((r) => r.depth),
    [0, 0],
  );
});

test('an expanded row reveals its children, one level deeper', () => {
  const result = buildRows({
    nodes: stage(),
    expanded: new Set(['/World']),
    rootPath: '/',
    filter: '',
  });
  assert.deepEqual(paths(result), ['/World', '/World/Block_1', '/World/Block_2', '/Ground']);
  assert.deepEqual(
    result.rows.map((r) => r.depth),
    [0, 1, 1, 0],
  );
});

test('depth accumulates through nesting', () => {
  // Depth is the whole reason this reads as a tree; a flat list is what a wrong one looks
  // like, and it looks plausible.
  const result = buildRows({
    nodes: stage(),
    expanded: new Set(['/World', '/World/Block_2']),
    rootPath: '/',
    filter: '',
  });
  const depth = Object.fromEntries(result.rows.map((r) => [r.node.path, r.depth]));
  assert.equal(depth['/World'], 0);
  assert.equal(depth['/World/Block_2'], 1);
  assert.equal(depth['/World/Block_2/Child'], 2);
});

test('a collapsed row hides its subtree', () => {
  const result = buildRows({ nodes: stage(), expanded: new Set(), rootPath: '/', filter: '' });
  assert.ok(!paths(result).includes('/World/Block_1'));
});

test('children the host has not sent are requested, not silently treated as a leaf', () => {
  // `children: null` means "stopped at the depth limit", which is not the same as "no
  // children". Confusing the two makes a populated subtree look empty.
  const nodes = stage();
  nodes.set('/World', { ...present(nodes.get('/World')), children: null });
  const asked: string[] = [];
  buildRows({
    nodes,
    expanded: new Set(['/World']),
    rootPath: '/',
    filter: '',
    onNeedChildren: (path) => asked.push(path),
  });
  assert.deepEqual(asked, ['/World']);
});

test('filtering searches everything fetched, not only what is expanded', () => {
  // A filter that showed only opened rows would make you find the prim before you could
  // search for it.
  const result = buildRows({
    nodes: stage(),
    expanded: new Set(),
    rootPath: '/',
    filter: 'block',
  });
  assert.deepEqual(
    paths(result),
    ['/World/Block_1', '/World/Block_2', '/World/Block_2/Child'].filter((p) => p.toLowerCase().includes('block')),
  );
});

test('filtered rows are flat and sorted, since the hierarchy is not what you asked for', () => {
  const result = buildRows({
    nodes: stage(),
    expanded: new Set(),
    rootPath: '/',
    filter: 'o',
  });
  assert.ok(result.rows.every((r) => r.depth === 0));
  assert.deepEqual(paths(result), [...paths(result)].sort());
});

test('the root itself never appears among filtered matches', () => {
  const result = buildRows({ nodes: stage(), expanded: new Set(), rootPath: '/', filter: '/' });
  assert.ok(!paths(result).includes('/'));
});

test('a filter matching everything is truncated rather than locking up the pane', () => {
  // A stage can hold millions of prims and this runs on the UI thread.
  const nodes = new Map([['/', treeNode('/', { name: '/', children: [], has_children: false })]]);
  for (let i = 0; i < 50; i++) {
    nodes.set(
      `/p${i}`,
      treeNode(`/p${i}`, {
        path: `/p${i}`,
        name: `p${i}`,
        children: [],
        has_children: false,
        type_name: '',
        schemas: [],
      }),
    );
  }
  const result = buildRows({
    nodes,
    expanded: new Set(),
    rootPath: '/',
    filter: 'p',
    maxRows: 10,
  });
  assert.equal(result.rows.length, 10);
  assert.equal(result.truncated, true);
});

test('the row cap also bounds an expanded traversal', () => {
  const result = buildRows({
    nodes: stage(),
    expanded: new Set(['/World', '/World/Block_2']),
    rootPath: '/',
    filter: '',
    maxRows: 2,
  });
  assert.equal(result.rows.length, 2);
  assert.equal(result.truncated, true);
});
