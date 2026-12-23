// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// Which prims must be OPEN for a picked one to have a row.
//
// Picking in a viewport selects a prim the stage tree may never have drawn: `buildRows`
// emits a row only when the parent is expanded, so a prim under collapsed ancestors had
// nothing to mark. The click filled the property inspector and left the tree unchanged,
// which reads as the pick having failed.
//
// The chain is the whole of the fix, so it is pinned here rather than assumed.

import { treeNode } from '../helpers/host-fixtures.ts';
import { test } from 'node:test';
import assert from 'node:assert/strict';

import { ancestorsOf, buildRows, planReveal } from '../../dist/renderer/panes/stage.js';

test('the chain is the parents, outermost first', () => {
  assert.deepEqual(ancestorsOf('/World/Forklift/Body'), ['/', '/World', '/World/Forklift']);
});

test('the prim itself is not opened', () => {
  // Opening it would additionally reveal its children, which is more than was asked for
  // -- a row exists as soon as its PARENT is open.
  assert.ok(!ancestorsOf('/World/Forklift/Body').includes('/World/Forklift/Body'));
});

test('a top-level prim needs only the root', () => {
  assert.deepEqual(ancestorsOf('/World'), ['/']);
});

test('the root itself needs nothing opened beyond itself', () => {
  assert.deepEqual(ancestorsOf('/'), ['/']);
});

test('a relative or non-string path yields nothing rather than guessing', () => {
  for (const bad of ['World/Forklift', '', null, undefined, 42]) {
    // @ts-expect-error Exercise rejection of malformed runtime paths.
    assert.deepEqual(ancestorsOf(bad), [], `${bad} should yield []`);
  }
});

test('prim paths stay POSIX even when the host is Windows', () => {
  // The content browser has to read the host's native separator; a prim path never does.
  // Treating a backslash as a separator here would split a legal prim name.
  assert.deepEqual(ancestorsOf('/World/A\\B/C'), ['/', '/World', '/World/A\\B']);
});

// -- the reason it matters -------------------------------------------------------

/** A two-level stage: /World/Forklift/Body, nothing expanded. */
function stage() {
  const body = treeNode('/World/Forklift/Body', { name: 'Body', children: [], has_children: false });
  const forklift = treeNode('/World/Forklift', { name: 'Forklift', children: [body], has_children: true });
  const world = treeNode('/World', { name: 'World', children: [forklift], has_children: true });
  const root = treeNode('/', { name: '/', children: [world], has_children: true });
  const nodes = new Map([
    [root.path, root],
    [world.path, world],
    [forklift.path, forklift],
    [body.path, body],
  ]);
  return { nodes, rootPath: '/' };
}

test('a picked prim under collapsed ancestors has no row at all', () => {
  // The defect, stated as a test: nothing to toggle a class on, so the pick looked inert.
  const { nodes, rootPath } = stage();
  const { rows } = buildRows({ nodes, expanded: new Set(), rootPath, filter: '' });
  assert.deepEqual(
    rows.map((r) => r.node.path),
    ['/World'],
  );
});

test('opening the chain is exactly what gives it one', () => {
  const { nodes, rootPath } = stage();
  const expanded = new Set(ancestorsOf('/World/Forklift/Body'));
  const { rows } = buildRows({ nodes, expanded, rootPath, filter: '' });
  assert.deepEqual(
    rows.map((r) => r.node.path),
    ['/World', '/World/Forklift', '/World/Forklift/Body'],
  );
});

// -- what a reveal actually decides ----------------------------------------------
//
// `planReveal` is the half of the reveal worth testing: which ancestors to open, and
// which subtree to ask the host for next. It was extracted precisely because the earlier
// tests here passed with the reveal UNWIRED -- they pinned the chain and the defect, but
// nothing that would notice the fix being removed.

/** A stage where `/World`'s children are known but `/World/Forklift`'s are not. */
function partiallyFetched() {
  const forklift = treeNode('/World/Forklift', { name: 'Forklift', children: null, has_children: true });
  const world = treeNode('/World', { name: 'World', children: [forklift], has_children: true });
  const root = treeNode('/', { name: '/', children: [world], has_children: true });
  return new Map([
    ['/', root],
    ['/World', world],
    ['/World/Forklift', forklift],
  ]);
}

test('a fully fetched, fully open tree needs nothing', () => {
  const { nodes } = stage();
  const expanded = new Set(['/', '/World', '/World/Forklift']);
  assert.deepEqual(planReveal({ nodes, expanded, path: '/World/Forklift/Body' }), {
    open: [],
    fetch: null,
    done: true,
  });
});

test('a closed tree reports every ancestor to open', () => {
  const { nodes } = stage();
  const plan = planReveal({ nodes, expanded: new Set(), path: '/World/Forklift/Body' });
  assert.deepEqual(plan.open, ['/', '/World', '/World/Forklift']);
  assert.equal(plan.fetch, null, 'everything is already fetched');
  assert.equal(plan.done, false);
});

test('an unfetched subtree is requested at the SHALLOWEST gap', () => {
  // Children arrive top-down, so asking for a deeper ancestor would be asking about a
  // prim the host has not told us exists yet.
  //
  // TWO gaps on purpose. With one, shallowest and deepest are the same node and this
  // asserts nothing -- which is exactly what the first version of this test did, and a
  // mutation that reversed the search passed it.
  const deep = treeNode('/World/Forklift/Arm', { name: 'Arm', children: null, has_children: true });
  const forklift = treeNode('/World/Forklift', { name: 'Forklift', children: null, has_children: true });
  const world = treeNode('/World', { name: 'World', children: [forklift], has_children: true });
  const root = treeNode('/', { name: '/', children: [world], has_children: true });
  const nodes = new Map([
    ['/', root],
    ['/World', world],
    ['/World/Forklift', forklift],
    ['/World/Forklift/Arm', deep],
  ]);
  const plan = planReveal({ nodes, expanded: new Set(), path: '/World/Forklift/Arm/Grip' });
  assert.equal(plan.fetch, '/World/Forklift', 'the shallower gap, not /World/Forklift/Arm');
  assert.equal(plan.done, false);
});

test('one gap is still requested', () => {
  const nodes = partiallyFetched();
  const plan = planReveal({ nodes, expanded: new Set(), path: '/World/Forklift/Body' });
  assert.equal(plan.fetch, '/World/Forklift');
});

test('children: [] is "none", not "not fetched"', () => {
  // The distinction the whole walk turns on. Treating [] as a gap would re-request a leaf
  // for ever, which is what MAX_REVEAL_ROUNDS would then be quietly papering over.
  const leaf = treeNode('/World/Empty', { name: 'Empty', children: [], has_children: false });
  const world = treeNode('/World', { name: 'World', children: [leaf], has_children: true });
  const nodes = new Map([
    ['/', treeNode('/', { children: [world] })],
    ['/World', world],
    ['/World/Empty', leaf],
  ]);
  const plan = planReveal({ nodes, expanded: new Set(['/', '/World']), path: '/World/Empty' });
  assert.equal(plan.fetch, null);
  assert.equal(plan.done, true);
});

test('a prim the host has never mentioned asks for nothing it cannot know', () => {
  // Nothing in the chain has a gap, and the prim is unknown: there is no useful request
  // to make, so the loop must stop rather than spin to its bound.
  const { nodes } = stage();
  const plan = planReveal({
    nodes,
    expanded: new Set(['/', '/World', '/World/Forklift']),
    path: '/World/Forklift/Body/Missing/Deeper',
  });
  assert.equal(plan.fetch, null, 'no ancestor has unfetched children');
  assert.equal(plan.done, false, 'and it is still not revealed');
});

test('a malformed path is a no-op rather than a walk', () => {
  const { nodes } = stage();
  assert.deepEqual(planReveal({ nodes, expanded: new Set(), path: 'World/Relative' }), {
    open: [],
    fetch: null,
    done: true,
  });
});
