// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// The stage pane must be able to show a prim that is the 3,000th child of its parent.
//
// Expansion has always been lazy by DEPTH -- the host returns `children: null` at the
// limit and the row fetches on demand -- and that was never the problem. The problem was
// BREADTH. `/World/Warehouse` in `warehouse_carter.usda` has 3,148 direct children, and
// the pane rendered every visible row into the DOM, so it needed a cap to stay usable.
// The cap was 2,000. Expanding that one prim rendered 2,000 rows, printed "narrow the
// filter", and left 1,152 prims with no way to reach them at all:
//
//     collapsed            rows=    5  truncated=false
//     Warehouse expanded   rows= 2000  truncated=true
//     last row rendered: /World/Warehouse/Prop_1994
//
// Rendering is windowed now: the DOM holds the rows around the scroll offset and two
// spacers standing in for the height of the rest. `windowRows` is that arithmetic, and it
// is where an off-by-one shows up as rows jittering under the cursor rather than a crash.

import { present } from '../helpers/assertions.ts';
import { test } from 'node:test';
import assert from 'node:assert/strict';

import { buildRows, windowRows, scrollToRow } from '../../dist/renderer/panes/stage.js';
import { WAREHOUSE_SIBLINGS, warehouseStage } from '../fixtures/stages.ts';

const ROW = 28;

test('at the top, the window starts at the first row', () => {
  const view = windowRows(3148, 0, 560, ROW, 12);
  assert.equal(view.first, 0);
  assert.equal(view.padTopPx, 0);
  assert.ok(view.count >= Math.ceil(560 / ROW), 'covers the viewport');
});

test('the window follows the scroll offset', () => {
  const view = windowRows(3148, 100 * ROW, 560, ROW, 12);
  assert.equal(view.first, 100 - 12, 'one overscan above the first visible row');
  assert.equal(view.padTopPx, (100 - 12) * ROW);
});

test('the spacers always account for every row outside the window', () => {
  for (const scrollTop of [0, 500, 12_345, 3147 * ROW]) {
    const view = windowRows(3148, scrollTop, 560, ROW, 12);
    const accounted = view.padTopPx / ROW + view.count + view.padBottomPx / ROW;
    assert.equal(accounted, 3148, `scrollTop=${scrollTop} lost ${3148 - accounted} rows of scroll height`);
  }
});

test('the DOM stays small however big the stage is', () => {
  // The whole point. 24,119 prims is the warehouse fully expanded.
  const view = windowRows(24_119, 9_000, 560, ROW, 12);
  assert.ok(view.count < 60, `window held ${view.count} rows`);
});

test('scrolled to the end, the window stops at the last row', () => {
  const view = windowRows(3148, 1e9, 560, ROW, 12);
  assert.equal(view.first + view.count, 3148);
  assert.equal(view.padBottomPx, 0);
});

test('an empty tree windows to nothing rather than to NaN', () => {
  assert.deepEqual(windowRows(0, 0, 560, ROW, 12), { first: 0, count: 0, padTopPx: 0, padBottomPx: 0 });
});

test('a viewport shorter than one row still shows a row', () => {
  const view = windowRows(10, 0, 0, ROW, 0);
  assert.ok(view.count >= 1, 'a pane dragged shut must not render an empty tree');
});

test('the 3,148-child prim is now reachable end to end', () => {
  // Against the real shape, from ../fixtures/stages.ts, so the number is the scene's
  // rather than one this test invented.
  const { nodes, expandedAll } = warehouseStage();
  const { rows, truncated } = buildRows({
    nodes,
    expanded: expandedAll,
    rootPath: '/',
    filter: '',
  });
  assert.equal(truncated, false, 'the walk no longer gives up');
  // World, its four children (Carter, FillLight, PhysicsScene, Warehouse), and every
  // one of the Warehouse's own. The +5 is the fixture's real shape, not a fudge.
  assert.equal(rows.length, WAREHOUSE_SIBLINGS + 5, 'every prim the tree can show');

  const end = windowRows(rows.length, rows.length * ROW, 560, ROW, 12);
  const last = rows[end.first + end.count - 1];
  assert.equal(
    present(last).node.path,
    `/World/Warehouse/Prop_${WAREHOUSE_SIBLINGS - 1}`,
    'the last child is in the DOM when scrolled to the bottom',
  );
});

test('a prim whose children were never fetched still offers an expander', () => {
  // /World/Carter comes back with `children: null` at the depth limit. Losing that
  // distinction is how a lazily-loaded tree turns into a tree with missing branches.
  const { nodes } = warehouseStage(4);
  const carter = nodes.get('/World/Carter');
  assert.equal(present(carter).children, null, 'fixture keeps the unfetched shape');
  assert.equal(present(carter).has_children, true);

  const asked: string[] = [];
  buildRows({
    nodes,
    expanded: new Set(['/World', '/World/Carter']),
    rootPath: '/',
    filter: '',
    onNeedChildren: (path) => asked.push(path),
  });
  assert.deepEqual(asked, ['/World/Carter'], 'expanding it asks the host for its children');
});

// -- revealing a prim that is not in the DOM ----------------------------------
//
// Two features met here. Revealing a picked prim handed its <li> to `scrollIntoView`,
// which works only while every row is in the DOM -- true before rendering was windowed,
// and false after. The window holds a few dozen rows, so the row a pick needs to reveal is
// usually not there: the query returns null, the optional call does nothing, and the pane
// simply never scrolls. Nothing throws, which is what makes it worth a test.

test('a row above the fold scrolls up to meet it', () => {
  assert.equal(scrollToRow(10, 100 * ROW, 560, ROW), 10 * ROW);
});

test('a row below the fold scrolls down just far enough', () => {
  // Just far enough, not centred: the row lands at the bottom edge.
  assert.equal(scrollToRow(100, 0, 560, ROW), 101 * ROW - 560);
});

test('a row already on screen does not move the pane', () => {
  // The `nearest` rule. Picking through siblings must not scroll on every click.
  assert.equal(scrollToRow(5, 0, 560, ROW), null);
  assert.equal(scrollToRow(19, 0, 560, ROW), null, 'last fully visible row');
});

test('a prim not in the row list is not scrolled to', () => {
  // findIndex returns -1 for a prim from a world that has since been replaced.
  assert.equal(scrollToRow(-1, 0, 560, ROW), null);
});

test('the 3,000th prim can be revealed, which is the whole point', () => {
  const { nodes, expandedAll } = warehouseStage();
  const { rows } = buildRows({ nodes, expanded: expandedAll, rootPath: '/', filter: '' });
  const index = rows.findIndex((r) => r.node.path === `/World/Warehouse/Prop_${WAREHOUSE_SIBLINGS - 1}`);
  assert.ok(index > 0, 'the row exists in the list');

  const target = scrollToRow(index, 0, 560, ROW);
  assert.ok(present(target) > 0, 'and the pane knows where to scroll for it');
  // And once there, the window really does contain it.
  const view = windowRows(rows.length, present(target), 560, ROW, 12);
  assert.ok(index >= view.first && index < view.first + view.count, 'the revealed row is inside the painted window');
});
