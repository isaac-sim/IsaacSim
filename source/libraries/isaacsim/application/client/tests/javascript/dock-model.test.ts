// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// The dock model is the only part of docking that can be tested -- there is no DOM harness
// in this app and the plan of record is not to write one. So the model was written to hold
// every decision, and this file is where the feature is actually verified. The reconciler
// it feeds has nothing to decide and correspondingly little to check.
//
// Two properties matter more than any individual case and are asserted repeatedly:
//
//   - a pane appears exactly ONCE. Two homes for one element means the reconciler moves it
//     twice and the second silently wins.
//   - a split has at least two children. A one-child split renders a splitter with nothing
//     on one side of it.

import { present } from '../helpers/assertions.ts';
import test from 'node:test';
import assert from 'node:assert/strict';

import * as dock from '../../dist/renderer/dock-model.js';

const { leaf, split } = dock;

function splitNode(node: dock.DockTree | undefined): dock.Split {
  assert.ok(node?.type === 'split', 'Expected a split');
  return node;
}
function tabsNode(node: dock.DockTree | undefined): dock.Tabs {
  assert.ok(node?.type === 'tabs', 'Expected tabs');
  return node;
}
function leafNode(node: dock.DockTree | undefined): dock.Leaf {
  assert.ok(node?.type === 'leaf', 'Expected a leaf');
  return node;
}

/** Assert the two structural invariants everywhere in the tree. */
function assertWellFormed(node: dock.DockTree, label = 'tree') {
  if (node === null) return;
  const seen = new Set();
  const walk = (current: dock.DockNode, depth: number) => {
    assert.ok(depth < 40, `${label}: runaway depth`);
    if (current.type === 'leaf') {
      assert.ok(!seen.has(current.pane), `${label}: ${current.pane} appears twice`);
      seen.add(current.pane);
      return;
    }
    if (current.type === 'tabs') {
      assert.ok(current.panes.length >= 2, `${label}: a group of ${current.panes.length} should be a leaf`);
      assert.ok(
        current.active >= 0 && current.active < current.panes.length,
        `${label}: active ${current.active} is outside the group`,
      );
      for (const pane of current.panes) {
        assert.ok(!seen.has(pane), `${label}: ${pane} appears twice`);
        seen.add(pane);
      }
      return;
    }
    assert.equal(current.type, 'split', `${label}: unknown node type`);
    assert.ok(current.children.length >= 2, `${label}: split with ${current.children.length} child(ren)`);
    assert.equal(current.sizes.length, current.children.length, `${label}: sizes disagree with children`);
    const total = current.sizes.reduce((sum, value) => sum + value, 0);
    assert.ok(Math.abs(total - 1) < 1e-9, `${label}: sizes sum to ${total}`);
    for (const child of current.children) {
      if (child.type === 'split') assert.notEqual(child.dir, current.dir, `${label}: unmerged same-direction split`);
      walk(child, depth + 1);
    }
  };
  walk(node, 0);
}

// ---------------------------------------------------------------- dock

test('docking right of a leaf makes a row with the target first', () => {
  const model = dock.dock(split('col', [leaf('a'), leaf('b')]), 'b', 'a', 'right');
  assert.deepEqual(dock.panes(model), ['a', 'b']);
  assert.equal(splitNode(model).dir, 'row');
  assertWellFormed(model);
});

test('docking left of a leaf puts the moved pane first', () => {
  const model = dock.dock(split('col', [leaf('a'), leaf('b')]), 'b', 'a', 'left');
  assert.deepEqual(dock.panes(model), ['b', 'a']);
  assert.equal(splitNode(model).dir, 'row');
});

test('top and bottom produce a column', () => {
  const start = split('row', [leaf('a'), leaf('b')]);
  assert.equal(splitNode(dock.dock(start, 'b', 'a', 'top')).dir, 'col');
  assert.equal(splitNode(dock.dock(start, 'b', 'a', 'bottom')).dir, 'col');
});

test('a pane is moved, never copied', () => {
  // The failure this prevents: `dock` that inserts without removing leaves the pane in
  // two places, the reconciler adopts the element twice, and the first home goes blank.
  const start = split('row', [leaf('a'), leaf('b'), leaf('c')]);
  const model = dock.dock(start, 'a', 'c', 'bottom');
  assert.equal(dock.panes(model).filter((pane) => pane === 'a').length, 1);
  assert.deepEqual(dock.panes(model).sort(), ['a', 'b', 'c']);
  assertWellFormed(model);
});

test('docking a pane onto itself changes nothing', () => {
  const start = split('row', [leaf('a'), leaf('b')]);
  assert.equal(dock.dock(start, 'a', 'a', 'left'), start);
});

test('docking onto an absent target changes nothing', () => {
  const start = split('row', [leaf('a'), leaf('b')]);
  assert.equal(dock.dock(start, 'a', 'nope', 'left'), start);
});

test('an unknown edge changes nothing', () => {
  // The drag layer calls dock() on every drop, including releases over no drop zone.
  const start = split('row', [leaf('a'), leaf('b')]);
  // @ts-expect-error Exercise an unknown drop edge at runtime.
  assert.equal(dock.dock(start, 'a', 'b', 'sideways'), start);
  // @ts-expect-error Exercise a release outside any drop zone.
  assert.equal(dock.dock(start, 'a', 'b', undefined), start);
});

test('the only pane cannot be docked away from itself', () => {
  // Removing it first would empty the tree, and returning null here would blank the
  // window on a drag that should simply do nothing.
  const start = leaf('a');
  assert.equal(dock.dock(start, 'a', null, 'left'), start);
});

test('docking against null targets the whole layout', () => {
  const start = split('col', [leaf('a'), leaf('b')]);
  const model = dock.dock(start, 'c', null, 'left');
  assert.equal(splitNode(model).dir, 'row');
  assert.deepEqual(dock.panes(model), ['c', 'a', 'b']);
  assertWellFormed(model);
});

test('docking a pane the tree does not hold adds it', () => {
  // How a newly opened viewport enters the layout.
  const model = dock.dock(split('row', [leaf('a'), leaf('b')]), 'viewport:2', 'b', 'bottom');
  assert.deepEqual(dock.panes(model).sort(), ['a', 'b', 'viewport:2']);
  assertWellFormed(model);
});

test('repeated docking in one direction stays flat', () => {
  // Without the splice in normalize this nests one level per drop, and after a few moves
  // the splitters stop lining up with any visible boundary.
  let model: dock.DockTree = split('row', [leaf('a'), leaf('b')]);
  model = dock.dock(model, 'c', 'a', 'right');
  model = dock.dock(model, 'd', 'c', 'right');
  model = dock.dock(model, 'e', 'd', 'right');
  assert.equal(splitNode(model).dir, 'row');
  assert.equal(splitNode(model).children.length, 5);
  assert.ok(splitNode(model).children.every((child) => child.type === 'leaf'));
  assert.deepEqual(dock.panes(model), ['a', 'c', 'd', 'e', 'b']);
  assertWellFormed(model);
});

test('a splice preserves the widths the panes already had', () => {
  // `row [big, small]`, then split `big` in two: the two halves together must still
  // occupy what `big` did, or every dock reshuffles the whole row.
  const start = split('row', [leaf('a'), leaf('b')], [0.8, 0.2]);
  const model = dock.dock(start, 'c', 'a', 'right');
  assert.equal(splitNode(model).children.length, 3);
  const [a, c, b] = splitNode(model).sizes;
  assert.ok(Math.abs(present(a) + present(c) - 0.8) < 1e-9, `a+c should be 0.8, got ${present(a) + present(c)}`);
  assert.ok(Math.abs(present(a) - present(c)) < 1e-9, 'the split halves should be equal');
  assert.ok(Math.abs(present(b) - 0.2) < 1e-9, 'the untouched pane should keep its width');
});

test('moving the last pane out of a column collapses it', () => {
  // `row [ col [a, b], c ]` -- move `a` away and the column has one child, so it must
  // become that child rather than remain a split with a splitter and nothing beside it.
  const start = split('row', [split('col', [leaf('a'), leaf('b')]), leaf('c')]);
  const model = dock.dock(start, 'a', 'c', 'right');
  assert.deepEqual(dock.panes(model), ['b', 'c', 'a']);
  assertWellFormed(model);
});

// ---------------------------------------------------------------- close

test('closing a pane removes it and rebalances the survivors', () => {
  const start = split('row', [leaf('a'), leaf('b'), leaf('c')], [0.5, 0.25, 0.25]);
  const model = dock.close(start, 'b');
  assert.deepEqual(dock.panes(model), ['a', 'c']);
  // a kept twice c's width before, and must still.
  assert.ok(Math.abs(present(splitNode(model).sizes[0]) / present(splitNode(model).sizes[1]) - 2) < 1e-9);
  assertWellFormed(model);
});

test('closing the last pane yields null, not an empty split', () => {
  // A real outcome the caller has to decide about: viewports.js refuses to close the
  // last viewport, and the dock must be able to say the layout would be empty.
  assert.equal(dock.close(leaf('a'), 'a'), null);
});

test('closing an absent pane leaves the tree well-formed', () => {
  const start = split('row', [leaf('a'), leaf('b')]);
  const model = dock.close(start, 'nope');
  assert.deepEqual(dock.panes(model), ['a', 'b']);
  assertWellFormed(model);
});

test('closing collapses every split it empties, not just the innermost', () => {
  const start = split('row', [split('col', [split('row', [leaf('a')]), leaf('b')]), leaf('c')]);
  const model = dock.close(dock.close(start, 'a'), 'b');
  assert.deepEqual(dock.panes(model), ['c']);
  assert.ok(dock.isLeaf(model), 'a lone survivor should be a leaf, not a nest of splits');
});

// ---------------------------------------------------------------- normalize

test('normalize hoists a single child and discards its sizes', () => {
  const model = dock.normalize(split('row', [leaf('a')]));
  assert.deepEqual(model, leaf('a'));
});

test('normalize merges a same-direction child into its parent', () => {
  const model = dock.normalize(split('row', [split('row', [leaf('a'), leaf('b')]), leaf('c')]));
  assert.equal(splitNode(model).children.length, 3);
  assertWellFormed(model);
});

test('normalize leaves a cross-direction child nested', () => {
  const model = dock.normalize(split('row', [split('col', [leaf('a'), leaf('b')]), leaf('c')]));
  assert.equal(splitNode(model).children.length, 2);
  assert.equal(splitNode(splitNode(model).children[0]).dir, 'col');
});

test('normalize repairs sizes that disagree with children', () => {
  // Reachable from a stored layout, and from any future caller that builds a split by
  // hand. An undefined size would otherwise turn every later fraction into NaN.
  const model = dock.normalize({
    type: 'split',
    dir: 'row',
    children: [leaf('a'), leaf('b'), leaf('c')],
    sizes: [0.5],
  });
  assert.equal(splitNode(model).sizes.length, 3);
  assert.ok(splitNode(model).sizes.every(Number.isFinite));
  assertWellFormed(model);
});

test('normalize rejects negative, zero and non-numeric sizes', () => {
  for (const sizes of [
    [-1, 2],
    [0, 1],
    ['a', 'b'],
    [NaN, 1],
    [Infinity, 1],
  ]) {
    const model = dock.normalize({
      type: 'split',
      dir: 'row',
      children: [leaf('a'), leaf('b')],
      // @ts-expect-error Exercise malformed input at the runtime boundary.
      sizes,
    });
    assertWellFormed(model, `sizes ${JSON.stringify(sizes)}`);
  }
});

test('normalize returns null for a tree with no panes', () => {
  assert.equal(dock.normalize(split('row', [])), null);
  assert.equal(dock.normalize(leaf('')), null);
  assert.equal(dock.normalize(null), null);
});

test('normalize refuses a tree deeper than the guard', () => {
  // Only reachable from a hand-edited stored payload. Recursing into it overflows the
  // stack, which takes the window down instead of falling back to the default layout.
  let node: dock.DockNode = leaf('a');
  for (let i = 0; i < 60; i += 1) node = split('col', [node, leaf(`p${i}`)]);
  assert.equal(dock.normalize(node), null);
});

// ---------------------------------------------------------------- resize

test('resize writes fractions that always sum to one', () => {
  const start = split('row', [leaf('a'), leaf('b')]);
  const model = dock.resize(start, [], [300, 100]);
  assert.ok(Math.abs(present(splitNode(model).sizes[0]) - 0.75) < 1e-9);
  assert.ok(Math.abs(present(splitNode(model).sizes[1]) - 0.25) < 1e-9);
});

test('resize reaches a nested split by path', () => {
  const start = split('row', [split('col', [leaf('a'), leaf('b')]), leaf('c')]);
  const model = dock.resize(start, [0], [1, 3]);
  assert.ok(Math.abs(present(splitNode(splitNode(model).children[0]).sizes[0]) - 0.25) < 1e-9);
  assert.equal(leafNode(splitNode(model).children[1]).pane, 'c', 'the sibling must be untouched');
});

test('resize rejects a size list that does not match the children', () => {
  const start = split('row', [leaf('a'), leaf('b')]);
  assert.equal(dock.resize(start, [], [1, 2, 3]), start);
  assert.equal(dock.resize(start, [], [1]), start);
});

test('resize rejects degenerate values rather than hiding a pane', () => {
  const start = split('row', [leaf('a'), leaf('b')]);
  assert.equal(dock.resize(start, [], [0, 1]), start);
  assert.equal(dock.resize(start, [], [-1, 2]), start);
  assert.equal(dock.resize(start, [], [NaN, 1]), start);
});

test('resize on a leaf or a bad path changes nothing', () => {
  const start = split('row', [leaf('a'), leaf('b')]);
  assert.equal(dock.resize(start, [0], [1, 1]), start);
  assert.equal(dock.resize(start, [7], [1, 1]), start);
});

// ---------------------------------------------------------------- find / paths

test('findPath locates a pane and nodeAt returns it', () => {
  const model = split('row', [split('col', [leaf('a'), leaf('b')]), leaf('c')]);
  assert.deepEqual(dock.findPath(model, 'b'), [0, 1]);
  assert.equal(leafNode(dock.nodeAt(model, [0, 1])).pane, 'b');
  assert.equal(dock.findPath(model, 'nope'), null);
});

test('nodeAt refuses a path that runs off the tree', () => {
  const model = split('row', [leaf('a'), leaf('b')]);
  assert.equal(dock.nodeAt(model, [5]), null);
  assert.equal(dock.nodeAt(model, [0, 0]), null);
});

// ---------------------------------------------------------------- persistence

test('a layout survives a round trip', () => {
  const start = dock.defaultLayout(['viewport:0', 'viewport:1']);
  const known = new Set(dock.panes(start));
  const back = dock.deserialize(JSON.parse(JSON.stringify(dock.serialize(start))), known);
  assert.deepEqual(dock.panes(back), dock.panes(start));
  assertWellFormed(back);
});

test('panes the session does not have are dropped and the tree closes around them', () => {
  // A stored layout can reference panes that are not open in the new session.
  // Drop those identities without reserving resources for them.
  const stored = dock.defaultLayout(['viewport:0', 'viewport:1', 'viewport:2']);
  const back = dock.deserialize(stored, new Set(['viewport:0', 'stage', 'property', 'content']));
  assert.deepEqual(dock.panes(back).sort(), ['content', 'property', 'stage', 'viewport:0']);
  assertWellFormed(back);
});

test('deserialize rejects a payload with nothing recognisable left', () => {
  const stored = dock.defaultLayout(['viewport:9']);
  assert.equal(dock.deserialize(stored, new Set(['nothing-matches'])), null);
});

test('deserialize rejects malformed nodes rather than rendering them', () => {
  const known = new Set(['a', 'b']);
  assert.equal(dock.deserialize(null, known), null);
  assert.equal(dock.deserialize('a string', known), null);
  assert.equal(dock.deserialize({ type: 'nonsense' }, known), null);
  assert.equal(dock.deserialize({ type: 'split', children: 'not an array' }, known), null);
  assert.equal(dock.deserialize({ type: 'split', dir: 'diagonal', children: [] }, known), null);
  assert.equal(dock.deserialize({ type: 'leaf', pane: 42 }, known), null);
});

test('deserialize refuses a tree deeper than the guard', () => {
  let node: unknown = { type: 'leaf', pane: 'a' };
  for (let i = 0; i < 60; i += 1) {
    node = { type: 'split', dir: 'col', children: [node, { type: 'leaf', pane: 'a' }] };
  }
  assert.equal(dock.deserialize(node, new Set(['a'])), null);
});

test('deserialize repairs sizes rather than discarding the layout', () => {
  const back = dock.deserialize(
    {
      type: 'split',
      dir: 'row',
      children: [
        { type: 'leaf', pane: 'a' },
        { type: 'leaf', pane: 'b' },
      ],
      sizes: [0, -3],
    },
    new Set(['a', 'b']),
  );
  assertWellFormed(back);
  assert.deepEqual(dock.panes(back), ['a', 'b']);
});

test('a restored layout that lost a pane gets it back', () => {
  // The counterpart to dropping unknowns: a layout stored before the content browser
  // existed restores without it, and the pane would have no home and no way to get one.
  const stored = split('row', [leaf('stage'), leaf('viewport:0')]);
  const model = dock.ensure(stored, ['stage', 'viewport:0', 'content']);
  assert.ok(dock.findPath(model, 'content'), 'content should have been added');
  assert.deepEqual(dock.panes(model).sort(), ['content', 'stage', 'viewport:0']);
  assertWellFormed(model);
});

test('ensure leaves a layout that already has everything alone', () => {
  const stored = split('row', [leaf('a'), leaf('b')]);
  assert.equal(dock.ensure(stored, ['a', 'b']), stored);
});

test('ensure builds a layout from nothing', () => {
  const model = dock.ensure(null, ['a', 'b']);
  assert.deepEqual(dock.panes(model).sort(), ['a', 'b']);
  assertWellFormed(model);
});

// ---------------------------------------------------------------- default

test('the default layout is the arrangement the app has always had', () => {
  const model = dock.defaultLayout(['viewport:0', 'viewport:1']);
  assert.deepEqual(dock.panes(model), ['viewport:0', 'viewport:1', 'content', 'stage', 'property']);
  assertWellFormed(model);
});

test('the default layout copes with a single viewport', () => {
  const model = dock.defaultLayout(['viewport:0']);
  assert.deepEqual(dock.panes(model), ['viewport:0', 'content', 'stage', 'property']);
  assertWellFormed(model);
});

test('the default layout copes with no viewports at all', () => {
  assertWellFormed(dock.defaultLayout([]));
});

// ---------------------------------------------------------------- immutability

test('operations do not mutate the tree they are given', () => {
  // The reconciler diffs against the previous tree to decide what to move. An in-place
  // edit makes the two identical and it concludes nothing changed.
  const start = split('row', [split('col', [leaf('a'), leaf('b')]), leaf('c')]);
  const before = JSON.stringify(start);
  dock.dock(start, 'a', 'c', 'right');
  dock.close(start, 'b');
  dock.resize(start, [0], [1, 4]);
  dock.normalize(start);
  assert.equal(JSON.stringify(start), before, 'the input tree was modified');
});

// ---------------------------------------------------------------- share

test('a drop takes half by default', () => {
  const model = dock.dock(split('col', [leaf('a'), leaf('b')]), 'b', 'a', 'right');
  assert.ok(Math.abs(present(splitNode(model).sizes[0]) - 0.5) < 1e-9);
});

test('share gives the moved pane the fraction the caller asked for', () => {
  // The app places panes itself as well as the user dropping them, and a considered
  // default is not the same thing as an absence of information: the first viewport goes
  // above the content browser in the proportion the fixed layout used, not at half.
  const model = dock.dock(leaf('content'), 'viewport:0', 'content', 'top', 0.73);
  assert.ok(Math.abs(present(splitNode(model).sizes[0]) - 0.73) < 1e-9, `got ${splitNode(model).sizes[0]}`);
  assert.ok(Math.abs(present(splitNode(model).sizes[1]) - 0.27) < 1e-9);
  assertWellFormed(model);
});

test('share applies to the moved pane whichever side it lands on', () => {
  const after = dock.dock(leaf('a'), 'b', 'a', 'bottom', 0.25);
  assert.ok(Math.abs(present(splitNode(after).sizes[1]) - 0.25) < 1e-9, 'moved pane is second when after');
  const before = dock.dock(leaf('a'), 'b', 'a', 'top', 0.25);
  assert.ok(Math.abs(present(splitNode(before).sizes[0]) - 0.25) < 1e-9, 'moved pane is first when before');
});

test('a degenerate share falls back to half rather than collapsing a pane', () => {
  // A zero-width pane has no splitter to grab, so it cannot be dragged back open.
  for (const share of [0, 1, -0.5, 2, NaN, Infinity, undefined]) {
    const model = dock.dock(leaf('a'), 'b', 'a', 'right', share);
    assert.ok(
      Math.abs(present(splitNode(model).sizes[0]) - 0.5) < 1e-9,
      `share ${share} produced ${splitNode(model).sizes[0]}`,
    );
  }
});

// ---------------------------------------------------------------- drop geometry

const RECT = { left: 100, top: 50, width: 400, height: 200 };

test('a drop near an edge picks that edge', () => {
  assert.equal(dock.edgeAt(RECT, 110, 150), 'left');
  assert.equal(dock.edgeAt(RECT, 490, 150), 'right');
  assert.equal(dock.edgeAt(RECT, 300, 60), 'top');
  assert.equal(dock.edgeAt(RECT, 300, 240), 'bottom');
});

test('edges are judged in fractions of the box, not pixels', () => {
  // 40px into a 400px-wide box is 10% across; 40px into its 200px height is 20% down. The
  // horizontal edge is therefore nearer, and a pixel comparison would have called it a tie
  // -- which is how a tall narrow pane ends up feeling different from a short wide one.
  assert.equal(dock.edgeAt(RECT, 140, 90), 'left');
});

test('a point outside the box is not a drop', () => {
  // The pointer can leave between the hit-test and this read. Clamping would pick an edge
  // for a drop that is not over the pane at all.
  assert.equal(dock.edgeAt(RECT, 50, 150), null);
  assert.equal(dock.edgeAt(RECT, 300, 500), null);
});

test('a degenerate rect is not a drop', () => {
  assert.equal(dock.edgeAt({ left: 0, top: 0, width: 0, height: 10 }, 0, 5), null);
  assert.equal(dock.edgeAt(null, 0, 0), null);
});

test('without a centre every point chooses an edge', () => {
  // What a layout with no tabs wants: the exact middle still docks somewhere.
  assert.ok(['left', 'right', 'top', 'bottom'].includes(present(dock.edgeAt(RECT, 300, 150))));
});

test('with a centre the middle means stack, not split', () => {
  assert.equal(dock.edgeAt(RECT, 300, 150, 0.5), 'centre');
  // ...and the edges still resolve.
  assert.equal(dock.edgeAt(RECT, 110, 150, 0.5), 'left');
  assert.equal(dock.edgeAt(RECT, 300, 60, 0.5), 'top');
});

test('the centre region is measured from the middle outwards', () => {
  // centre 0.5 means the middle half of the box in each axis: 25% from any edge.
  assert.equal(dock.edgeAt(RECT, 100 + 400 * 0.24, 150, 0.5), 'left');
  assert.equal(dock.edgeAt(RECT, 100 + 400 * 0.26, 150, 0.5), 'centre');
});

// ---------------------------------------------------------------- placements

test('a placement names the neighbour a pane sits beside', () => {
  const model = split('row', [leaf('a'), leaf('b')], [0.7, 0.3]);
  const where = dock.placements(model);
  assert.deepEqual(where.get('b'), { sibling: 'a', edge: 'right', share: 0.3 });
});

test('the first child is placed against the one after it, with the edge flipped', () => {
  const where = dock.placements(split('col', [leaf('a'), leaf('b')], [0.4, 0.6]));
  assert.deepEqual(where.get('a'), { sibling: 'b', edge: 'top', share: 0.4 });
});

test('placements reach every pane in a nested tree', () => {
  const model = split('row', [split('col', [leaf('a'), leaf('b')]), leaf('c')]);
  const where = dock.placements(model);
  assert.deepEqual([...where.keys()].sort(), ['a', 'b', 'c']);
  assert.equal(present(where.get('b')).sibling, 'a');
  assert.equal(present(where.get('b')).edge, 'bottom');
});

test('a pane beside a GROUP is named against that group first pane', () => {
  // Approximate by construction -- the group may since have been rearranged -- but it
  // restores the pane to the right region, which is what a user recognises.
  const model = split('row', [split('col', [leaf('a'), leaf('b')]), leaf('c')]);
  assert.equal(present(dock.placements(model).get('c')).sibling, 'a');
});

test('a lone leaf has no placement to record', () => {
  assert.equal(dock.placements(leaf('a')).size, 0);
  assert.equal(dock.placements(null).size, 0);
});

test('a placement round-trips through dock', () => {
  // The property that makes restoring work: reading a placement out of a tree and docking
  // by it puts the pane back where it was.
  const original = split('row', [leaf('viewport:0'), leaf('stage')], [0.8, 0.2]);
  const where = dock.placements(original).get('viewport:0');
  const rebuilt = dock.dock(
    leaf('stage'),
    'viewport:0',
    present(where).sibling,
    present(where).edge,
    present(where).share,
  );
  assert.deepEqual(dock.panes(rebuilt), dock.panes(original));
  assert.ok(Math.abs(present(splitNode(rebuilt).sizes[0]) - 0.8) < 1e-9);
});

// ---------------------------------------------------------------- tabs

test('dropping on the centre stacks rather than splits', () => {
  const model = dock.dock(split('row', [leaf('a'), leaf('b')]), 'a', 'b', 'centre');
  assert.ok(dock.isTabs(model), 'the pair should have become one group');
  assert.deepEqual(model.panes, ['b', 'a']);
  assertWellFormed(model);
});

test('the pane you just dropped is the one showing', () => {
  const model = dock.dock(split('row', [leaf('a'), leaf('b')]), 'a', 'b', 'centre');
  assert.equal(tabsNode(model).panes[tabsNode(model).active], 'a');
});

test('stacking onto an existing group adds to it', () => {
  let model: dock.DockTree = split('row', [leaf('a'), leaf('b'), leaf('c')]);
  model = dock.dock(model, 'a', 'b', 'centre');
  model = dock.dock(model, 'c', 'b', 'centre');
  assert.ok(dock.isTabs(model));
  assert.deepEqual(model.panes.sort(), ['a', 'b', 'c']);
});

test('a group of one is a leaf, not a tab strip with one tab', () => {
  assert.deepEqual(dock.normalize(dock.tabs(['a'])), leaf('a'));
});

test('a group cannot hold the same pane twice', () => {
  // Two tabs for one element would give the reconciler two homes for it.
  assert.deepEqual(tabsNode(dock.normalize(dock.tabs(['a', 'b', 'a']))).panes, ['a', 'b']);
});

test('an out-of-range active index is clamped, not rendered', () => {
  // Reachable from a stored layout and from closing the last tab. Out of range shows a
  // tab strip over an empty body.
  assert.equal(dock.tabs(['a', 'b'], 9).active, 1);
  assert.equal(dock.tabs(['a', 'b'], -3).active, 0);
  // @ts-expect-error Exercise a malformed stored active index.
  assert.equal(dock.tabs(['a', 'b'], null).active, 0);
});

test('closing a tab reveals its neighbour rather than reshuffling', () => {
  const group = dock.tabs(['a', 'b', 'c'], 2);
  const after = dock.close(group, 'a');
  assert.deepEqual(tabsNode(after).panes, ['b', 'c']);
  assert.equal(tabsNode(after).panes[tabsNode(after).active], 'c', 'the shown tab should still be shown');
});

test('closing the last two tabs collapses the group to a leaf then to null', () => {
  const group = dock.tabs(['a', 'b']);
  const one = dock.close(group, 'a');
  assert.ok(dock.isLeaf(one));
  assert.equal(dock.close(one, 'b'), null);
});

test('only the active tab counts as visible', () => {
  // The reason tabs are not free: a hidden viewport is still open, still bound, and still
  // costing the host a render for a picture nobody can see.
  const model = split('row', [dock.tabs(['a', 'b'], 0), leaf('c')]);
  assert.deepEqual(dock.panes(model), ['a', 'b', 'c']);
  assert.deepEqual(dock.visiblePanes(model), ['a', 'c']);
});

test('setActive shows a tab and leaves untabbed panes alone', () => {
  const model = split('row', [dock.tabs(['a', 'b'], 0), leaf('c')]);
  const shown = dock.setActive(model, 'b');
  assert.deepEqual(dock.visiblePanes(shown), ['b', 'c']);
  assert.equal(dock.setActive(model, 'c'), model, 'an untabbed pane is not a no-op error');
  assert.equal(dock.setActive(model, 'nope'), model);
});

test('findPath on a tabbed pane returns the group box', () => {
  const model = split('row', [dock.tabs(['a', 'b']), leaf('c')]);
  assert.deepEqual(dock.findPath(model, 'b'), [0]);
  assert.ok(dock.isTabs(dock.nodeAt(model, [0])));
});

test('a pane can be dragged back out of a group', () => {
  const model = dock.dock(dock.tabs(['a', 'b', 'c'], 1), 'b', 'a', 'right');
  assert.deepEqual(dock.panes(model).sort(), ['a', 'b', 'c']);
  // Two boxes now: the pane that left, and the group it came from showing one of the two
  // it kept. Which one is the reveal-the-neighbour rule, covered separately.
  const visible = dock.visiblePanes(model);
  assert.equal(visible.length, 2);
  assert.ok(visible.includes('b'), 'the pane dragged out must be showing');
  assertWellFormed(model);
});

test('a group survives a round trip and keeps the tab that was showing', () => {
  const model = split('row', [dock.tabs(['stage', 'property'], 1), leaf('content')]);
  const back = dock.deserialize(JSON.parse(JSON.stringify(model)), new Set(['stage', 'property', 'content']));
  assert.deepEqual(dock.visiblePanes(back), ['property', 'content']);
});

test('a restored group remaps the active tab around panes it lost', () => {
  // Dropping a pane the session does not have shifts every tab after it; a carried-over
  // index would show the wrong one.
  const model = dock.tabs(['gone', 'stage', 'property'], 2);
  const back = dock.deserialize(model, new Set(['stage', 'property']));
  assert.deepEqual(tabsNode(back).panes, ['stage', 'property']);
  assert.equal(tabsNode(back).panes[tabsNode(back).active], 'property');
});

test('a tabbed pane remembers its group, not a side of it', () => {
  const model = split('row', [dock.tabs(['stage', 'viewport:0']), leaf('content')]);
  const where = dock.placements(model);
  assert.deepEqual(where.get('viewport:0'), { sibling: 'stage', edge: 'centre', share: 0.5 });
});

test('stacking onto a missing or identical target changes nothing', () => {
  // The drag layer calls dock() on every release, including the ones over nothing.
  const start = split('row', [leaf('a'), leaf('b')]);
  assert.equal(dock.dock(start, 'a', 'nope', 'centre'), start);
  assert.equal(dock.dock(start, 'a', 'a', 'centre'), start);
  assert.equal(dock.dock(start, 'a', null, 'centre'), start);
  const alone = leaf('a');
  assert.equal(dock.dock(alone, 'a', 'a', 'centre'), alone);
});

// ---------------------------------------------------------------- malformed nodes

test('reading a malformed node returns nothing rather than throwing', () => {
  // These reach the model BEFORE deserialize can reject them: dock.js reads the stored
  // payload's placements to learn where viewports sat, and does that on raw JSON. A
  // stored `{}` threw from panes() during module evaluation, which took the whole of
  // app.js with it -- no dock, no panes, no host connection -- and because the value
  // persists, every relaunch died the same way.
  for (const bad of [
    {},
    { type: 'split', dir: 'row' },
    { type: 'split', dir: 'row', children: 'not an array' },
    { type: 'tabs' },
    { type: 'tabs', panes: 'not an array' },
    { type: 'nonsense' },
  ]) {
    const label = JSON.stringify(bad);
    // @ts-expect-error Exercise malformed input at the runtime boundary.
    assert.doesNotThrow(() => dock.panes(bad), `panes(${label})`);
    // @ts-expect-error Exercise malformed input at the runtime boundary.
    assert.doesNotThrow(() => dock.visiblePanes(bad), `visiblePanes(${label})`);
    // @ts-expect-error Exercise malformed input at the runtime boundary.
    assert.doesNotThrow(() => dock.findPath(bad, 'a'), `findPath(${label})`);
    // @ts-expect-error Exercise malformed input at the runtime boundary.
    assert.doesNotThrow(() => dock.placements(bad), `placements(${label})`);
    // @ts-expect-error Exercise malformed input at the runtime boundary.
    assert.deepEqual(dock.panes(bad), [], `panes(${label}) should be empty`);
  }
});

test('a malformed node nested inside a good tree does not poison it', () => {
  // How it actually arrives: a hand-edited or half-written payload with one bad branch.
  const tree = {
    type: 'split',
    dir: 'row',
    sizes: [0.5, 0.5],
    children: [
      { type: 'leaf', pane: 'stage' },
      { type: 'split', dir: 'col' },
    ],
  };
  // @ts-expect-error Exercise malformed input at the runtime boundary.
  assert.deepEqual(dock.panes(tree), ['stage']);
  // @ts-expect-error Exercise malformed input at the runtime boundary.
  assert.deepEqual(dock.visiblePanes(tree), ['stage']);
  assert.deepEqual(dock.deserialize(tree, new Set(['stage'])), leaf('stage'));
});
