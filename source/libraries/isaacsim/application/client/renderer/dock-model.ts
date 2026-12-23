// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
export type Direction = 'row' | 'col';
export type DockEdge = 'left' | 'right' | 'top' | 'bottom' | 'centre';
export interface Leaf {
  type: 'leaf';
  pane: string;
}
export interface Tabs {
  type: 'tabs';
  panes: string[];
  active: number;
}
export interface Split {
  type: 'split';
  dir: Direction;
  children: DockNode[];
  sizes: number[];
}
export type DockNode = Leaf | Tabs | Split;
export type DockTree = DockNode | null;
export interface Placement {
  sibling: string;
  edge: DockEdge;
  share: number;
}
interface KnownPanes {
  has(key: string): boolean;
}

//
// The dock layout, as a tree of splits over pane ids.
//
// No DOM, no imports, no side effects -- deliberately. This app has 41 unit suites and no
// DOM harness, and the plan of record is not to write one, so the only code here that can
// be tested is code that does not touch a document. Every DECISION therefore lives in this
// file, and the reconciler that renders it is left with nothing to decide.
//
// A pane is a string id: 'stage', 'property', 'content', or 'viewport:<slot>'. Viewports
// are ordinary panes -- that is the point of the model. A viewport docks exactly like the
// stage tree does, because nothing here knows which is which.
//
// Every operation returns a NEW tree. Sharing untouched subtrees is fine; mutating one is
// not, because the reconciler diffs against the previous tree to decide what to move.

//: Sizes are fractions of the parent, not pixels. A stored layout outlives the window it
//: was made in -- restored on a smaller monitor, pixel sizes would put panes off-screen,
//: and the sum would no longer match the space available.
const EQUAL = (count: number) => Array.from({ length: count }, () => 1 / count);

//: Refuse a tree deeper than this rather than recursing into it. Reached only by a stored
//: payload that was hand-edited or corrupted -- the UI cannot build one, since every dock
//: normalizes -- but a deep enough tree would overflow the stack during parse, which takes
//: the window down instead of falling back to the default layout.
const MAX_DEPTH = 32;

//: A pane may sit at either end of a split, and which end is what the four edges mean.
const EDGES: Record<Exclude<DockEdge, 'centre'>, { dir: Direction; before: boolean }> = {
  left: { dir: 'row', before: true },
  right: { dir: 'row', before: false },
  top: { dir: 'col', before: true },
  bottom: { dir: 'col', before: false },
};

export function leaf(pane: string): Leaf {
  return { type: 'leaf', pane };
}

/**
 * Several panes sharing one box, one of them showing.
 *
 * A leaf is the one-pane case and stays a leaf: normalize collapses a group of one rather
 * than leaving a tab strip with a single tab on it, which is a control that can do nothing.
 */
export function tabs(panes: string[], active = 0): Tabs {
  return { type: 'tabs', panes, active: clampActive(panes, active) };
}

//: An active index that is out of range shows nothing at all -- a box with a tab strip and
//: an empty body. Reachable from a stored layout, and from closing the last tab.
function clampActive(list: readonly unknown[], active: number) {
  if (!Array.isArray(list) || list.length === 0) return 0;
  const index = Number.isInteger(active) ? active : 0;
  return Math.min(Math.max(index, 0), list.length - 1);
}

export function split(dir: Direction, children: DockNode[], sizes: number[] | null = null): Split {
  return {
    type: 'split',
    dir,
    children,
    sizes: sizes && sizes.length === children.length ? sizes : EQUAL(children.length),
  };
}

export const isLeaf = (node: DockTree | undefined): node is Leaf => node?.type === 'leaf';
export const isSplit = (node: DockTree | undefined): node is Split => node?.type === 'split';
export const isTabs = (node: DockTree | undefined): node is Tabs => node?.type === 'tabs';

/** The panes a node holds directly: one for a leaf, several for a tab group. */
export function groupPanes(node: DockTree) {
  if (isLeaf(node)) return [node.pane];
  if (isTabs(node)) return node.panes;
  return [];
}

/**
 * The fraction child `index` occupies.
 *
 * Defaulted rather than trusted: `sizes` can disagree with `children` after a subtree is
 * spliced in, and a missing entry must read as an equal share rather than as `undefined`,
 * which would poison every later arithmetic step into NaN.
 */
function sizeAt(node: Split, index: number) {
  const value = node.sizes?.[index];
  return typeof value === 'number' && Number.isFinite(value) && value > 0 ? value : 1 / node.children.length;
}

/** Scale a list of fractions to sum to 1, falling back to equal shares. */
function rescale(sizes: number[]) {
  const total = sizes.reduce((sum, value) => sum + value, 0);
  if (!Number.isFinite(total) || total <= 0) return EQUAL(sizes.length);
  return sizes.map((value) => value / total);
}

/** Every pane id in the tree, left to right, top to bottom. */
export function panes(node: DockTree): string[] {
  if (!node) return [];
  if (isLeaf(node)) return [node.pane];
  //: Defensive about SHAPE, not just about type, because this is the first thing a stored
  //: layout meets -- dock.ts reads the placements out of a payload before deserialize has
  //: had a chance to reject it. A stored `{}` is an object of no recognised kind, and
  //: reaching for .children on it threw during module evaluation: no dock, no panes, no
  //: host connection, and the value persists, so every relaunch died the same way.
  if (isTabs(node)) return Array.isArray(node.panes) ? [...node.panes] : [];
  return Array.isArray(node.children) ? node.children.flatMap(panes) : [];
}

/**
 * The panes actually on screen -- every pane except the tabs hidden behind another.
 *
 * The reason tabs are not free: a hidden viewport is still open, still bound and still
 * costing the host a render and the network a stream, for a picture nobody can see.
 */
export function visiblePanes(node: DockTree): string[] {
  if (!node) return [];
  if (isLeaf(node)) return [node.pane];
  if (isTabs(node)) {
    if (!Array.isArray(node.panes) || node.panes.length === 0) return [];
    return [node.panes[clampActive(node.panes, node.active)]!];
  }
  return Array.isArray(node.children) ? node.children.flatMap(visiblePanes) : [];
}

/** Indices from the root to `paneId`, or null when it is not present. */
export function findPath(node: DockTree, paneId: string): number[] | null {
  if (!node) return null;
  if (isLeaf(node)) return node.pane === paneId ? [] : null;
  //: A tab is not a child node, so the path stops at the GROUP. Every caller wants the
  //: box the pane is drawn in, which for a tabbed pane is the group, not the tab.
  if (isTabs(node)) return node.panes?.includes(paneId) ? [] : null;
  if (!Array.isArray(node.children)) return null;
  for (let index = 0; index < node.children.length; index += 1) {
    const rest = findPath(node.children[index]!, paneId);
    if (rest) return [index, ...rest];
  }
  return null;
}

/** The node at `path`, or null when the path does not resolve. */
export function nodeAt(node: DockTree, path: readonly number[]): DockTree {
  let current = node;
  for (const index of path) {
    if (!isSplit(current)) return null;
    current = current.children[index] ?? null;
    if (!current) return null;
  }
  return current ?? null;
}

/** A copy of `node` with the subtree at `path` replaced. */
function replaceAt(node: DockTree, path: readonly number[], next: DockNode): DockNode {
  if (path.length === 0) return next;
  const [index, ...rest] = path;
  if (!isSplit(node) || index === undefined || !node.children[index]) throw new Error('Invalid dock path');
  const children = node.children.slice();
  children[index] = replaceAt(children[index]!, rest, next);
  return { ...node, children };
}

/**
 * Collapse a tree to its simplest equivalent form.
 *
 * Three rules, applied bottom-up:
 *
 *   - an empty split disappears;
 *   - a split with one child IS that child, and its own sizes are discarded;
 *   - a child split sharing its parent's direction is spliced into the parent, its sizes
 *     scaled by the share it occupied.
 *
 * The third is what keeps repeated docking from building a staircase. Docking C right of A
 * inside `row [A, B]` produces `row [row [A, C], B]`; without the splice, docking D right
 * of C nests again, and after a few moves the splitters no longer line up with anything
 * the user can see. Scaling by the parent's share is what makes the splice invisible --
 * the panes keep the widths they had.
 *
 * Returns null for a tree with no panes left in it, which is a real outcome: closing the
 * last pane has to be representable, and the caller decides whether to allow it.
 */
export function normalize(node: DockTree): DockTree {
  try {
    return normalizeAt(node, 0);
  } catch (error) {
    //: Depth is rejected for the WHOLE tree, not pruned at the point it is exceeded.
    //: Pruning would return a shallower tree that silently lost every pane below the
    //: cut, which reads to the caller as a valid layout and to the user as panes that
    //: vanished. Null sends them to the default layout with everything present.
    if (error instanceof RangeError) return null;
    throw error;
  }
}

function normalizeAt(node: DockTree, depth: number): DockTree {
  if (depth > MAX_DEPTH) throw new RangeError('dock tree too deep');
  if (!node) return null;
  if (isLeaf(node)) return node.pane ? node : null;
  if (isTabs(node)) {
    //: Duplicates within one group would give the reconciler two tabs for one element.
    const kept = [...new Set((node.panes ?? []).filter(Boolean))];
    if (kept.length === 0) return null;
    //: A group of one IS a leaf. Leaving it as a group renders a tab strip with a single
    //: tab, which is a control that cannot do anything.
    if (kept.length === 1) return leaf(kept[0]!);
    return { type: 'tabs', panes: kept, active: clampActive(kept, node.active) };
  }
  if (!isSplit(node) || !Array.isArray(node.children)) return null;

  const children: DockNode[] = [];
  const sizes: number[] = [];
  node.children.forEach((child, index) => {
    const clean = normalizeAt(child, depth + 1);
    if (!clean) return;
    const share = sizeAt(node, index);
    if (isSplit(clean) && clean.dir === node.dir) {
      clean.children.forEach((grandchild, inner) => {
        children.push(grandchild);
        sizes.push(share * sizeAt(clean, inner));
      });
    } else {
      children.push(clean);
      sizes.push(share);
    }
  });

  if (children.length === 0) return null;
  if (children.length === 1) return children[0]!;
  return { type: 'split', dir: node.dir, children, sizes: rescale(sizes) };
}

/** Drop `paneId` wherever it appears, leaving the tree unnormalized. */
function drop(node: DockTree, paneId: string): DockTree {
  if (!node) return null;
  if (isLeaf(node)) return node.pane === paneId ? null : node;
  if (isTabs(node)) {
    if (!node.panes.includes(paneId)) return node;
    const kept = node.panes.filter((pane) => pane !== paneId);
    //: Keep showing whatever the removed tab was hiding rather than snapping to the
    //: first: closing a tab should reveal its neighbour, not reshuffle the group.
    const was = node.panes.indexOf(paneId);
    return kept.length
      ? { type: 'tabs', panes: kept, active: clampActive(kept, node.active > was ? node.active - 1 : node.active) }
      : null;
  }
  const children: DockNode[] = [];
  const sizes: number[] = [];
  node.children.forEach((child, index) => {
    const kept = drop(child, paneId);
    if (!kept) return;
    children.push(kept);
    //: The removed pane's share is not redistributed here. `rescale` gives it to the
    //: survivors in proportion, which keeps their relative widths -- handing it all to
    //: one neighbour instead would make closing a pane shuffle the whole row.
    sizes.push(sizeAt(node, index));
  });
  if (children.length === 0) return null;
  return { type: 'split', dir: node.dir, children, sizes: rescale(sizes) };
}

/**
 * Remove `paneId` from the layout.
 *
 * Returns null when it was the only pane. That is not an error -- the caller knows whether
 * an empty layout is allowed, and for viewports it is not: `viewports.ts` already refuses
 * to close the last one.
 */
export function close(node: DockTree, paneId: string) {
  return normalize(drop(node, paneId));
}

/**
 * Move `paneId` to `edge` of `targetId`, or of the whole layout when `targetId` is null.
 *
 * Move, not copy: the pane is removed from wherever it was first, so a tree can never hold
 * the same pane twice. A duplicated pane id would give the reconciler two homes for one
 * element and the second would silently win.
 *
 * Returns the tree unchanged for every no-op -- dropping a pane on itself, naming a target
 * that is not present, an unknown edge. The drag layer calls this on every drop, including
 * the ones the user aborted by releasing over nothing.
 *
 * `share` is the fraction the MOVED pane takes of the space it lands in. Half is right for
 * a drop, which is the only thing a user can express by aiming at an edge -- but not for
 * the app placing a pane itself, where the proportion is a considered default rather than
 * an absence of information.
 */
export function dock(node: DockTree, paneId: string, targetId: string | null, edge: DockEdge, share = 0.5): DockTree {
  //: Stacking is a different operation from splitting and shares only its entry point,
  //: because that is how the drag layer reports a drop: one target, one edge, and the
  //: middle of a pane means "put it with this one" rather than "put it beside this one".
  if (edge === 'centre') return stack(node, paneId, targetId);
  const rule = EDGES[edge];
  if (!node || !paneId || !rule) return node;
  //: Out-of-range shares fall back to half rather than producing a pane of zero width,
  //: which cannot be dragged back open because there is no splitter to grab.
  const taken = Number.isFinite(share) && share > 0 && share < 1 ? share : 0.5;
  if (paneId === targetId) return node;

  const without = normalize(drop(node, paneId));
  //: The pane being moved was the only one there was, so there is nothing to dock it
  //: against. Leaving the tree alone keeps it on screen.
  if (!without) return node;

  const moved = leaf(paneId);
  const pair = (existing: DockNode) =>
    split(
      rule.dir,
      rule.before ? [moved, existing] : [existing, moved],
      rule.before ? [taken, 1 - taken] : [1 - taken, taken],
    );

  if (targetId === null || targetId === undefined) return normalize(pair(without));

  const path = findPath(without, targetId);
  if (!path) return node;
  return normalize(replaceAt(without, path, pair(nodeAt(without, path)!)));
}

/**
 * Move `paneId` into the tab group holding `targetId`.
 *
 * The target may be a lone pane, which becomes a group of two, or an existing group, which
 * gains one. Either way the moved pane is the one shown: a drop the user just made should
 * be what they see.
 */
function stack(node: DockTree, paneId: string, targetId: string | null): DockTree {
  if (!node || !paneId || !targetId || paneId === targetId) return node;
  const without = normalize(drop(node, paneId));
  if (!without) return node;
  const path = findPath(without, targetId);
  if (!path) return node;
  const target = nodeAt(without, path);
  const merged = [...groupPanes(target), paneId];
  return normalize(replaceAt(without, path, tabs(merged, merged.length - 1)));
}

/**
 * Show `paneId` in whichever group holds it.
 *
 * Returns the tree unchanged when the pane is not tabbed, which is most of them -- the
 * caller does not have to know whether a pane is in a group before asking.
 */
export function setActive(node: DockTree, paneId: string): DockTree {
  const path = findPath(node, paneId);
  if (!path) return node;
  const target = nodeAt(node, path);
  if (!isTabs(target)) return node;
  const index = target.panes.indexOf(paneId);
  if (index < 0 || index === target.active) return node;
  return replaceAt(node, path, { ...target, active: index });
}

/**
 * Set the fractions of the split at `path`.
 *
 * Rescaled rather than trusted: a drag computes them from pixel positions, and rounding
 * across three or more children otherwise accumulates until the last pane is a sliver.
 */
export function resize(node: DockTree, path: readonly number[], sizes: number[]): DockTree {
  const target = nodeAt(node, path);
  if (!isSplit(target) || sizes.length !== target.children.length) return node;
  if (sizes.some((value) => !Number.isFinite(value) || value <= 0)) return node;
  return replaceAt(node, path, { ...target, sizes: rescale(sizes) });
}

/** The tree as plain JSON. It already is one; this is the name the intent is written in. */
export function serialize(node: DockTree) {
  return node;
}

/**
 * Rebuild a tree from a stored value, keeping only panes in `known`.
 *
 * `known` is required, and is the whole reason this is not just `parse`. Panes come and go
 * between releases and viewport slots are allocated lazily, so a stored layout routinely
 * names panes that do not exist in this session -- `viewport:3` from a run that had four
 * views open, restored into one that has two. Those leaves are dropped and the tree
 * normalized around the hole rather than rendered as an empty box.
 *
 * Returns null for anything unusable, which the caller reads as "use the default layout".
 * It must never return a partially valid tree: a blank window is the failure mode every
 * docking system ships at least once, and it is always a restore that half-succeeded.
 */
export function deserialize(value: unknown, known: KnownPanes): DockTree {
  try {
    return deserializeAt(value, known, 0);
  } catch (error) {
    if (error instanceof RangeError) return null;
    throw error;
  }
}

function deserializeAt(input: unknown, known: KnownPanes, depth: number): DockTree {
  if (depth > MAX_DEPTH) throw new RangeError('stored dock tree too deep');
  if (!input || typeof input !== 'object') return null;
  const value = input as Record<string, unknown>;
  if (value.type === 'leaf') {
    return typeof value.pane === 'string' && known.has(value.pane) ? leaf(value.pane) : null;
  }
  if (value.type === 'tabs') {
    if (!Array.isArray(value.panes)) return null;
    const kept = value.panes.filter((pane) => typeof pane === 'string' && known.has(pane));
    if (kept.length === 0) return null;
    //: The active INDEX is remapped, not carried over: dropping a pane the session does
    //: not have shifts every tab after it, and a stale index would show the wrong one.
    const wanted = value.panes[clampActive(value.panes, typeof value.active === 'number' ? value.active : 0)];
    const active = Math.max(0, kept.indexOf(wanted));
    return normalize(tabs(kept, active));
  }
  if (value.type !== 'split' || !Array.isArray(value.children)) return null;
  if (value.dir !== 'row' && value.dir !== 'col') return null;

  const children: DockNode[] = [];
  const sizes: number[] = [];
  const storedChildren = value.children;
  storedChildren.forEach((child, index) => {
    const clean = deserializeAt(child, known, depth + 1);
    if (!clean) return;
    children.push(clean);
    const stored = Array.isArray(value.sizes) ? value.sizes[index] : undefined;
    sizes.push(
      typeof stored === 'number' && Number.isFinite(stored) && stored > 0 ? stored : 1 / storedChildren.length,
    );
  });
  if (children.length === 0) return null;
  return normalize({ type: 'split', dir: value.dir, children, sizes: rescale(sizes) });
}

/**
 * Add panes the restored tree did not mention, so nothing is unreachable.
 *
 * The counterpart to dropping unknown panes. A layout stored when the content browser did
 * not exist yet restores without it, and the pane would then have no home and no way for
 * the user to give it one. Missing panes are docked to the bottom of the layout, where an
 * unexpected pane is visible but not in the way.
 */
export function ensure(node: DockTree, required: readonly string[], edge: DockEdge = 'bottom') {
  let result = node;
  for (const pane of required) {
    if (findPath(result, pane)) continue;
    result = result ? dock(result, pane, null, edge) : leaf(pane);
  }
  return result;
}

/**
 * The arrangement the app has always had, as a tree.
 *
 * Viewports in a row across the top, content browser beneath them, stage tree and property
 * pane stacked on the right. The fractions are today's pixel defaults over a nominal
 * 1600x900 window, so a first run looks unchanged.
 */
export function defaultLayout(viewportPanes = ['viewport:0']) {
  //: An empty list means the viewports have not opened yet, not that one should be
  //: invented. The dock is built before the panes mount, and each viewport docks itself
  //: above the content browser as it arrives.
  const left = viewportPanes.length
    ? split('col', [split('row', viewportPanes.map(leaf)), leaf('content')], [0.73, 0.27])
    : leaf('content');
  //: Normalized like any other tree rather than trusted because it is ours. With one
  //: viewport open -- the common case -- `views` is a split with a single child, which
  //: renders a splitter against nothing. Every tree leaving this module is normalized;
  //: the default is not an exception to that.
  return normalize(split('row', [left, split('col', [leaf('stage'), leaf('property')], [0.62, 0.38])], [0.8, 0.2]));
}

/**
 * Which edge of `rect` a point is aiming at.
 *
 * The whole of the drop decision, kept here because it is arithmetic and therefore the
 * one part of dragging that can be tested. The drag layer does the hit-testing and the
 * highlighting; what a position MEANS is decided here.
 *
 * Nearest edge wins, measured in fractions of the box rather than pixels -- a tall narrow
 * pane and a short wide one should feel the same, and 40px from the edge of a 1200px
 * viewport is nowhere near it while 40px from the edge of a 120px pane is most of the way
 * across.
 *
 * `centre` is the fraction of the box, measured from the middle outwards, that means "not
 * an edge at all". Zero -- the default -- makes every point choose an edge, which is what
 * a layout with no tabs wants. A tabbed layout passes a real value and gets 'centre' back
 * for a drop meant to stack rather than split.
 */
export function edgeAt(
  rect: Pick<DOMRect, 'left' | 'top' | 'width' | 'height'> | null,
  x: number,
  y: number,
  centre = 0,
): DockEdge | null {
  if (!rect || !(rect.width > 0) || !(rect.height > 0)) return null;
  const u = (x - rect.left) / rect.width;
  const v = (y - rect.top) / rect.height;
  //: Outside the box entirely. The caller hit-tested to get here, but a pointer can leave
  //: between the test and the read, and clamping would silently pick an edge for a drop
  //: that is not over this pane at all.
  if (u < 0 || u > 1 || v < 0 || v > 1) return null;

  const distances: { edge: DockEdge; to: number }[] = [
    { edge: 'left', to: u },
    { edge: 'right', to: 1 - u },
    { edge: 'top', to: v },
    { edge: 'bottom', to: 1 - v },
  ];
  const nearest = distances.reduce((best, next) => (next.to < best.to ? next : best));
  //: Ties go to the earlier entry, which makes an exact centre resolve to 'left' rather
  //: than to whichever edge floating point happened to favour.
  if (centre > 0 && nearest.to > centre / 2) return 'centre';
  return nearest.edge;
}

/**
 * Where each pane sits, expressed as "beside this one, on that side".
 *
 * The answer to a problem persistence has and nothing else does: a stored layout names
 * viewports that do not exist yet. Viewport slots are allocated lazily, so at the moment a
 * layout is restored none of them resolve, and a tree filtered to what resolves would
 * discard exactly the arrangement the user asked to keep.
 *
 * So the tree is read once, before anything is dropped, into a placement per pane. As each
 * viewport opens it is docked beside the neighbour it remembers rather than at the default
 * position, and the layout reassembles itself as the slots arrive.
 *
 * The neighbour is a PANE, not a path: paths shift as panes come and go, and a path into a
 * tree that has since been normalized points somewhere arbitrary. A pane id still means the
 * same thing after the tree around it has changed.
 *
 * @returns Map of pane id to { sibling, edge, share }
 */
export function placements(node: DockTree) {
  const found = new Map<string, Placement>();
  const walk = (current: DockTree): void => {
    if (isTabs(current) && Array.isArray(current.panes)) {
      //: A tabbed pane remembers the group it was in, not a side of it. Restoring it puts
      //: it back on the same stack rather than beside it.
      current.panes.forEach((pane, index) => {
        if (index === 0) return;
        found.set(pane, { sibling: current.panes[0]!, edge: 'centre', share: 0.5 });
      });
      return;
    }
    if (!isSplit(current) || !Array.isArray(current.children)) return;
    current.children.forEach((child, index) => {
      if (isLeaf(child) || isTabs(child)) {
        //: The preceding sibling where there is one, so a pane restores to the same side
        //: it was on. The first child has no predecessor and takes the one after it,
        //: with the edge flipped.
        const before = index > 0 ? current.children[index - 1] : null;
        const after = index + 1 < current.children.length ? current.children[index + 1] : null;
        const anchor = before ?? after;
        if (anchor) {
          //: A split neighbour is named by its first pane. Approximate by construction --
          //: the group may since have been rearranged -- but it puts the pane back in the
          //: right region, which is what the user will recognise.
          const sibling = isLeaf(anchor) ? anchor.pane : panes(anchor)[0];
          const trailing = Boolean(before);
          const edge = current.dir === 'row' ? (trailing ? 'right' : 'left') : trailing ? 'bottom' : 'top';
          //: A group is anchored by its FIRST pane, which is also what placements inside
          //: the group name -- so a restored stack reassembles around the same pane.
          const anchored = isLeaf(child) ? child.pane : child.panes[0];
          if (sibling && anchored) {
            found.set(anchored, { sibling, edge, share: sizeAt(current, index) });
          }
        }
      }
      walk(child);
    });
  };
  walk(node);
  return found;
}
