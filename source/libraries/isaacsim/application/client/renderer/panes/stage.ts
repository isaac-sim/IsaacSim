// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// The stage pane: the prim hierarchy, filtered, expandable, selectable.
//
// Reads hierarchy through the injected stage service.
//
// The tree is fetched, not polled: re-walking the stage 5x a second to redraw an unchanged
// hierarchy would be pure cost. That makes invalidation this pane's job -- see
// `treeAction`. Getting it wrong is not subtle: the pane showed the previous scene's prims
// for as long as the app stayed open after a scene switch.
//
// Expansion is lazy. The host returns `children: null` (distinct from `[]`) when it
// stopped at the depth limit rather than at a leaf, so a row knows whether it still has
// children to fetch. Pulling a production stage in one request is not an option.

import type { TreeNode } from '../api-contracts.js';
import type { PanelStateValues, StagePanelOptions } from '../panel-services.js';
import { element, required, type ElementRoot } from '../dom.js';
interface StageRow {
  node: TreeNode;
  depth: number;
}
interface TreeModel {
  nodes: ReadonlyMap<string, TreeNode>;
  expanded: ReadonlySet<string>;
}

import { escapeHtml } from './../escape.js';
import { writeFailureText } from './property-edit.js';

//: How many fetch rounds one reveal may take. FETCH_DEPTH is 2, so a prim twenty levels
//: down needs ten; the bound only exists so a path the host never returns cannot spin.
const MAX_REVEAL_ROUNDS = 16;

//: Generations fetched per request. Two means expanding a row usually also reveals
//: whether its children have children, so the expander is right without another fetch.
const FETCH_DEPTH = 2;

//: Rows built before the pane gives up. This is a bound on the WALK, not on what can be
//: seen: rendering is windowed, so the number of rows in the DOM no longer depends on it.
//:
//: It used to be 2000 and it was a wall. `/World/Warehouse` in `warehouse_carter.usda`
//: has 3,148 direct children, so expanding it rendered 2,000 rows, reported "narrow the
//: filter", and left 1,152 prims with no way to reach them but the filter box.
const MAX_ROWS = 200000;

//: Height of one row, in pixels, and the CSS agrees (`--stage-row-h`). Windowing needs an
//: exact figure to map a scroll offset onto a row index, so the rows are given a fixed
//: height rather than the ~27.5px their line box happened to produce.
//: The eye, open and shut. Inline SVG strings rather than nodes from icons.ts because
//: these build innerHTML, like the property pane's lock; `stroke="currentColor"` lets one
//: glyph serve both the lit and dimmed states from CSS.
const EYE_OPEN =
  '<svg viewBox="0 0 16 16" width="12" height="12" fill="none" stroke="currentColor"' +
  ' stroke-width="1.3" aria-hidden="true">' +
  '<path d="M1.5 8s2.4-4 6.5-4 6.5 4 6.5 4-2.4 4-6.5 4S1.5 8 1.5 8z"/>' +
  '<circle cx="8" cy="8" r="1.9"/></svg>';
const EYE_SHUT =
  '<svg viewBox="0 0 16 16" width="12" height="12" fill="none" stroke="currentColor"' +
  ' stroke-width="1.3" aria-hidden="true">' +
  '<path d="M2 4.6c1.3 1.9 3.4 3.4 6 3.4s4.7-1.5 6-3.4"/>' +
  '<path d="M3.4 7.2 2.2 9"/><path d="M12.6 7.2 13.8 9"/>' +
  '<path d="M6.2 8.5 5.6 10.6"/><path d="M9.8 8.5l.6 2.1"/></svg>';

const ROW_HEIGHT_PX = 28;

//: Rows drawn beyond each edge of the viewport. Enough that a flick of the wheel lands on
//: something already there, small enough that the DOM stays a few dozen elements.
const OVERSCAN_ROWS = 12;

/**
 * Which slice of `total` rows to put in the DOM for a given scroll position.
 *
 * The pane held every visible row before, which is why it needed a cap: 24,119 prims is
 * 24,119 `<li>` elements to build, style and lay out. A window is a few dozen, whatever
 * the stage holds, and the rows outside it are represented by the height of two spacers so
 * the scrollbar still describes the whole tree.
 *
 * Pure, and exported, because the arithmetic is where an off-by-one shows up as rows that
 * jitter under the cursor rather than as a crash.
 *
 * @param total Rows the tree currently has.
 * @param scrollTop Pixels scrolled.
 * @param viewportPx Height of the scrolling element.
 * @param rowPx Row height.
 * @param overscan Extra rows each side.
 */
export function windowRows(
  total: number,
  scrollTop: number,
  viewportPx: number,
  rowPx = ROW_HEIGHT_PX,
  overscan = OVERSCAN_ROWS,
) {
  if (total <= 0 || rowPx <= 0) return { first: 0, count: 0, padTopPx: 0, padBottomPx: 0 };
  const visible = Math.ceil(Math.max(viewportPx, 0) / rowPx) + 1;
  const firstVisible = Math.floor(Math.max(scrollTop, 0) / rowPx);
  const first = Math.max(0, Math.min(firstVisible - overscan, Math.max(0, total - 1)));
  const count = Math.min(total - first, visible + overscan * 2);
  return {
    first,
    count,
    padTopPx: first * rowPx,
    padBottomPx: Math.max(0, (total - first - count) * rowPx),
  };
}

//: Pixels of indent per level of nesting, plus the base inset of a top-level row.
const INDENT_PX = 16;
const BASE_INSET_PX = 6;

//: Gap between attempts after a load fails. A switch settles -- /state reports the new
//: path with loading false -- about a second BEFORE the stage can be observed, so the
//: fetch made at that edge comes back 500 "stage is momentarily unavailable and has not
//: been observed yet". Measured on the running host: three failures at ~0.2s, ~0.5s and
//: ~0.8s past the settle, succeeding at ~1.1s. So the pane has to try again, and this
//: bounds how hard: /state polls 5x a second and a host that cannot answer must not be
//: asked that often.
const RETRY_MS = 400;

/**
 * What to do with the tree currently held, given a /state poll.
 *
 * A scene switch replaces the world, so every path in the pane stops meaning anything --
 * but the switch takes ~15 s, and the session never drops, so nothing else tells this pane
 * to look again.
 *
 * The tree is dropped as soon as the switch STARTS rather than when it finishes: prims from
 * a world being torn down are not better than an empty pane, and they are selectable, which
 * would point the property pane at prims that no longer exist.
 *
 * Idempotent by construction: `clear` sets the caller's `loadedScene` to null, so the polls
 * that follow during the same switch return `keep` instead of re-clearing 5x a second.
 *
 * Holding nothing is also how a FAILED load is remembered -- see RETRY_MS. That makes
 * "the pane has no tree" and "the pane never loaded one" the same state on purpose, so a
 * fetch that lost the race with the world coming up is retried by the next poll rather
 * than leaving the pane empty for the life of the scene. `retryAt` is what stops that
 * retry from happening on every one of those polls.
 *
 * `loading` is the third state this needs and the reason it is not just two. /state is
 * polled 5x a second while a load takes a round trip, so without it the polls that land
 * DURING a load all see "holding nothing, path settled" and start another one. Each of
 * those re-entered `forget()`, which clears the in-flight guard, so the guard could not
 * stop them either -- two fetches would run and `absorb` would merge both scenes' prims
 * into one tree.
 *
 * @param loadedScene Scene the held tree was read from; null when holding none.
 * @param sim The `sim` store value (the /state payload).
 * @param progress
 * @param progress.now Current time in ms.
 * @param progress.retryAt Earliest time a failed load may be tried again.
 * @param progress.loading Whether a load is already in flight.
 */
export function treeAction(
  loadedScene: string | null,
  sim: PanelStateValues['sim'],
  { now = 0, retryAt = 0, loading = false } = {},
) {
  const scene = sim?.scene;
  if (!scene) return 'keep';
  // Mid-switch, and a failed switch leaves no world at all: in both cases what is held is
  // wrong, and there is nothing to fetch yet.
  if (sim.resetting || scene.loading || scene.error) {
    return loadedScene === null && !loading ? 'keep' : 'clear';
  }
  if (scene.path && scene.path !== loadedScene) {
    // Already fetching this: a second fetch cannot be more current than the one running.
    if (loading) return 'keep';
    return now < retryAt ? 'keep' : 'reload';
  }
  return 'keep';
}

/**
 * Does the selection belong to a world that is gone for good?
 *
 * Stop and reset replace the world of the same scene, so the selected paths are still valid in the new
 * world; the host keeps them too. Only opening a different scene, or a scene that failed to open, leaves
 * the selection pointing at prims that no longer exist. A selection that no scene has loaded yet is
 * preselection from the embedding application and is never dropped here.
 *
 * @param selectionScene Scene whose world the held selection was made in, or null when none.
 * @param sim Simulation state from the host.
 * @returns Whether to clear the selection.
 */
export function dropsSelection(selectionScene: string | null, sim: PanelStateValues['sim']) {
  const scene = sim?.scene;
  if (!scene) return false;
  if (scene.error) return true;
  return selectionScene !== null && Boolean(scene.path) && scene.path !== selectionScene;
}

/**
 * What the pane should hold after trying to load `scene`.
 *
 * The counterpart to `treeAction`: that one decides when to fetch, this one decides what
 * the fetch's outcome means. Splitting only the first half out of `mount()` is how the
 * pane went empty on every scene switch with a green test suite -- the decision to reload
 * was pure, tested and correct, while the commit that acted on it was neither pure nor
 * tested and recorded the scene as loaded whether or not a tree had arrived.
 *
 * A failure records nothing and sets a retry deadline, so the pane goes back to "holding
 * nothing" and the next poll asks again once the gap has passed.
 *
 * @param scene Scene that was being loaded.
 * @param fetched Whether a tree actually came back.
 * @param now Current time in ms.
 */
export function afterLoad(scene: string, fetched: boolean, now: number) {
  return fetched ? { loadedScene: scene, retryAt: 0 } : { loadedScene: null, retryAt: now + RETRY_MS };
}

/**
 * Does this node match a lowercased filter string?
 *
 * Matches name, prim path, type, and applied schemas -- the four identifying facets the
 * host reports per node. Path matters because prims are addressed by path everywhere
 * else in the UI; schema matters because "which prims are rigid bodies" is a question
 * about the applied API, not the concrete type.
 */
export function matchesFilter(node: TreeNode, filter: string) {
  if (!filter) return true;
  return (
    node.name.toLowerCase().includes(filter) ||
    (node.path || '').toLowerCase().includes(filter) ||
    (node.type_name || '').toLowerCase().includes(filter) ||
    (node.schemas || []).some((schema) => schema.toLowerCase().includes(filter))
  );
}

/**
 * Flatten the tree into the rows to draw, depth-first.
 *
 * Pure, so the traversal can be tested without a DOM or a host -- `depth` drives the
 * indentation and is the whole reason this reads as a tree rather than a list, which
 * makes it worth pinning.
 *
 * While filtering, the result is flattened over everything already fetched rather than
 * only over what is expanded: a filter that showed only opened rows would make the user
 * find the prim before they could search for it.
 *
 * @param options
 * @param options.nodes Every node fetched so far, by path.
 * @param options.expanded Paths the user has opened.
 * @param options.rootPath Path of the fetched root, or null.
 * @param options.filter Lowercased filter text, '' for none.
 * @param options.onNeedChildren Called with a path whose children the host
 *   has not sent yet.
 */
/**
 * The prims that must be OPEN for `path` to have a row, outermost first.
 *
 * Its parents, not itself: `buildRows` renders a node when its parent is expanded, so
 * opening the prim would additionally show its children -- more than was asked for.
 *
 * Prim paths are always '/'-separated, whatever the host's filesystem looks like, so this
 * is deliberately not the separator-aware helper the content browser needs.
 *
 * @param path A prim path such as '/World/Forklift/Body'.
 * @returns ['/', '/World', '/World/Forklift']
 */
export function ancestorsOf(path: string) {
  if (typeof path !== 'string' || !path.startsWith('/')) return [];
  const parts = path.split('/').filter(Boolean);
  const chain = ['/'];
  let at = '';
  for (const part of parts.slice(0, -1)) {
    at += `/${part}`;
    chain.push(at);
  }
  return chain;
}

/**
 * Where to scroll so row `index` is on screen, or null if it already is.
 *
 * The companion to `windowRows`, and it exists because two features met here. Revealing a
 * picked prim used to hand its <li> to `scrollIntoView`, which works only while every row
 * is in the DOM. Windowed rendering keeps a few dozen, so the row a pick needs to reveal
 * is usually not there to scroll to -- the query finds nothing and the call silently does
 * nothing, which is the worst way for a feature to stop working.
 *
 * `nearest` semantics, kept from the original: a row already on screen must not jump, or
 * picking through a list of siblings would scroll the pane on every click.
 *
 * @param index Row index in the flat list; negative means "not present".
 * @param scrollTop Current scroll offset.
 * @param viewportPx Height of the scrolling element.
 * @param rowPx Row height.
 * @returns A new scrollTop, or null to leave it alone.
 */
export function scrollToRow(index: number, scrollTop: number, viewportPx: number, rowPx = ROW_HEIGHT_PX) {
  if (index < 0) return null;
  const top = index * rowPx;
  if (top < scrollTop) return top; // above the fold
  if (top + rowPx > scrollTop + viewportPx) return top + rowPx - viewportPx; // below it
  return null; // visible: do not move
}

/**
 * What one step of revealing `path` requires: what to open, and what to fetch next.
 *
 * Pure, because this is the part with the interesting decisions and the part that was
 * previously unreachable from a test. `revealSelection` calls it in a loop, applying the
 * result and re-planning, until nothing is left to do.
 *
 * `fetch` is the SHALLOWEST ancestor the host has not sent children for. Shallowest and
 * not deepest: children arrive top-down, so a deeper ancestor is not yet known to exist.
 * A node whose `children` is `null` has not been fetched -- that is different from `[]`,
 * which means it genuinely has none.
 *
 * @param options
 * @param options.nodes Every node fetched so far, by path.
 * @param options.expanded Paths currently open.
 * @param options.path The prim to reveal.
 * @returns `open` is the ancestors not
 *   yet open; `fetch` is the next path to request, or null; `done` is true when the prim
 *   is known and every ancestor is open.
 */
export function planReveal({ nodes, expanded, path }: TreeModel & { path: string }) {
  const chain = ancestorsOf(path);
  if (!chain.length) return { open: [], fetch: null, done: true };
  const open = chain.filter((ancestor) => !expanded.has(ancestor));
  const known = nodes.has(path);
  const fetch = known ? null : (chain.find((ancestor) => nodes.get(ancestor)?.children === null) ?? null);
  return { open, fetch, done: known && open.length === 0 };
}

export function buildRows({
  nodes,
  expanded,
  rootPath,
  filter,
  onNeedChildren = () => {},
  maxRows = MAX_ROWS,
}: TreeModel & { rootPath: string | null; filter: string; onNeedChildren?(path: string): void; maxRows?: number }) {
  const rows: StageRow[] = [];
  if (rootPath === null) return { rows, truncated: false };

  if (filter) {
    for (const node of nodes.values()) {
      if (node.path !== rootPath && matchesFilter(node, filter)) {
        rows.push({ node, depth: 0 });
      }
      if (rows.length >= maxRows) break;
    }
    rows.sort((a, b) => a.node.path.localeCompare(b.node.path));
    return { rows, truncated: rows.length >= maxRows };
  }

  const childrenOf = (node: TreeNode) => {
    if (node.children === null) {
      // Not "no children" -- "not fetched yet".
      onNeedChildren(node.path);
      return [];
    }
    return node.children.map((child) => nodes.get(child.path) ?? child);
  };

  const walk = (node: TreeNode, depth: number): void => {
    if (rows.length >= maxRows) return;
    rows.push({ node, depth });
    if (!expanded.has(node.path)) return;
    for (const child of childrenOf(node)) walk(child, depth + 1);
  };

  const start = rootPath === null ? undefined : nodes.get(rootPath);
  // The pseudo-root "/" is noise in a pane this narrow; start at its children.
  if (start) for (const child of childrenOf(start)) walk(child, 0);
  return { rows, truncated: rows.length >= maxRows };
}

export function mount(root: ElementRoot, { stage, state, selection, errors, signal: parentSignal }: StagePanelOptions) {
  if (parentSignal?.aborted) return () => {};
  const lifetime = new AbortController();
  const { signal } = lifetime;
  let treeReads = new AbortController();
  let readSignal = AbortSignal.any([signal, treeReads.signal]);
  const subscriptions: (() => void)[] = [];
  const subscribeState = <K extends keyof PanelStateValues>(...args: [K, (value: PanelStateValues[K]) => void]) => {
    if (signal.aborted) return;
    const [key, listener] = args;
    const unsubscribe = state.subscribe(key, (value) => {
      if (!signal.aborted) listener(value);
    });
    // Immediate delivery may synchronously dispose the panel before subscribe returns.
    if (signal.aborted) unsubscribe();
    else subscriptions.push(unsubscribe);
  };

  const subscribeSelection = (listener: (paths: readonly string[]) => void) => {
    if (signal.aborted) return;
    const unsubscribe = selection.subscribe((paths) => {
      if (!signal.aborted) listener(paths);
    });
    if (signal.aborted) unsubscribe();
    else subscriptions.push(unsubscribe);
  };
  const list = element(root, 'body-list');
  const filterInput = element<HTMLInputElement>(root, 'stage-filter');

  /** path -> node, for every node fetched so far. */
  const nodes = new Map<string, TreeNode>();
  /** Paths the user has opened. */
  const expanded = new Set<string>();
  /** Share subtree reads between rendering and selection reveal. */
  const fetching = new Map<string, Promise<boolean>>();
  let rootPath: string | null = null;
  let filter = '';
  let truncated = false;
  let rangeAnchor: string | null = null;
  let selectingRows = false;

  function absorb(node: TreeNode): TreeNode {
    // Optimistic visibility belongs to this panel, even when a provider caches its rows.
    const owned = { ...node, children: node.children?.map(absorb) ?? null };
    nodes.set(owned.path, owned);
    return owned;
  }

  /** Fetch a subtree. Returns whether one actually landed, which drives the retry.
   *
   * The generation is captured before the request and checked after it, and the check has
   * to be HERE rather than at the caller: absorbing happens inside, so a reply that lost
   * its world would already have merged its prims into `nodes` by the time any caller got
   * a chance to reject it. Lazy child fetches need the same guard for the same reason --
   * expanding a row just before a scene switch would otherwise leave the old scene's
   * children hanging under the new scene's tree.
   */
  async function fetchTree(path: string | null = null) {
    if (signal.aborted || !state.get('session')) return false;
    const key = path ?? '';
    const existing = fetching.get(key);
    if (existing) return existing;
    const mine = generation;
    const pending = (async () => {
      try {
        const { root: fetched } = await stage.readHierarchy(path, FETCH_DEPTH, { signal: readSignal });
        if (mine !== generation) return false;
        if (!fetched) return false;
        if (path === null) rootPath = fetched.path;
        absorb(fetched);
        errors.clearError('stage');
        render();
        return true;
      } catch (error) {
        if (mine !== generation) return false;
        errors.fail('stage', error);
        return false;
      }
    })().finally(() => {
      if (fetching.get(key) === pending) fetching.delete(key);
    });
    if (mine === generation) fetching.set(key, pending);
    return pending;
  }

  /** Children of `node`, fetching them if the host stopped at its depth limit. */
  function childrenOf(node: TreeNode) {
    if (node.children === null) {
      // Not "no children" -- "not fetched yet".
      fetchTree(node.path);
      return [];
    }
    return node.children.map((child) => nodes.get(child.path) ?? child);
  }

  function visibleRows() {
    const result = buildRows({
      nodes,
      expanded,
      rootPath,
      filter,
      onNeedChildren: (path) => fetchTree(path),
    });
    truncated = result.truncated;
    return result.rows;
  }

  /** The eye that shows and toggles a prim's own visibility, or nothing when it has none.
   *
   * A prim with no `visibility` property gets no eye rather than a dead one -- there is
   * nothing to turn off. A prim that HAS one but refuses writes gets an eye that shows the
   * state and does not respond, because hiding the fact that it is hidden would be worse.
   *
   * `aria-pressed` and the title carry the state for anyone not reading the glyph: the eye
   * is a two-state control and a shape alone does not say which state it is in.
   */
  function eyeHtml(node: TreeNode) {
    // Keyed on whether the PROPERTY exists, not on whether it has a value: a prim can
    // carry `visibility` and report no token, and keying off the token drew an empty slot
    // over a prim whose visibility was writable.
    //
    // An empty slot rather than nothing, so the column holds its width on a prim that has
    // no visibility at all -- otherwise every row above and below it shifts.
    if (!node.has_visibility) return '<span class="eye-slot"></span>';
    const shown = node.visible !== false;
    // A fixed eye names only the state; it does not offer a click it will not act on.
    const action = node.can_hide ? (shown ? ' — click to hide' : ' — click to show') : '';
    return (
      `<button class="eye${node.can_hide ? '' : ' fixed'}" data-eye="${escapeHtml(node.path)}"` +
      ` aria-pressed="${shown ? 'false' : 'true'}"` +
      ` title="${shown ? 'Visible' : 'Hidden'}${action}"` +
      `${node.can_hide ? '' : ' disabled'}>${shown ? EYE_OPEN : EYE_SHUT}</button>`
    );
  }

  function rowHtml({ node, depth }: StageRow) {
    const open = expanded.has(node.path);
    const expander = node.has_children
      ? `<span class="twisty">${open ? '▾' : '▸'}</span>`
      : '<span class="twisty leaf"></span>';
    // Emitted even when empty. `.prim-type` carries the `margin-left: auto` that pushes
    // everything after it to the right edge, so a typeless prim without this span would
    // leave its eye floating beside the name instead of in the column.
    // Emitted even when empty, and carrying its own title: `.prim-type` holds the fixed
    // basis that makes the column line up, and a type longer than that basis is clipped,
    // so the full name has to stay reachable.
    const type =
      `<span class="prim-type${node.type_name ? '' : ' empty'}"` +
      `${node.type_name ? ` title="${escapeHtml(node.type_name)}"` : ''}>` +
      `${escapeHtml(node.type_name || '')}</span>`;
    // Depth rides on a data attribute and the indent is applied from JS afterwards.
    // It CANNOT be an inline style="" here: the page's CSP is `default-src 'self'`,
    // which covers style-src, and without 'unsafe-inline' Chromium ignores inline style
    // ATTRIBUTES. The attribute survives in the DOM -- getAttribute returns it -- while
    // the declaration is silently dropped, so every row renders at the same indent and
    // the tree reads as a flat list. Setting the property through the CSSOM, as
    // indentRows does, is not restricted by style-src.
    return (
      `<li data-path="${escapeHtml(node.path)}" data-depth="${depth}"` +
      `${node.visible === false ? ' class="hidden-prim"' : ''}` +
      ` title="${escapeHtml(node.path)}">` +
      `${expander}<span class="prim-name">${escapeHtml(node.name)}</span>${type}` +
      eyeHtml(node) +
      '</li>'
    );
  }

  //: The flat row list the tree currently makes, or null when it has to be rebuilt.
  //: Held because painting is now per scroll frame and walking the tree is not: a fully
  //: expanded warehouse is 24,119 rows, and rebuilding that list on every wheel event is
  //: the cost windowing exists to avoid.
  let rowsCache: StageRow[] | null = null;
  //: rAF handle, so a burst of scroll events paints once.
  let paintHandle = 0;

  function currentRows() {
    if (rowsCache === null) rowsCache = visibleRows();
    return rowsCache;
  }

  /**
   * Put the rows around the current scroll offset into the DOM, and nothing else.
   *
   * The two spacers carry the height of everything outside the window, so the scrollbar
   * describes the whole tree while the DOM holds a few dozen elements. They are `<li>`
   * because the parent is a `<ul>` and a stray `<div>` in there is invalid markup that
   * some styles then have to work around.
   */
  function paint() {
    if (signal.aborted) return;
    const rows = currentRows();
    if (!rows.length) {
      list.innerHTML = filter ? '<li class="muted">nothing matches</li>' : '<li class="muted">empty stage</li>';
      return;
    }
    const view = windowRows(rows.length, list.scrollTop, list.clientHeight);
    const slice = rows.slice(view.first, view.first + view.count);
    list.innerHTML =
      `<li class="stage-spacer" data-pad="top"></li>` +
      slice.map(rowHtml).join('') +
      `<li class="stage-spacer" data-pad="bottom"></li>` +
      (truncated ? `<li class="muted">… more than ${MAX_ROWS} rows</li>` : '');
    // Heights through the CSSOM, like the indent: style-src forbids inline attributes.
    const [top, bottom] = list.querySelectorAll<HTMLLIElement>('li.stage-spacer');
    required(top, 'stage top spacer').style.height = `${view.padTopPx}px`;
    required(bottom, 'stage bottom spacer').style.height = `${view.padBottomPx}px`;
    indentRows();
    applySelection();
  }

  /**
   * The tree changed: rebuild the row list, then paint.
   *
   * Every existing caller reaches here because something about WHAT the pane shows moved
   * -- a fetch landed, a row was expanded, the filter changed, the scene was dropped. So
   * the cache is dropped here rather than at each call site, where the next one added
   * would be the one that forgot.
   */
  function render() {
    if (signal.aborted) return;
    rowsCache = null;
    if (rootPath === null) {
      list.innerHTML = '<li class="muted">not connected</li>';
      return;
    }
    paint();
  }

  // Scrolling changes only WHICH rows are in the DOM, never what the tree contains, so it
  // repaints without touching `rowsCache`. Coalesced onto a frame: a wheel gesture fires
  // scroll events far faster than the pane can usefully redraw.
  list.addEventListener(
    'scroll',
    () => {
      if (paintHandle) return;
      paintHandle = requestAnimationFrame(() => {
        paintHandle = 0;
        if (rootPath !== null) paint();
      });
    },
    { signal },
  );

  // Toggling a class rather than re-rendering: rebuilding the list on every selection
  // change would reset the user's scroll position.
  /** Apply the per-depth indent. Through the CSSOM -- see rowHtml for why not inline. */
  function indentRows() {
    for (const row of list.querySelectorAll<HTMLLIElement>('li[data-depth]')) {
      const depth = Number(row.dataset.depth) || 0;
      row.style.paddingLeft = `${BASE_INSET_PX + depth * INDENT_PX}px`;
    }
  }

  function applySelection() {
    const selected = new Set(selection.get());
    for (const row of list.querySelectorAll<HTMLLIElement>('li[data-path]')) {
      row.classList.toggle('selected', selected.has(required(row.dataset.path, 'stage row path')));
    }
  }

  /**
   * Bring the active selection on screen, opening and fetching whatever it takes.
   *
   * Toggling a class is enough for a prim the user can already see, which is every
   * selection this pane makes itself. It is NOT enough for one picked in a viewport: that
   * prim may sit under collapsed ancestors, in which case `buildRows` never emitted a row
   * for it and there was nothing to mark -- the click appeared to do nothing, and the
   * inspector filled in while the tree sat unchanged.
   *
   * Three things can be missing, and all three are handled here: the ancestors may be
   * closed, the host may not have sent that part of the tree yet (FETCH_DEPTH is 2, so a
   * deep pick needs several rounds), and the row may be off screen.
   */
  async function revealSelection() {
    if (signal.aborted) return;
    const mine = generation;
    applySelection();
    const path = selection.active();
    if (!path || rootPath === null) return;

    // Plan, apply, re-plan. Bounded so a path that never resolves -- a prim from a world
    // that has since been replaced -- cannot spin.
    let opened = false;
    for (let round = 0; round < MAX_REVEAL_ROUNDS; round += 1) {
      const plan = planReveal({ nodes, expanded, path });
      for (const ancestor of plan.open) expanded.add(ancestor);
      opened = opened || plan.open.length > 0;
      if (plan.done || !plan.fetch) break;
      // A false result means the fetch lost its generation to a scene switch, or the
      // host refused; either way there is nothing further to open.
      if (!(await fetchTree(plan.fetch))) break;
      if (signal.aborted || mine !== generation || selection.active() !== path) return;
    }
    if (signal.aborted || mine !== generation || selection.active() !== path) return;

    // `fetchTree` renders when it lands, so this is only for the case where opening
    // ancestors was itself enough. Re-rendering resets the scroll position, which is why
    // it is not done unconditionally on every selection change.
    if (opened) render();

    // Scrolled by INDEX, not by element. The row being revealed is usually outside the
    // window and therefore not in the DOM at all, so there is no node to scrollIntoView
    // and the call silently did nothing -- see scrollToRow.
    const index = currentRows().findIndex((row) => row.node.path === path);
    const target = scrollToRow(index, list.scrollTop, list.clientHeight);
    if (target !== null) {
      list.scrollTop = target;
      paint(); // the scroll event fires on a frame; this puts the row up now
    }
  }

  /** Flip one prim's own visibility, and show what the host says came of it. */
  async function toggleVisibility(path: string) {
    if (signal.aborted) return;
    const mine = generation;
    const node = nodes.get(path);
    if (!node || !node.can_hide) return;
    const next = node.visible === false ? 'inherited' : 'invisible';
    // Optimistic: the row flips now and the refetch confirms it. A write that has to
    // cross the host and come back before the eye moves feels broken at 60fps, and the
    // failure path below puts it back.
    node.visible = next !== 'invisible';
    node.visibility = next;
    render();
    try {
      await stage.setVisibility(path, next);
      if (signal.aborted || mine !== generation) return;
      errors.clearError('visibility');
    } catch (error) {
      if (signal.aborted || mine !== generation) return;
      node.visible = next === 'invisible';
      node.visibility = next === 'invisible' ? 'inherited' : 'invisible';
      render();
      errors.report('visibility', `${node.name}: ${writeFailureText(error)}`);
    }
  }

  // Shift-click selects rows, so it must not also extend the browser's text selection.
  list.addEventListener(
    'mousedown',
    (event) => {
      if (event.shiftKey && (event.target as Element).closest('li[data-path]')) event.preventDefault();
    },
    { signal },
  );

  list.addEventListener(
    'click',
    (event) => {
      const row = (event.target as Element).closest<HTMLLIElement>('li[data-path]');
      if (!row) {
        rangeAnchor = null;
        selection.clear();
        return;
      }
      const path = required(row.dataset.path, 'stage row path');
      // The eye acts on its own: it neither selects the row nor expands it, for the same
      // reason the twisty does not select -- a control that also does something else is a
      // control people learn to avoid.
      const eye = (event.target as Element).closest<HTMLButtonElement>('button.eye');
      if (eye) {
        event.stopPropagation();
        toggleVisibility(required(eye.dataset.eye, 'visibility target'));
        return;
      }
      // The twisty expands without changing the selection; the row selects without
      // expanding. Conflating them makes a tree infuriating to navigate.
      if ((event.target as Element).classList.contains('twisty')) {
        if (expanded.has(path)) expanded.delete(path);
        else expanded.add(path);
        render();
        return;
      }
      const additive = event.ctrlKey || event.metaKey;
      selectingRows = true;
      try {
        if (event.shiftKey) {
          // Use the full expanded/filtered row model, including rows outside the DOM window.
          const rows = currentRows();
          const end = rows.findIndex((item) => item.node.path === path);
          if (end < 0) return;
          let start = rows.findIndex((item) => item.node.path === rangeAnchor);
          if (start < 0) {
            rangeAnchor = path;
            start = end;
          }
          const paths = rows.slice(Math.min(start, end), Math.max(start, end) + 1).map((item) => item.node.path);
          if (end < start) paths.reverse();
          // The clicked endpoint remains the active prim, including when it was already selected.
          selection.set(additive ? [...selection.get().filter((item) => item !== path), ...paths] : paths);
        } else {
          rangeAnchor = path;
          selection.toggle(path, additive);
        }
      } finally {
        selectingRows = false;
      }
    },
    { signal },
  );

  // Double-click expands as well, which is what a tree is expected to do.
  list.addEventListener(
    'dblclick',
    (event) => {
      const row = (event.target as Element).closest<HTMLLIElement>('li[data-path]');
      if (!row) return;
      const path = required(row.dataset.path, 'stage row path');
      if (!nodes.get(path)?.has_children) return;
      if (expanded.has(path)) expanded.delete(path);
      else expanded.add(path);
      render();
    },
    { signal },
  );

  filterInput.addEventListener(
    'input',
    () => {
      filter = filterInput.value.trim().toLowerCase();
      render();
    },
    { signal },
  );

  /** Scene the held tree was read from. Null means holding nothing. */
  let loadedScene: string | null = null;
  // The scene whose world the held selection was made in. Unlike `loadedScene` it survives `forget()`,
  // so a Stop of the same scene can drop the tree without dropping the selection.
  let selectionScene: string | null = null;
  /** Earliest time a failed load may be tried again. */
  let retryAt = 0;
  /** Whether a whole-tree load is in flight, so a poll does not start a second one. */
  let loading = false;
  /**
   * Bumped by every `forget`. A reply carrying an older generation belongs to a world
   * that has since been replaced, and absorbing it would mix two scenes' prims into one
   * tree -- the same shape as the stale-pane bug, arriving by a different route.
   */
  let generation = 0;
  let worldGeneration: number | undefined;
  let observedSession: string | null | undefined;

  function dispose() {
    if (signal.aborted) return;
    generation += 1;
    lifetime.abort();
    parentSignal?.removeEventListener('abort', dispose);
    for (const unsubscribe of subscriptions.splice(0)) unsubscribe();
    if (paintHandle) cancelAnimationFrame(paintHandle);
    paintHandle = 0;
    nodes.clear();
    expanded.clear();
    fetching.clear();
    rowsCache = null;
  }
  parentSignal?.addEventListener('abort', dispose, { once: true });

  function forget(clearSelection = true) {
    if (signal.aborted) return;
    loadedScene = null;
    retryAt = 0;
    loading = false;
    // Everything in flight now belongs to a world this pane no longer holds.
    generation += 1;
    treeReads.abort();
    treeReads = new AbortController();
    readSignal = AbortSignal.any([signal, treeReads.signal]);
    if (signal.aborted) return;
    nodes.clear();
    expanded.clear();
    fetching.clear();
    rootPath = null;
    rangeAnchor = null;
    // Paths into a different scene's world would leave the property pane showing a prim that no
    // longer exists. A new world of the same scene has them all again, so the caller keeps them.
    if (clearSelection) {
      selection.clear();
      selectionScene = null;
    }
    render();
  }

  async function reload(scene: string) {
    if (signal.aborted) return;
    // Initial loads and retries do not replace the embedding application's selection.
    forget(selectionScene !== null && selectionScene !== scene);
    const mine = generation;
    loading = true;
    let fetched;
    try {
      fetched = await fetchTree(null);
    } finally {
      // Cleared even on a throw, or one failure would wedge the pane: `treeAction` would
      // read `loading` forever and never ask again.
      if (mine === generation) loading = false;
    }
    // Superseded while the request was out: `fetchTree` already refused to absorb it,
    // and recording this scene as loaded would claim a tree the pane does not hold.
    if (mine !== generation) return;
    ({ loadedScene, retryAt } = afterLoad(scene, fetched, Date.now()));
    if (!fetched) return;
    selectionScene = scene;
    // Open the first level so the pane is not an unhelpful single row.
    const start = rootPath === null ? undefined : nodes.get(rootPath);
    if (start) for (const child of childrenOf(start)) expanded.add(child.path);
    render();
    // The selection's initial delivery may have arrived before the hierarchy was available.
    await revealSelection();
  }

  function observeSimulation(sim: PanelStateValues['sim']) {
    if (signal.aborted || !state.get('session')) return;
    // Stop replaces the world without changing its scene path. It can also finish
    // between polls, so scene.loading alone cannot invalidate the old tree or reads.
    // The selection stays: the same scene's new world has the same prims.
    if (sim?.generation !== undefined) {
      if (worldGeneration !== undefined && sim.generation !== worldGeneration)
        forget(dropsSelection(selectionScene, sim));
      worldGeneration = sim.generation;
    }
    // Decided apart from the tree: once Stop has dropped the tree, a failed reopen of the same scene arrives
    // without a new generation while `treeAction` has nothing left to clear.
    if (selectionScene !== null && dropsSelection(selectionScene, sim)) {
      selection.clear();
      selectionScene = null;
    }
    switch (treeAction(loadedScene, sim, { now: Date.now(), retryAt, loading })) {
      case 'clear':
        forget(dropsSelection(selectionScene, sim));
        break;
      case 'reload':
        reload(required(sim, 'simulation state for stage reload').scene.path);
        break;
      default:
        break;
    }
  }

  try {
    subscribeState('session', (session) => {
      const nextSession = session?.session_id ?? null;
      const previousSession = observedSession;
      if (previousSession === nextSession) return;
      observedSession = nextSession;
      worldGeneration = undefined;
      selectionScene = null;
      // Only leaving an actual session invalidates selection. Preselection may arrive
      // before the first connection or while waiting to reconnect.
      forget(previousSession !== undefined && previousSession !== null);
      // Initial delivery is followed by the sim subscription's immediate callback.
      // Later session changes must also load when no further sim notification arrives.
      if (previousSession !== undefined && nextSession !== null) observeSimulation(state.get('sim'));
    });

    // Scene and generation observations invalidate the separately fetched hierarchy.
    subscribeState('sim', observeSimulation);

    subscribeSelection(() => {
      // Viewport picks establish a new anchor; repeated Shift-clicks retain the original row.
      if (!selectingRows) rangeAnchor = selection.active();
      revealSelection();
    });
  } catch (error) {
    dispose();
    throw error;
  }
  return dispose;
}
