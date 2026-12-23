// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import type { PanelRegistry } from './panel-registry.js';
interface ViewportLookup {
  element(slot: number): HTMLElement | null;
  slots(): number[];
  title(slot: number): string | null;
  setVisible(slot: number, visible: boolean): void;
  closable(slot: number): boolean;
  close(slot: number): void;
}

//
// Connect panel instances and managed viewport slots to the shared dock. Applications
// supply workspace trees; the dock model owns split/tab operations and the view owns DOM.
// Built-in and application panels use the same registry and lifecycle. Neither needs to know its dock position.

import { createDock } from './dock-view.js';
import * as model from './dock-model.js';
import * as storage from './storage.js';
import * as state from './state.js';
import { restoreLayout, workspaceKey } from './workspaces.js';

function titleFor(pane: string) {
  return registry?.title(pane) ?? pane;
}

const VIEWPORT_PREFIX = 'viewport:';

let instance: ReturnType<typeof createDock> | null = null;
let disposing = false;
let registry: PanelRegistry | null = null;
let workspaceLayouts: Record<string, model.DockTree> = {};
let activeWorkspace = 'default';
let viewportsEnabled = false;
let editable = true;
let pendingLayout: model.DockTree = null;
let defaultTree: model.DockTree = null;
let requiredPanes: () => string[] = () => [];
let onWorkspaceChange: (name: string) => void = () => {};

function reconcilePanels(tree: model.DockTree) {
  try {
    registry?.reconcile(model.panes(tree));
  } catch (error) {
    state.fail('layout', error);
  }
}

function knownPane(pane: string): boolean {
  return Boolean(registry?.dockable(pane)) || (viewportsEnabled && /^viewport:\d+$/.test(pane));
}

function persist(tree: model.DockTree) {
  // A fixed layout never overwrites what an editable session of the same app saved.
  if (!editable) return;
  storage.write(workspaceKey(storage.DOCK_KEY, activeWorkspace), { version: 1, tree: model.serialize(tree) });
}

function prepare(tree: model.DockTree) {
  for (const pane of model.panes(tree)) if (registry?.has(pane)) registry.mount(pane);
}

function changed(tree: model.DockTree) {
  if (disposing) return;
  pendingLayout = null;
  remembered = model.placements(tree);
  syncVisibility(tree);
  reconcilePanels(tree);
  persist(tree);
}

/** Select an app workspace, restoring only that workspace's saved arrangement. */
export function switchWorkspace(name: string, { reset = false } = {}) {
  if (!instance) throw new Error('The dock is not initialized');
  if (!Object.hasOwn(workspaceLayouts, name)) throw new Error(`Unknown workspace '${name}'`);
  const fallback = workspaceLayouts[name] ?? defaultTree;
  const saved = reset || !editable ? null : storage.read(workspaceKey(storage.DOCK_KEY, name), null);
  const tree = model.ensure(restoreLayout(saved, knownPane, fallback), lookup.slots().map(viewportPane));
  try {
    prepare(tree);
  } catch (error) {
    reconcilePanels(instance.get());
    throw error;
  }
  activeWorkspace = name;
  pendingLayout = tree;
  remembered = model.placements(tree);
  const live = instance.set(tree);
  syncVisibility(live, true);
  reconcilePanels(live);
  // Keep slots that have not opened yet in the persisted layout.
  persist(tree);
  onWorkspaceChange(name);
  return live;
}

export function resetLayout() {
  return switchWorkspace(activeWorkspace, { reset: true });
}

/** Open or reveal a registered panel instance. Its key is panelId or panelId@instanceId. */
export function openPanel(key: string) {
  if (!instance || !knownPane(key) || paneSlot(key) !== null || key === 'viewports') {
    throw new Error(`Unknown panel '${key}'`);
  }
  if (registry?.has(key)) registry.mount(key);
  instance.apply((tree) =>
    model.findPath(tree, key)
      ? model.setActive(tree, key)
      : tree
        ? model.dock(tree, key, null, 'right', 0.3)
        : model.leaf(key),
  );
}

export function closePanel(key: string) {
  if (!instance || !registry?.has(key)) return;
  instance.apply((tree) => model.close(tree, key));
}

export function disposePanels() {
  disposing = true;
  registry?.dispose();
}

let lookup: ViewportLookup = {
  title: () => null,
  element: () => null,
  slots: () => [],
  setVisible: () => {},
  closable: () => false,
  close: () => {},
};
//: Where each pane sat, last time the layout was whole. Read from the stored tree before
//: anything is dropped, and refreshed on every change -- a viewport that opens later docks
//: by this rather than at the default position, which is what makes a restored layout
//: reassemble itself as the slots arrive.
let remembered = new Map<string, model.Placement>();

/** The pane id for a host View slot. Stable across a scene switch, as the slot is. */
function viewportPane(slot: number) {
  return `${VIEWPORT_PREFIX}${slot}`;
}

/** The slot a viewport pane id names, or null for any other pane. */
function paneSlot(pane: string) {
  if (typeof pane !== 'string' || !pane.startsWith(VIEWPORT_PREFIX)) return null;
  const slot = Number(pane.slice(VIEWPORT_PREFIX.length));
  return Number.isInteger(slot) && slot >= 0 ? slot : null;
}

/**
 * Tell the dock how to find viewports.
 *
 * Called by panes/viewports.ts at mount. A registration rather than
 * an import because the dependency only points one way: viewports.ts asks the dock to
 * place a pane, and the dock asks viewports.ts for the element -- importing each other
 * would be a cycle, and the lookup is the smaller half to invert.
 */
export function registerViewports({
  element,
  slots,
  title = () => null,
  setVisible = () => {},
  closable = () => false,
  close = () => {},
}: Pick<ViewportLookup, 'element' | 'slots'> & Partial<ViewportLookup>) {
  lookup = { element, slots, title, setVisible, closable, close };
}

/** Name a viewport pane by its slot; the renderer is not part of it, since a pane keeps its name across switches. */
export function viewportLabel(slot: number) {
  return `Viewport ${slot + 1}`;
}

function registerViewport(slot: number) {
  registry?.registerManaged(viewportPane(slot), {
    element: () => lookup.element(slot),
    title: () => lookup.title(slot) || viewportLabel(slot),
    setVisible: (visible) => lookup.setVisible(slot, visible),
    closable: () => lookup.closable(slot),
    close: () => lookup.close(slot),
  });
}

/**
 * Tell viewports which of them are behind a tab now.
 *
 * A hidden viewport is still open, still bound, and still costing the host a render and
 * the network a stream for a picture nobody can see.
 *
 * That is answered by releasing the slot rather than by teaching the stream about
 * visibility -- a hidden viewport genuinely should not hold one.
 *
 * Panes that were not in the layout before are skipped: a viewport that has just opened
 * activated itself on the way in, and activating it twice would race.
 */
function syncVisibility(tree: model.DockTree, force = false) {
  const visible = new Set(model.visiblePanes(tree));
  registry?.setVisible(visible, { force });
}

/**
 * Decide the order a new viewport is docked in.
 *
 * Beside the last viewport when there is one, so opening several builds the row across the
 * top that this app has always had. Above the content browser when there is not, which is
 * where the first viewport goes in the default layout. Against the whole layout only if
 * even that is missing, which means the user has closed everything else.
 */
function placementFor(tree: model.DockTree): { target: string | null; edge: model.DockEdge; share: number } {
  const existing = model.panes(tree).filter((pane) => paneSlot(pane) !== null);
  //: An equal share against another viewport: two views of the same scene have no reason
  //: to differ in size. Against the content browser, the proportion the fixed layout used
  //: -- a 240px browser under a 900px window -- so a first run looks unchanged.
  if (existing.length) return { target: existing[existing.length - 1]!, edge: 'right', share: 0.5 };
  if (model.findPath(tree, 'content')) return { target: 'content', edge: 'top', share: 0.73 };
  return { target: null, edge: 'left', share: 0.5 };
}

/** Initialize the dock once for an application and restore its selected workspace.
 *   `editable: false` fixes the declared layout: users cannot move, resize or close panes, and saved layouts are
 *   neither restored nor written.
 */
export function initDock(
  root = document,
  {
    panels = null,
    viewports = false,
    workspaces = { default: null },
    workspace = 'default',
    onWorkspace = () => {},
    editable: layoutEditable = true,
  }: {
    panels?: PanelRegistry | null;
    viewports?: boolean;
    workspaces?: Record<string, model.DockTree>;
    workspace?: string;
    onWorkspace?: (name: string) => void;
    editable?: boolean;
  } = {},
) {
  const host = root.getElementById('dock-root');
  if (!host) return null;
  disposing = false;
  registry = panels;
  viewportsEnabled = viewports;
  editable = layoutEditable;
  workspaceLayouts = workspaces;
  onWorkspaceChange = onWorkspace;
  requiredPanes = () => [];
  defaultTree = model.ensure(model.defaultLayout([]), registry?.dockIds ?? []);
  const resolve = (pane: string) => {
    if (registry?.has(pane)) return registry.element(pane);
    return null;
  };
  instance = createDock({
    root: host,
    resolve,
    required: () => requiredPanes(),
    title: titleFor,
    editable,
    closable: (pane) => Boolean(registry?.closable(pane)),
    onClose: (pane) => (paneSlot(pane) === null ? closePanel(pane) : registry?.requestClose(pane)),
    onChange: changed,
  });
  switchWorkspace(workspace);
  return instance;
}

/**
 * Place a newly opened viewport.
 *
 * Where it remembers being, if the pane it sat beside is on screen; otherwise the default
 * position. The fallback matters as much as the restore: a stored layout can name a
 * neighbour that no longer exists -- a viewport that was beside another viewport the user
 * has since closed -- and docking against a missing target would silently do nothing,
 * leaving the viewport open, streaming and invisible.
 */
export function openPane(slot: number) {
  if (!instance) return;
  registerViewport(slot);
  const pane = viewportPane(slot);
  if (pendingLayout && model.findPath(pendingLayout, pane)) {
    const live = instance.set(model.ensure(pendingLayout, model.panes(instance.get())));
    syncVisibility(live);
    if (!model.visiblePanes(live).includes(pane)) lookup.setVisible(slot, false);
    return;
  }
  instance.apply((tree) => {
    if (!tree) return model.leaf(pane);
    if (model.findPath(tree, pane)) return tree;
    const previous = remembered.get(pane);
    if (previous && model.findPath(tree, previous.sibling)) {
      return model.dock(tree, pane, previous.sibling, previous.edge, previous.share);
    }
    const { target, edge, share } = placementFor(tree);
    return model.dock(tree, pane, target, edge, share);
  });
}

/** Remove a closed viewport from the layout. */
export function closePane(slot: number) {
  if (!instance) return;
  instance.apply((tree) => model.close(tree, viewportPane(slot)));
  registry?.unregisterManaged(viewportPane(slot));
}

/**
 * Re-render against the panes that currently resolve.
 *
 * The catch-all for everything that changes which elements exist without changing the
 * tree: a viewport finishing its teardown, the placeholder becoming unnecessary, a slot
 * the host declined to activate.
 */
export function refresh() {
  if (!instance) return;
  syncVisibility(instance.refresh());
}

/** The live dock, for the drag layer. Null before initDock, or on a page without one. */
export function dock() {
  return instance;
}
