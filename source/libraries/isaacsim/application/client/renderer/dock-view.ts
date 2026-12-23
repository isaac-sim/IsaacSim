// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
interface DockOptions {
  root: HTMLElement;
  resolve(pane: string): HTMLElement | null;
  required?: readonly string[] | (() => readonly string[]);
  title?(pane: string): string;
  closable?(pane: string): boolean;
  onClose?(pane: string): void;
  onChange?: ((tree: model.DockTree) => void) | null;
  editable?: boolean;
}
interface DockContext {
  editable: boolean;
  resolve(pane: string): HTMLElement | null;
  title(pane: string): string;
  closable(pane: string): boolean;
  onClose(pane: string): void;
  onGrab(pane: string, grip: HTMLElement, event: PointerEvent): void;
  onMenu(pane: string, event: MouseEvent): void;
  onSelect(pane: string): void;
  onResize(path: number[], sizes: number[]): void;
}

//
// Renders a dock tree into the DOM, and nothing else.
//
// Every decision lives in dock-model.ts, which is pure and tested. This file is what is
// left over once they have all been taken: build containers, put each pane's element in
// the one the tree names, wire the splitters. It is deliberately dull, because it is the
// half that cannot be unit tested -- there is no DOM harness in this app.
//
// The panes themselves need no changes at all. Each is `mount(root = document)` resolving
// its elements by id, so none of them knows or cares which container it sits in, and the
// viewport follows a geometry change through its own ResizeObserver with no wiring here.
//
// THE ONE RULE: a re-render moves live media elements between parents, and it must do so
// SYNCHRONOUSLY, within a single task. The HTML spec pauses a media element removed from
// the document only after awaiting a stable state, so a same-task re-insert never trips
// it -- but an insert deferred to a callback, a promise or a frame WILL pause the video
// and drop the image stream. `viewports.ts` has relied on this for as long as it has
// had a relayout(); it is written down here because it is invisible in the code.

import { dragHandle } from './layout.js';
import { icon } from './icons.js';
import { openContextMenu } from './context-menu.js';
import * as model from './dock-model.js';

//: Matches the splitter thickness the hand-written layout used, so a dock-rendered window
//: is indistinguishable from the one it replaced.
const SPLITTER_PX = 6;

//: Narrowest a pane may be dragged. Below roughly this a viewport's own controls overlap
//: and a prim path has nowhere to wrap, so the pane stops being usable before it stops
//: being visible -- which is the point at which a drag should stop giving ground.
const MIN_PANE_PX = 120;

//: The middle half of a pane, in each axis, means "stack with this one" rather than "split
//: it". Half is the usual proportion and it matters that it is generous: aiming at an edge
//: is a coarse gesture, and a small centre turns every intended stack into a split.
const CENTRE_FRACTION = 0.5;

/** `[a, 6px, b, 6px, c]` from a list of weights -- fr units, so they need not sum to 1. */
function template(sizes: readonly number[]) {
  return sizes.map((size) => `${size}fr`).join(` ${SPLITTER_PX}px `);
}

function writeTemplate(container: HTMLElement, dir: model.Direction, sizes: readonly number[]) {
  const property = dir === 'row' ? 'gridTemplateColumns' : 'gridTemplateRows';
  container.style[property] = template(sizes);
}

/**
 * Build the DOM for one node.
 *
 * @param node the tree node
 * @param path indices from the root, carried so a splitter can name the split it resizes
 * @param context { resolve, onResize }
 */
function build(node: model.DockNode, path: number[], context: DockContext): HTMLElement {
  if (model.isLeaf(node) || model.isTabs(node)) return buildBox(node, context);

  const container = document.createElement('div');
  container.className = `dock-split dock-${node.dir}`;
  writeTemplate(container, node.dir, node.sizes);

  node.children.forEach((child, index) => {
    if (index > 0) {
      container.appendChild(makeSplitter(container, node, path, index - 1, context));
    }
    container.appendChild(build(child, [...path, index], context));
  });
  return container;
}

/**
 * A leaf or a tab group -- one box, one strip of tabs, one body.
 *
 * Rendered the same either way: a leaf is a group of one, and its single tab reads as a
 * title. That uniformity is the point. Dragging, the context menu and the drop target all
 * work on a tab, so a pane in a group can be dragged out of it by exactly the gesture that
 * put it there, with no separate code path.
 *
 * Every pane in the group stays IN the document, with the inactive ones hidden. Detaching
 * them would be tidier to look at and quietly wrong: getElementById does not find a
 * detached element, so the next reconcile would fail to resolve the hidden panes and drop
 * them from the layout altogether.
 */
function buildBox(node: model.Leaf | model.Tabs, context: DockContext) {
  const group = model.groupPanes(node);
  const active = model.isTabs(node) ? node.active : 0;

  const box = document.createElement('div');
  box.className = 'dock-leaf';
  //: The box is identified by its ACTIVE pane, which is what a drop is aimed at. A group
  //: also carries its whole membership, for anything that needs to know.
  box.dataset.pane = group[active] ?? group[0] ?? '';
  box.dataset.panes = group.join(' ');

  const grip = document.createElement('div');
  grip.className = 'dock-grip';
  grip.setAttribute('role', 'tablist');

  const body = document.createElement('div');
  body.className = 'dock-body';

  group.forEach((pane, index) => {
    //: A div with role=tab rather than a <button>, because a closable tab has a button
    //: INSIDE it and nesting buttons is invalid -- browsers recover by dropping the
    //: inner one, which is the control the user actually wants to click.
    const tab = document.createElement('div');
    tab.className = 'dock-tab';
    tab.setAttribute('role', 'tab');
    tab.tabIndex = 0;
    tab.setAttribute('aria-selected', String(index === active));
    if (context.editable) tab.title = group.length > 1 ? 'Click to show, drag to move' : 'Drag to move this panel';
    else if (group.length > 1) tab.title = 'Click to show';
    if (index === active) tab.classList.add('active');

    const label = document.createElement('span');
    label.className = 'dock-tab-label';
    label.textContent = context.title(pane);
    tab.appendChild(label);

    if (context.editable && context.closable(pane)) {
      const close = document.createElement('button');
      close.type = 'button';
      close.className = 'dock-tab-close';
      close.title = `Close ${context.title(pane)}`;
      close.appendChild(icon('close'));
      //: Stop the pointerdown as well as the click. Without it, pressing the X starts a
      //: drag of the very pane being closed -- the press lands on the tab underneath.
      close.addEventListener('pointerdown', (event) => event.stopPropagation());
      close.addEventListener('click', (event) => {
        event.stopPropagation();
        context.onClose(pane);
      });
      tab.appendChild(close);
    }

    if (context.editable) tab.addEventListener('pointerdown', (event) => context.onGrab(pane, tab, event));
    //: Click and drag share the pointerdown. A press that does not move produces no drop
    //: target, so the drag commits nothing and the click below is what happens.
    tab.addEventListener('click', () => context.onSelect(pane));
    //: role=tab is not focusable or activatable on its own the way a <button> is, so the
    //: keyboard equivalents are explicit.
    tab.addEventListener('keydown', (event) => {
      if (event.key !== 'Enter' && event.key !== ' ') return;
      event.preventDefault();
      context.onSelect(pane);
    });
    if (context.editable)
      tab.addEventListener('contextmenu', (event) => {
        event.preventDefault();
        context.onMenu(pane, event);
      });
    grip.appendChild(tab);

    const element = context.resolve(pane);
    if (element) {
      element.hidden = index !== active;
      body.appendChild(element);
    }
  });

  box.appendChild(grip);
  box.appendChild(body);
  return box;
}

/**
 * The handle between children `index` and `index + 1` of `node`.
 *
 * Dragging writes the grid template directly and only commits to the model on release.
 * Committing per pointermove would re-render the tree hundreds of times during one drag,
 * and a re-render moves the viewport's <video> -- so the safe-because-synchronous reparent
 * would be happening at pointer rate, for no benefit over writing two numbers.
 */
function makeSplitter(container: HTMLElement, node: model.Split, path: number[], index: number, context: DockContext) {
  const handle = document.createElement('div');
  const axis = node.dir === 'row' ? 'x' : 'y';
  handle.className = `splitter dock-splitter ${node.dir === 'row' ? 'vertical' : 'horizontal'}`;
  // A fixed layout keeps the gap so panes do not touch, without a resize gesture.
  if (!context.editable) {
    handle.classList.add('fixed');
    return handle;
  }
  handle.title = 'Drag to resize';

  //: Read the CHILDREN out of the container at grab time rather than capturing them when
  //: the handle is built: the same container is rebuilt on every dock, and a stale
  //: reference would resize panes that are no longer on screen.
  const panels = () => Array.from(container.children).filter((child) => !child.classList.contains('dock-splitter'));

  let latest: number[] | null = null;
  dragHandle(handle, {
    axis,
    onStart: () =>
      panels().map((panel) =>
        node.dir === 'row' ? panel.getBoundingClientRect().width : panel.getBoundingClientRect().height,
      ),
    onMove: (start, delta) => {
      //: Clamp the DELTA, not the results. Clamping each side independently lets the pair
      //: disagree, and the row then grows or shrinks by the difference on every move.
      const limited = Math.min(Math.max(delta, MIN_PANE_PX - start[index]!), start[index + 1]! - MIN_PANE_PX);
      if (!Number.isFinite(limited)) return;
      const sizes = start.slice();
      sizes[index] = sizes[index]! + limited;
      sizes[index + 1] = sizes[index + 1]! - limited;
      latest = sizes;
      writeTemplate(container, node.dir, sizes);
    },
    onEnd: () => {
      if (!latest) return;
      context.onResize(path, latest);
      latest = null;
    },
  });
  return handle;
}

/**
 * The band a drop would occupy, drawn over the target pane.
 *
 * Lives on document.body with position:fixed rather than inside the dock, because a
 * re-render replaces the dock's children wholesale and would take the indicator with it.
 * pointer-events:none is what keeps it out of its own hit test -- the drag reads
 * elementFromPoint on every move, and an indicator that answered would make the pointer
 * appear to hover over the indicator rather than the pane beneath it.
 */
function showIndicator(rect: DOMRect, edge: model.DockEdge) {
  let mark = document.getElementById('dock-drop');
  if (!mark) {
    mark = document.createElement('div');
    mark.id = 'dock-drop';
    document.body.appendChild(mark);
  }
  const half = (
    {
      left: [0, 0, 0.5, 1],
      right: [0.5, 0, 0.5, 1],
      top: [0, 0, 1, 0.5],
      bottom: [0, 0.5, 1, 0.5],
      //: A stack takes the whole box, because that is what it does to it.
      centre: [0, 0, 1, 1],
    } as const
  )[edge];
  if (!half) {
    mark.hidden = true;
    return;
  }
  mark.hidden = false;
  mark.style.left = `${rect.left + rect.width * half[0]}px`;
  mark.style.top = `${rect.top + rect.height * half[1]}px`;
  mark.style.width = `${rect.width * half[2]}px`;
  mark.style.height = `${rect.height * half[3]}px`;
}

function hideIndicator() {
  const mark = document.getElementById('dock-drop');
  if (mark) mark.hidden = true;
}

/**
 * What a pointer at (x, y) would do, or null for a drop that changes nothing.
 *
 * Reads the DOM at the moment it is asked rather than caching the leaves at grab time: a
 * drop can follow a resize, and a stale rect would highlight one pane and dock into
 * another.
 */
function targetAt(x: number, y: number, dragged: string) {
  const under = document.elementFromPoint(x, y);
  const leaf = under?.closest<HTMLElement>('.dock-leaf');
  if (!leaf) return null;
  const pane = leaf.dataset.pane;
  //: Dropping a pane on itself is the commonest accident in a drag -- press, wobble,
  //: release -- and it must not count as a move. A drop onto a pane already sharing the
  //: dragged pane's group is the same kind of nothing.
  const members = (leaf.dataset.panes ?? '').split(' ');
  if (!pane || pane === dragged || members.includes(dragged)) return null;
  const rect = leaf.getBoundingClientRect();
  const edge = model.edgeAt(rect, x, y, CENTRE_FRACTION);
  return edge ? { pane, edge, rect } : null;
}

/**
 * Create the dock.
 *
 * @param root the element the layout is rendered into
 * @param resolve (paneId) => HTMLElement | null -- viewports come and go, so this is a
 *   lookup rather than a fixed table
 * @param required pane ids that must always have a home, however stale a stored layout is.
 *   A list, or a function returning one -- which of them are required can itself change,
 *   as viewports open and close.
 * @param title (paneId) => string shown on the grip and used to drag the pane
 * @param closable (paneId) => boolean -- whether to offer a close control on its tab
 * @param onClose (paneId) => void -- invoked by that control
 * @param onChange (tree) => void, called after any change the user made
 * @param editable false renders the layout without drag, resize, close or move-menu controls
 */
export function createDock({
  root,
  resolve,
  required = [],
  title = (pane) => pane,
  closable = () => false,
  onClose = () => {},
  onChange = null,
  editable = true,
}: DockOptions) {
  let tree: model.DockTree = null;
  let focusedPane: string | null = null;

  function syncFocus() {
    const boxes = [...root.querySelectorAll<HTMLElement>('.dock-leaf')];
    // Follow the pane across moves; if its tab is hidden or closed, focus a visible pane.
    const focused =
      boxes.find((box) => box.dataset.pane === focusedPane) ??
      boxes.find((box) => (box.dataset.panes ?? '').split(' ').includes(focusedPane ?? '')) ??
      boxes[0];
    focusedPane = focused?.dataset.pane ?? null;
    for (const box of boxes) box.classList.toggle('focused', box === focused);
  }

  function focusFromEvent(event: Event) {
    const box = event.target instanceof Element ? event.target.closest<HTMLElement>('.dock-leaf') : null;
    if (!box || !root.contains(box)) return;
    focusedPane = box.dataset.pane ?? null;
    syncFocus();
  }

  // Viewport gestures and panel controls can stop propagation at the target.
  root.addEventListener('pointerdown', focusFromEvent, true);
  root.addEventListener('focusin', focusFromEvent, true);

  //: Normalized once, here, rather than at each of the three use sites. Passing a function
  //: where a list was expected threw `required is not iterable` from inside reconcile,
  //: which -- because this is called during module evaluation -- aborted the rest of
  //: app.ts and left the page with no dock, no selection wiring and no host connection.
  const requiredPanes = () => (typeof required === 'function' ? required() : required);

  //: Reconcile before rendering, every time. The model is the caller's to hold and may
  //: name a viewport pane that has since been closed -- rendering that leaf would put
  //: an empty box on screen with a splitter beside it.
  function reconcile(next: model.DockTree): model.DockTree {
    const present = requiredPanes().filter((pane) => resolve(pane));
    const known = new Set(model.panes(next ?? null).filter((pane) => resolve(pane)));
    for (const pane of present) known.add(pane);
    const kept = next ? model.deserialize(next, known) : null;
    return model.ensure(kept, present);
  }

  /**
   * Drag a pane by its grip and drop it against another.
   *
   * Deliberately not HTML5 drag-and-drop: that API cannot draw a live indicator without a
   * drag image, does not fire over a cross-origin <video>, and its drop targets would have
   * to be registered per pane on every re-render. Pointer capture is what the splitters
   * already use, and it works the same over a viewport as over a list.
   */
  function onGrab(pane: string, grip: HTMLElement, event: PointerEvent) {
    //: Left button only. A right-click on the grip should reach the context menu, and a
    //: middle-click should not start a drag that has no way to end.
    if (event.button !== 0) return;
    event.preventDefault();
    // Starting a possible drag cancels the browser's normal focus transfer.
    grip.focus({ preventScroll: true });
    //: Capture is an optimisation, not a requirement -- it keeps a drag that wanders off
    //: the grip steering it. It throws when the pointer is no longer active, which is a
    //: race a slow frame can lose, and losing it must not abandon the drag before it has
    //: started.
    try {
      grip.setPointerCapture(event.pointerId);
    } catch {
      /* the drag still works, it just stops tracking outside the grip */
    }
    grip.classList.add('dragging');
    document.body.classList.add('docking');
    let drop: ReturnType<typeof targetAt> = null;

    const move = (moved: PointerEvent) => {
      drop = targetAt(moved.clientX, moved.clientY, pane);
      if (drop) showIndicator(drop.rect, drop.edge);
      else hideIndicator();
    };
    const finish = (ended: PointerEvent) => {
      grip.removeEventListener('pointermove', move);
      grip.classList.remove('dragging');
      document.body.classList.remove('docking');
      hideIndicator();
      //: Cancel means the gesture was taken away -- a system gesture, a lost pointer --
      //: so it must NOT dock. Release is the only commit.
      if (ended?.type === 'pointerup' && drop) {
        api.apply((tree) => model.dock(tree, pane, drop!.pane, drop!.edge));
      }
    };
    grip.addEventListener('pointermove', move);
    grip.addEventListener('pointerup', finish, { once: true });
    grip.addEventListener('pointercancel', finish, { once: true });
  }

  //: Against the whole layout rather than against another pane. A menu cannot express
  //: "which pane, which side of it" without a submenu, and any arrangement is reachable
  //: by repeating these four -- so the simpler set is not a lesser one.
  function onMenu(pane: string, event: MouseEvent) {
    openContextMenu({
      x: event.clientX,
      y: event.clientY,
      items: [
        { label: 'Move to left edge', run: () => api.move(pane, null, 'left') },
        { label: 'Move to right edge', run: () => api.move(pane, null, 'right') },
        { label: 'Move to top', run: () => api.move(pane, null, 'top') },
        { label: 'Move to bottom', run: () => api.move(pane, null, 'bottom') },
      ],
    });
  }

  const context: DockContext = {
    editable,
    resolve,
    title,
    closable,
    onClose,
    onGrab,
    onMenu,
    onSelect: (pane) => {
      focusedPane = pane;
      api.apply((tree) => model.setActive(tree, pane));
      syncFocus();
    },
    onResize: (path, sizes) => {
      //: The DOM already shows this -- the drag wrote it. Update the model WITHOUT
      //: re-rendering, or every resize would rebuild the tree and move the video for a
      //: change that is already on screen.
      tree = model.resize(tree, path, sizes);
      if (onChange) onChange(tree);
    },
  };

  function render() {
    if (!tree) {
      root.replaceChildren();
      focusedPane = null;
      return;
    }
    //: One synchronous replaceChildren, as relayout() does. Every pane element is moved
    //: out of the old tree and into the new one inside this single call.
    root.replaceChildren(build(tree, [], context));
    syncFocus();
  }

  const api = {
    /** Replace the layout and redraw. */
    set(next: model.DockTree) {
      tree = reconcile(next);
      render();
      return tree;
    },
    /** The current tree. Treat as immutable; every model operation returns a new one. */
    get() {
      return tree;
    },
    /** Apply a model operation, redraw, and report the change. */
    apply(operation: (tree: model.DockTree) => model.DockTree) {
      //: Compared BEFORE reconciling, which is the whole point. Reference equality is the
      //: model's own no-op signal -- dropping a pane on itself, an unknown edge, a release
      //: over nothing all return the tree they were given. Reconcile does not preserve it:
      //: deserialize and ensure rebuild every node, so a proposal compared after them is
      //: never equal and the guard never fired. Every aborted drag re-rendered the whole
      //: dock and reparented the live video for a layout that had not changed.
      const proposed = operation(tree);
      if (proposed === tree) return tree;
      const next = reconcile(proposed);
      tree = next;
      render();
      if (onChange) onChange(tree);
      return tree;
    },
    /** Redraw without changing the layout -- after a viewport opens or closes. */
    refresh() {
      tree = reconcile(tree);
      render();
      return tree;
    },
    /**
     * Move a pane without a pointer.
     *
     * The only route to docking that can be driven from a keyboard, and the only one that
     * a unit test could reach -- the drag above needs a real pointer over a real box.
     */
    move(pane: string, target: string | null, edge: model.DockEdge): model.DockTree {
      return api.apply((current) => model.dock(current, pane, target, edge));
    },
  };
  return api;
}
