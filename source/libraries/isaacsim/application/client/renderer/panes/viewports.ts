// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import type { Capabilities, ViewportSource } from '../contracts.js';
import type { Availability } from './menubar.js';
type ManagedPane = ReturnType<typeof createManagedViewport>;
import * as state from './../state.js';
import * as dock from './../dock.js';
import { create as createManagedViewport } from './managed-viewport.js';
import { mount as mountSourcePicker } from './viewport-source-picker.js';

//: Keys a focused viewport consumes. Held here rather than in viewport.ts so the routing
//: decision -- "is this key ours?" -- is made once, before anything is steered.
//:
//: Must list every key the viewport acts on, including the ones bound elsewhere: this set
//: is checked BEFORE the handler runs, so a key missing here never reaches it. Adding the
//: vertical pair and F to their own tables left them dead for exactly that reason -- the
//: bindings were right and the key never arrived.
const NAVIGATION_KEYS = new Set(['w', 'a', 's', 'd', 'q', 'e', 'c', ' ', 'f']);

//: Shown in every viewport while a scene switch is in progress. Phrased like the startup
//: phases it shares a placeholder with -- about the wait, not the internals -- because it
//: is the same wait: `warehouse_carter.usda` composes remote references and takes about
//: fifty seconds, and a blank pane for that long reads as a fault.
const SCENE_LOADING_LABEL = 'Loading scene…';

/**
 * Should this keystroke steer the focused viewport?
 *
 * Pure and exported so the routing rule can be tested without a DOM. The text-entry check
 * is the one that matters: typing "was" in the stage filter must filter, not fly the
 * camera, and a viewport that quietly eats keystrokes meant for a text field is far worse
 * than one that ignores a shortcut.
 */
export function routesToViewport(event: KeyboardEvent) {
  if (!event || typeof event.key !== 'string') return false;
  if (!NAVIGATION_KEYS.has(event.key.toLowerCase())) return false;
  // Modified keys belong to menus and the OS, not to navigation.
  if (event.ctrlKey || event.metaKey || event.altKey) return false;
  const target = event.target as HTMLElement | null;
  if (!target) return true;
  if (target.isContentEditable) return false;
  return !['INPUT', 'TEXTAREA', 'SELECT', 'BUTTON'].includes(target.tagName);
}

/** Describe whether another viewport can be opened. */
export function addViewportHint(slots: number, full: boolean) {
  if (!slots) return 'No viewport renderer on this host';
  if (!full) return 'Open another viewport';
  return `All ${slots} available viewports are open.`;
}

/** Number of renderer outputs the host can provide. */
export function viewportCapacity(capabilities: Capabilities | null) {
  return capabilities?.view_capacity === null && capabilities?.renderer ? Infinity : (capabilities?.view_capacity ?? 0);
}

/**
 * Mount the managed viewport panes in `root`. When host capabilities arrive while no pane is
 * open, one pane opens per `initialSources` id.
 *
 * `onCapacity` hears whether another viewport can be opened after every open, close and
 * capability change.
 */
export function mount(
  root = document,
  {
    onCapacity = () => {},
    initialSources = [],
  }: { onCapacity?(value: Availability): void; initialSources?: readonly string[] } = {},
) {
  const sourcePicker = mountSourcePicker(root, { onOpen: openSource });
  let nextManagedIndex = 1_000_000;

  // Pane indices stay stable as tabs move and close; source panes have independent indices.
  const open: ManagedPane[] = [];
  //: Slots currently behind another pane's tab. Kept here because focus and keyboard
  //: routing are this module's job, and both have to know: a hidden viewport must not be
  //: the one W/A/S/D steers.
  const hidden = new Set<number>();
  const tabbedAway = new Set<number>();
  root.addEventListener('visibilitychange', () => {
    for (const viewport of open) setPaneVisible(viewport.index, !tabbedAway.has(viewport.index));
  });
  let capabilities: Capabilities | null = null;
  // How the dock finds a viewport's element. Registered rather than imported the other way
  // round: this module already asks the dock to place a pane, and two modules importing
  // each other would be a cycle. Both are read on every reconcile, so neither may be a
  // snapshot -- `open` is mutated in place by openViewport and closeViewport.
  dock.registerViewports({
    element: (slot) => open.find((viewport) => viewport.index === slot)?.element ?? null,
    slots: () => open.map((viewport) => viewport.index),
    title: (slot) => open.find((viewport) => viewport.index === slot)?.title ?? null,
    setVisible: setPaneVisible,
    //: Refusing to close the last viewport is what keeps the window from having no
    //: viewport at all and no way back -- the same rule the pane's own control enforced
    //: before the tab took it over.
    closable: (slot) => open.length > 1 && open.some((entry) => entry.index === slot),
    close: (slot) => {
      const viewport = open.find((entry) => entry.index === slot);
      if (viewport) closeViewport(viewport);
    },
  });

  /**
   * Follow a viewport being tabbed away or brought back.
   *
   * Hiding RELEASES the host slot rather than merely covering the pane. A hidden viewport
   * that kept its stream would go on costing a render and a stream connection for a picture
   * nobody can see.
   *
   * Revealing is exactly the open path, because after a release that is what it is.
   */
  function setPaneVisible(slot: number, visible: boolean) {
    const viewport = open.find((entry) => entry.index === slot);
    if (!viewport) return;
    if (visible) tabbedAway.delete(slot);
    else tabbedAway.add(slot);
    visible = visible && !root.hidden;
    if (visible) hidden.delete(slot);
    else hidden.add(slot);
    //: Hand focus to something visible before anything else happens. The focus ring, the
    //: status bar's transport readout and keyboard routing all follow it, and all three
    //: were describing a pane behind a tab.
    if (!visible && state.get('focusedView') === slot) {
      const next = open.find((entry) => !hidden.has(entry.index));
      if (next) state.set('focusedView', next.index);
    }
    viewport.setVisible(visible);
  }

  function slotCount() {
    return viewportCapacity(capabilities);
  }

  /**
   * The viewport keys and navigation reach.
   *
   * Never one that is hidden behind a tab. Focus does not follow docking -- tabbing a
   * pane away leaves it focused -- so without this the arrow keys steered a viewport the
   * user could not see while that pane's rendering was suspended.
   */
  function focused() {
    const index = state.get('focusedView');
    const wanted = open.find((viewport) => viewport.index === index);
    if (wanted && !hidden.has(wanted.index)) return wanted;
    return open.find((viewport) => !hidden.has(viewport.index)) ?? wanted ?? open[0] ?? null;
  }

  function firstFreeSlot() {
    for (let slot = 0; slot < slotCount(); slot += 1) {
      if (!open.some((viewport) => viewport.index === slot)) return slot;
    }
    return null;
  }

  /** Update menu availability, dock tabs, and focus after pane changes. */
  function relayout() {
    // The close control lives on the tab now, and the dock reads `closable` as it
    // renders -- so refreshing IS how the last viewport loses its X.
    dock.refresh();
    // Reported from here because relayout runs on every open, close and capability
    // republish -- which is exactly the set of things that can change the answer.
    onCapacity(capacity());
    updateFocusRing();
  }

  function updateFocusRing() {
    const active = focused();
    for (const viewport of open) viewport.setFocused(viewport === active);
  }

  function openViewport(slot: number) {
    const renderer = capabilities?.renderer;
    if (!renderer || !capabilities) return null;
    const source = capabilities.viewport_sources.find(
      (entry) => entry.id === renderer || entry.id === `${renderer}:${slot}`,
    );
    if (!source) return null;
    return addPane(slot, { ...source, label: dock.viewportLabel(slot) });
  }

  function addPane(index: number, source: ViewportSource) {
    const viewport = createManagedViewport(index, source);
    open.push(viewport);
    dock.openPane(index);
    relayout();
    state.set('focusedView', index);
    if (root.hidden) setPaneVisible(index, true);
    return viewport;
  }

  function closeViewport(viewport: ManagedPane) {
    if (!viewport || open.length <= 1) return;
    const position = open.indexOf(viewport);
    if (position < 0) return;
    open.splice(position, 1);
    hidden.delete(viewport.index);
    tabbedAway.delete(viewport.index);
    viewport.dispose();
    dock.closePane(viewport.index);
    relayout();
    // Focus has to land somewhere, or keys would route to a viewport that is gone.
    state.set('focusedView', open[Math.min(position, open.length - 1)]!.index);
  }

  function openSource(sourceId: string) {
    // Renderer panes use the same numbering whether opened from the menu or source picker.
    if (sourceId === capabilities?.renderer) return openNext();
    const source = capabilities?.viewport_sources?.find((entry) => entry.id === sourceId);
    if (!source) return false;
    addPane(nextManagedIndex++, source);
    return true;
  }

  /**
   * Open the next free slot. Available from both menus.
   *
   * Reports whether it did, because a native menu click can race a capacity update.
   * The caller can then explain why no slot was available.
   */
  function openNext() {
    const slot = firstFreeSlot();
    if (slot === null) return false;
    return Boolean(openViewport(slot));
  }

  /** Availability and explanations for the page and native menu. */
  function capacity() {
    const slots = slotCount();
    const full = firstFreeSlot() === null;
    //: `short` is the reason another one CANNOT be opened, so it is empty when one can.
    //: Filling it either way produced an unavailable reason alongside canOpen=true, which is
    //: only harmless while every caller happens to check canOpen first.
    let short = '';
    if (full) short = addViewportHint(slots, full);
    return { canOpen: !full, hint: addViewportHint(slots, full), short };
  }

  // -- keyboard routing ------------------------------------------------------
  //
  // Keys reach only the focused viewport. Typing in the stage filter must never fly the
  // camera, so anything with a text-entry target is left alone.

  const flightModifiers = (event: KeyboardEvent) => ({ sprint: event.shiftKey, crawl: event.altKey });

  document.addEventListener('keydown', (event) => {
    if (!routesToViewport(event)) return;
    const viewport = focused();
    if (!viewport) return;
    // `event.repeat` is the OS auto-repeat, and flight does not want it: the key is
    // already held and the loop is already spending time. Acting on repeats is what made
    // navigation feel slow -- nothing moved for the ~500ms repeat delay, then it lurched.
    if (event.repeat) {
      event.preventDefault();
      return;
    }
    const key = event.key.toLowerCase();
    // F frames the selection, as it does in sim_viewer_omniui. Ungated on the right
    // button: it is a single action rather than a velocity, so requiring flight mode to
    // reach it would only hide it.
    if (key === 'f') {
      viewport.frameSelection();
      event.preventDefault();
      return;
    }
    if (viewport.keyDown(key, flightModifiers(event))) {
      event.preventDefault();
    }
  });

  document.addEventListener('keyup', (event) => {
    const viewport = focused();
    if (!viewport) return;
    // Not gated on `routesToViewport`: a key pressed over the viewport and released after
    // the pointer moved to a text field must still stop the camera. Releasing a key the
    // viewport does not know is harmless.
    if (viewport.keyUp(event.key.toLowerCase(), flightModifiers(event))) {
      event.preventDefault();
    }
  });

  // A window that loses focus never delivers the key-up, so the camera would fly on
  // forever. omniui clears its held set on the same event, for the same reason.
  window.addEventListener('blur', () => {
    // The whole mode, not just the keys: a window that loses focus with the right button
    // still down never sees the pointerup either, so the gate would stay open and the
    // next W would fly with no button held.
    for (const viewport of open) viewport.endFlightMode();
  });

  state.subscribe('focusedView', updateFocusRing);

  state.subscribe('host', ({ status, detail }) => {
    if (status !== 'starting') return;
    for (const viewport of open) viewport.setWaiting(detail);
  });

  state.subscribe('scene', (scene) => {
    if (!scene?.loading) return;
    for (const viewport of open) {
      viewport.setWaiting(SCENE_LOADING_LABEL);
      viewport.bind(null).catch((error) => state.fail('viewport', error));
    }
  });

  state.subscribe('sim', (sim) => {
    if (
      sim?.viewport_sources &&
      capabilities &&
      JSON.stringify(sim.viewport_sources) !== JSON.stringify(capabilities.viewport_sources)
    ) {
      state.set('capabilities', { ...capabilities, viewport_sources: sim.viewport_sources });
    }
  });

  state.subscribe('capabilities', (next) => {
    capabilities = next;
    if (!open.length && capabilities && initialSources.length) {
      initialSources.forEach((id, index) => {
        const source = next!.viewport_sources.find((entry) => entry.id === id);
        if (source) addPane(index, source);
        else state.fail('viewport', new Error(`Unavailable viewport source: ${id}`));
      });
    }
    if (!open.length && slotCount()) openViewport(0);
    for (const viewport of open) {
      viewport.bind(hidden.has(viewport.index) ? null : capabilities).catch((error) => state.fail('viewport', error));
    }
    relayout();
  });

  return { open: openNext, openSource, chooseSource: sourcePicker.open, capacity };
}
