// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// One viewport's camera: pointer and keyboard gestures in, coalesced camera operations out.
//
// Split out of `viewport.ts` alongside the transport controller. Nothing here knows which
// transport is showing: it is handed the surface the picture is painted on, and measures
// clicks against that.

import type { CameraOperations, CameraLock, PickRequest, PickResult, Vector3 } from '../api-contracts.js';
import { errorCode, errorMessage } from '../errors.js';
import type { CameraRead } from '../api.js';
import type { WorldContext } from '../host-client.js';
type Gesture = 'orbit' | 'pan' | 'dolly' | 'look' | null;
export interface FlightModifiers {
  sprint?: boolean;
  crawl?: boolean;
}
interface CameraDrag {
  gesture: Gesture;
  button: number;
  x: number;
  y: number;
  movedPx: number;
  pointerId: number;
  selectionMode: SelectionMode | null;
  marquee?: {
    mode: SelectionMode;
    start: Point;
    bounds: Bounds;
    target: Surface;
    selection: readonly string[];
    generation: number | undefined;
  };
}
interface Surface extends HTMLElement {
  width: number;
  height: number;
  videoWidth?: number;
  videoHeight?: number;
}
interface Navigation {
  camera(operations: CameraOperations, view: number): Promise<CameraLock>;
  cameraState(view: number, read?: CameraRead): Promise<CameraLock>;
  pick?(view: number | string, point: PickRequest): Promise<PickResult>;
  //: Point clicks for the application rather than selection. Takes precedence over `pick` for point clicks;
  //: region picks still use `pick`, so services providing `click` leave region picking disabled.
  click?(view: number | string, point: { x: number; y: number }): Promise<void>;
}
export interface CameraOptions {
  index: number | string;
  focusIndex?: number;
  element: HTMLElement;
  imageCanvas: HTMLCanvasElement;
  video?: HTMLVideoElement | null;
  canvas?: HTMLCanvasElement | null;
  lockButton: HTMLButtonElement;
  cameraSelect?: HTMLSelectElement;
  navigation?: Navigation;
  marquee?: ReturnType<typeof createMarqueeOverlay> | null;
}

import * as api from './../api.js';
import * as state from './../state.js';
import * as selection from './../selection.js';
import { icon } from './../icons.js';
import {
  contentBounds,
  marqueeMode,
  marqueeRegion,
  mergeSelection,
  type createMarqueeOverlay,
  type SelectionMode,
  type Point,
  type Bounds,
} from './viewport-selection.js';

//: Degrees of orbit per pixel dragged.
const ORBIT_DEG_PER_PX = 0.3;
//: Dolly is exponential in the drag distance, so it feels the same at any distance.
const DOLLY_PER_PX = 0.005;
const DOLLY_PER_WHEEL = 0.0015;

//: Flight speed in world units per second, matching sim_viewer_omniui's
//: DEFAULT_FLY_SPEED. Absolute rather than a fraction of the framing distance, because
//: that is the semantics omniui uses and two apps over one scene should agree.
//:
//: ovui defaults to 1.0, "which crosses the tower scene's ground plane in about twelve
//: seconds"; 6.0 is the speed the scenes are actually navigable at.
const FLY_SPEED_UNITS_PER_SECOND = 6.0;

//: Sprint and crawl, as ovui's FlightModeKeyboard does it (SPEED_SHIFT / SPEED_CTRL).
//:
//: Alt, not Ctrl, for the slow one. omniui uses Ctrl, but this client also runs as a web
//: UI and Ctrl+W closes a browser tab -- a shortcut the page cannot preventDefault. So a
//: user crawling forward would lose the tab. Alt is the deliberate deviation; the rest of
//: the table matches.
const FLY_SPRINT = 2.0;
const FLY_CRAWL = 0.5;

//: A single frame can be arbitrarily long -- a background tab, a scene load, a stalled
//: render step -- and multiplying speed by that gap teleports the camera. Clamped to a
//: generous frame rather than a plausible one, so ordinary jank still moves smoothly.
const MAX_FLIGHT_STEP_SECONDS = 0.1;

//: Maximum pointer travel for a point pick rather than a rectangle selection.
const CLICK_SLOP_PX = 4;

/** Camera gestures never pick, even when released without moving. */
export function pickAction({ gesture, movedPx, button = 0 }: { gesture: Gesture; movedPx: number; button?: number }) {
  if (button !== 0 || gesture !== null) return 'navigate';
  return movedPx <= CLICK_SLOP_PX ? 'pick' : 'navigate';
}

/** Kit-style camera bindings leave plain and Shift/Ctrl/Cmd left drags for selection. */
export function gestureFor(event: Pick<MouseEvent, 'button' | 'shiftKey' | 'altKey' | 'ctrlKey' | 'metaKey'>): Gesture {
  if (event.button === 1) return 'pan';
  if (event.button === 0 && event.altKey) return 'orbit';
  if (event.button === 2) return event.altKey ? 'dolly' : 'look';
  return null;
}

/**
 * Where a click landed in the RENDERED FRAME, normalized, or null if it missed it.
 *
 * The surfaces are `object-fit: contain`, so the frame is letterboxed inside the pane
 * whenever their aspect ratios differ -- and they usually do, because the render product
 * has a fixed resolution while the pane is whatever the user dragged the splitters to.
 * Dividing by the pane's box would therefore hand the host a point several percent away
 * from the pixel the user clicked, silently, and worst at the edges.
 *
 * A click in the letterbox bars returns null. Those bars are not part of the image, so
 * there is nothing there to pick, and clamping would select whatever is nearest the edge
 * instead -- an answer the user did not ask for.
 *
 * @param point Client coordinates of the click.
 * @param box Surface bounds.
 * @param content Natural size of the frame.
 * @returns Normalized to the frame, or null.
 */
export function contentPoint(
  point: { x: number; y: number },
  box: Pick<DOMRect, 'left' | 'top' | 'width' | 'height'>,
  content: { width: number; height: number },
) {
  if (!content || !(content.width > 0) || !(content.height > 0) || !(box.width > 0) || !(box.height > 0)) return null;
  const scale = Math.min(box.width / content.width, box.height / content.height);
  const drawnWidth = content.width * scale;
  const drawnHeight = content.height * scale;
  const x = (point.x - (box.left + (box.width - drawnWidth) / 2)) / drawnWidth;
  const y = (point.y - (box.top + (box.height - drawnHeight) / 2)) / drawnHeight;
  if (x < 0 || x > 1 || y < 0 || y > 1) return null;
  return { x, y };
}

//: Pick failures that are not worth telling the user about. Both are ordinary states of
//: a viewport rather than faults, and both are self-correcting on the next click.
const TRANSIENT_PICK_CODES = ['pick_superseded', 'no_frame'];

/**
 * Whether a failed pick is worth showing.
 *
 * `pick_superseded` is the provider refusing a frame it has already moved past, which is
 * every pick while the simulation plays. `no_frame` is a viewport that has not presented
 * anything yet, which is every click during the seconds after launch. Neither means
 * anything is broken, and a banner for either would be permanently on screen for reasons
 * the user cannot act on.
 *
 * @param error Whatever the request rejected with.
 */
export function pickFailure(error: unknown) {
  const text = errorCode(error) ?? errorMessage(error);
  return TRANSIENT_PICK_CODES.some((code) => text.includes(code)) ? 'ignore' : 'report';
}

/**
 * The simulation whose replacement would explain a failed camera-state read, or null if none would.
 *
 * Stop replaces the world while a read can still be in flight. The host then answers for a simulation that is gone or
 * still loading (`NOT_FOUND`, `UNAVAILABLE`, `reloading`), or the client abandons the read (`AbortError`). Such a
 * failure concerns the simulation the read addressed; a read abandoned before it discovered one concerns the simulation
 * known when it started. It is excused only if, on the connection and session the read started on, the client confirms
 * that simulation replaced: Stop for it was accepted, a control action found it gone, or discovery named another
 * simulation. Failures of reads sent to the current simulation, and any failure across a new connection or session, are
 * reported.
 */
function replaceableSimulation(error: unknown, read: CameraRead, started: WorldContext) {
  const abandoned = error instanceof DOMException && error.name === 'AbortError';
  const code = errorCode(error);
  if (!abandoned && code !== 'reloading' && code !== 'UNAVAILABLE' && code !== 'NOT_FOUND') return null;
  return read.simulationId ?? (abandoned ? started.simulation : null);
}

/**
 * Drive one viewport's camera from its surfaces.
 *
 * @param options
 * @param options.index View slot this pane is bound to.
 * @param options.element The pane, for focus.
 * @param options.imageCanvas The decoded image surface.
 * @param options.lockButton Navigation-lock control.
 */
/**
 * Fold one gesture's operations into whatever has not been sent yet.
 *
 * Navigation is coalesced onto an animation frame, so a fast drag arrives here many times
 * between flushes and the composition rule has to be right per operation. Orbit and pan
 * are displacements and ADD; dolly is a scale factor and MULTIPLIES. Adding two 1.1x
 * dollies would mean 2.2x rather than 1.21x, which reads as the camera lurching.
 *
 * Pure, and exported, because it is the one piece of `createCamera` that can be checked
 * without a DOM -- and the one whose rule a refactor could quietly get wrong.
 *
 * @param pending Unsent operations, or null.
 * @param operations This gesture's contribution.
 * @returns The new pending set.
 */
export function composeOperations(pending: CameraOperations | null, operations: CameraOperations): CameraOperations {
  const next = { ...(pending ?? {}) };
  if (operations.orbit) {
    next.orbit = [(next.orbit?.[0] ?? 0) + operations.orbit[0], (next.orbit?.[1] ?? 0) + operations.orbit[1]];
  }
  if (operations.look) {
    next.look = [(next.look?.[0] ?? 0) + operations.look[0], (next.look?.[1] ?? 0) + operations.look[1]];
  }
  if (operations.pan) {
    next.pan = [(next.pan?.[0] ?? 0) + operations.pan[0], (next.pan?.[1] ?? 0) + operations.pan[1]];
  }
  // Dolly composes by multiplication, not addition -- it is a scale factor.
  if (operations.dolly) next.dolly = (next.dolly ?? 1) * operations.dolly;
  // Flight is a world-space displacement, so it ADDS, like pan. Several frames of held
  // keys between one flush and the next must arrive as the distance actually travelled.
  if (operations.fly) {
    next.fly = [
      (next.fly?.[0] ?? 0) + operations.fly[0],
      (next.fly?.[1] ?? 0) + operations.fly[1],
      (next.fly?.[2] ?? 0) + operations.fly[2],
    ];
  }
  return next;
}

/** The flight keys, and which camera axis each drives. */
export const FLIGHT_KEYS: Readonly<Record<string, readonly ['right' | 'up' | 'forward', number]>> = Object.freeze({
  w: ['forward', 1],
  s: ['forward', -1],
  d: ['right', 1],
  a: ['right', -1],
  // Space/C are omniui's vertical pair, and E/Q are kept beside them rather than dropped.
  // ovui tracks Q/E but reserves them for roll it has not implemented ("no roll yet"), so
  // adopting its table verbatim would have taken rise and fall away from this viewport
  // and given nothing back. They alias the same axis: a user arriving from omniui reaches
  // for Space, a user of this app reaches for Q, and both get what they expect.
  ' ': ['up', 1],
  c: ['up', -1],
  q: ['up', 1],
  e: ['up', -1],
});

/**
 * World-space displacement for one frame of held flight keys.
 *
 * Pure, and exported, because this is the whole rule: which keys are down, for how long,
 * and how fast. Everything around it is DOM plumbing.
 *
 * Opposed keys cancel rather than fighting -- holding A and D is a user who has not let
 * go yet, not a request to jitter.
 *
 * @param held Lowercased keys currently down.
 * @param seconds Elapsed time since the last flight frame.
 * @param modifiers
 * @param modifiers.sprint Shift: double speed.
 * @param modifiers.crawl Alt: half speed.
 * @param speed Base units per second.
 * @returns `[right, up, forward]`, or null when still.
 */
export function flightStep(
  held: ReadonlySet<string>,
  seconds: number,
  { sprint = false, crawl = false }: FlightModifiers = {},
  speed = FLY_SPEED_UNITS_PER_SECOND,
) {
  if (!held || held.size === 0) return null;
  const step = Math.min(Math.max(seconds, 0), MAX_FLIGHT_STEP_SECONDS);
  if (step <= 0) return null;
  const axes = { right: 0, up: 0, forward: 0 };
  let moving = false;
  for (const key of held) {
    const binding = FLIGHT_KEYS[key];
    if (!binding) continue;
    axes[binding[0]] += binding[1];
    moving = true;
  }
  if (!moving) return null;
  // Clamped per axis, because E and Space are ALIASES for the same direction rather than
  // two contributions to it. Summing them flew up at double speed, which a user holding
  // both out of habit did not ask for. Opposed keys still cancel: they sum to zero first,
  // and zero clamps to zero.
  const unit = (value: number) => Math.max(-1, Math.min(1, value));
  // Sprint wins when both are held, as ovui does -- it checks Shift first.
  const scale = (sprint ? FLY_SPRINT : crawl ? FLY_CRAWL : 1) * speed * step;
  const fly: Vector3 = [unit(axes.right) * scale, unit(axes.up) * scale, unit(axes.forward) * scale];
  return fly.some((value) => value !== 0) ? fly : null;
}

/**
 * What one frame of a drag asks the camera to do.
 *
 * Pure and exported so the mapping can be tested without a DOM -- it was a bare `else`
 * inside the pointer handler, which was safe only while every tracked button had a
 * gesture. When an unmodified left button became the PICK -- tracked for its travel but
 * navigating nothing -- that default turned every click-drag into a zoom. A gesture this
 * function does not recognise now moves nothing.
 *
 * @param gesture 'orbit' | 'pan' | 'dolly' | null.
 * @param dx Pointer movement since the last frame, in pixels.
 * @param dy Same, vertically.
 * @param width Surface width, for the pan fractions.
 * @param height Surface height.
 * @returns Operations to accumulate, or null to move nothing.
 */
export function dragOperations(
  gesture: Gesture,
  dx: number,
  dy: number,
  width: number,
  height: number,
): CameraOperations | null {
  if (gesture === 'orbit') {
    // Dragging right swings the camera left, so the scene follows the pointer.
    return { orbit: [-dx * ORBIT_DEG_PER_PX, dy * ORBIT_DEG_PER_PX] };
  }
  if (gesture === 'look') {
    // The SAME signs as orbit, on both axes. That is the rule, and it is worth stating
    // because it was got wrong twice: first mirrored on the horizontal, then left
    // mirrored on the vertical after the horizontal was fixed.
    //
    // A drag should read the same way whichever gesture is bound to it -- the scene
    // sweeps with the pointer either way. What differs between orbit and look is which
    // end moves, the eye or the target, not which direction the mouse means. Splitting
    // the signs makes one of the two feel inverted the moment a user switches between
    // them, and they are one modifier apart.
    return { look: [-dx * ORBIT_DEG_PER_PX, dy * ORBIT_DEG_PER_PX] };
  }
  if (gesture === 'pan') return { pan: [dx / width, dy / height] };
  if (gesture === 'dolly') return { dolly: Math.exp(dy * DOLLY_PER_PX) };
  return null;
}

export function createCamera({
  index,
  focusIndex,
  element,
  imageCanvas,
  video = null,
  canvas = null,
  lockButton,
  cameraSelect,
  navigation = api,
  marquee = null,
}: CameraOptions) {
  const focusedIndex = focusIndex ?? (typeof index === 'number' ? index : undefined);
  if (focusedIndex === undefined) throw new Error('Managed cameras require a numeric focusIndex');
  const viewIndex = typeof index === 'number' ? index : focusedIndex;
  /** Accumulated, unsent navigation. Flushed on the next animation frame. */
  let pending: CameraOperations | null = null;
  let inFlight = false;
  let scheduled = false;
  let drag: CameraDrag | null = null;
  // Client-owned navigation preference for this viewport.
  let locked = false;
  //: Whether the switch has anything to act on -- true only while a SCENE camera is bound.
  //: It changes as the user switches cameras, which is why the button is redrawn from
  //: every camera-state refresh rather than only when it is clicked.
  let lockable = false;
  let disposed = false;
  /** Flight keys currently down, and the loop that spends them. */
  const held = new Set<string>();
  let flightFrame: number | null = null;
  let lastFlightAt = 0;
  //: Whether the right button is down. Flight is modal on it, as omniui's is.
  let flightGate = false;
  let sprinting = false;
  let crawling = false;
  let enabled = true;
  let pickingEnabled = true;
  let regionEnabled = false;
  let pickGeneration = 0;

  // -- sending ---------------------------------------------------------------

  function accumulate(operations: CameraOperations) {
    if (!mayNavigate()) return;
    pending = composeOperations(pending, operations);
    schedule();
  }

  function schedule() {
    if (scheduled) return;
    scheduled = true;
    requestAnimationFrame(flush);
  }

  async function flush() {
    scheduled = false;
    if (disposed || inFlight || !pending) return;
    if (!mayNavigate()) {
      pending = null;
      return;
    }
    const operations = pending;
    pending = null;
    inFlight = true;
    try {
      applyState(await navigation.camera(operations, viewIndex));
      state.clearError('camera');
    } catch (error) {
      navigationFailed(error);
    } finally {
      inFlight = false;
      // Input accumulated while the write was publishing. Drain it immediately;
      // another animation-frame wait would halve navigation throughput at frame-rate acknowledgements.
      if (pending && !scheduled) void flush();
    }
  }

  function navigationFailed(error: unknown) {
    const code = errorCode(error);
    if (code === 'reloading' || code === 'UNAVAILABLE' || code === 'NOT_FOUND') {
      // A replaced world invalidates the whole gesture, including movement queued while its write was pending.
      pending = null;
      endFlightMode();
    } else if (code === 'navigation_locked') {
      state.report('camera', errorMessage(error));
      pending = null;
    } else {
      state.fail('camera', error);
    }
  }

  function applyState(camera: CameraLock) {
    if (disposed) return;
    locked = camera.locked === true;
    lockable = camera.lockable === true;
    lockButton.replaceChildren(icon(locked ? 'lock-closed' : 'lock-open'));
    syncLockEnabled();
  }

  // -- input -----------------------------------------------------------------

  // Pointer down anywhere in the pane focuses it, so navigation and keys go here next.
  //
  // CAPTURE phase, deliberately. The surfaces are children of this element and their own
  // pointerdown handler calls `claim`, which stops propagation to keep the gesture away
  // from anything else on the pane -- so a bubble-phase listener here never saw a click that
  // landed on the picture, which is most of the pane. Clicking a second viewport left the
  // focus ring on the first, and keys kept steering the pane you were no longer pointing
  // at. Capture runs on the way DOWN, before the child can stop anything.
  element.addEventListener(
    'pointerdown',
    (event) => {
      state.set('focusedView', focusedIndex);
      // Gizmos overlay the image. Camera gestures take priority over their handles;
      // capture on the displayed surface keeps subsequent moves on the camera path.
      if (!overGizmo(event) || !gestureFor(event)) return;
      const surface = [canvas, video, imageCanvas].find((target) => target && !target.hidden);
      if (surface) beginDrag(event, surface);
    },
    true,
  );

  function overGizmo(event: Event) {
    return (event.target as Element | null)?.closest?.('.transform-gizmo');
  }
  element.addEventListener('contextmenu', (event) => {
    if (overGizmo(event)) event.preventDefault();
  });
  element.addEventListener(
    'wheel',
    (event) => {
      if (overGizmo(event)) onWheel(event);
    },
    { capture: true, passive: false },
  );

  const surfaces: Surface[] = [imageCanvas, video, canvas].filter(
    (surface): surface is HTMLCanvasElement | HTMLVideoElement => surface !== null,
  );

  /**
   * Keep a gesture we are handling to ourselves.
   *
   * Surface listeners and the gizmo capture listener claim only gestures they handle.
   */
  function claim(event: Event) {
    event.preventDefault();
    event.stopPropagation();
  }

  function beginDrag(event: PointerEvent, target: Surface) {
    if (drag) return;
    // Gizmo handles own their pointer events; drags reaching the surface can select with any tool.
    const gesture = gestureFor(event);
    const mode = gesture ? null : marqueeMode(event, pickingEnabled);
    // Track selection clicks even though they have no camera gesture.
    if (!gesture && !mode) return;
    claim(event);
    // Pointer navigation reclaims keyboard focus from toolbar controls.
    target.focus?.({ preventScroll: true });
    if (!enabled && !mode) return;
    // Alt+RMB dollies; only RMB look opens flight mode.
    if (gesture === 'look' && mayNavigate()) flightGate = true;
    drag = {
      gesture,
      button: event.button,
      x: event.clientX,
      y: event.clientY,
      movedPx: 0,
      pointerId: event.pointerId,
      selectionMode: mode,
    };
    pickGeneration++;
    if (mode && regionEnabled) {
      const content = surfaceSize(target),
        box = target.getBoundingClientRect();
      const start = { x: event.clientX, y: event.clientY };
      const bounds = contentBounds(box, content);
      if (bounds && contentPoint(start, box, content)) {
        drag.marquee = {
          mode,
          start,
          bounds,
          target,
          selection: selection.get(),
          generation: state.get('sim')?.generation,
        };
      }
    }
    // Captured so a drag that leaves the surface keeps steering it, and so releasing
    // outside the window still ends the gesture.
    target.setPointerCapture(event.pointerId);
    if (gesture) {
      target.classList.add('navigating');
      if (mayNavigate()) state.set('navigating', gesture);
    }
  }

  for (const target of surfaces) {
    target.tabIndex = -1;
    target.addEventListener('pointerdown', (event) => beginDrag(event, target));

    target.addEventListener('pointermove', (event) => {
      if (!drag || event.pointerId !== drag.pointerId) return;
      event.stopPropagation();
      const dx = event.clientX - drag.x;
      const dy = event.clientY - drag.y;
      drag.x = event.clientX;
      drag.y = event.clientY;
      if (!dx && !dy) return;
      // Travel, not displacement: a drag that wanders and comes back is still a drag.
      drag.movedPx += Math.abs(dx) + Math.abs(dy);
      if (drag.marquee) {
        if (drag.movedPx > CLICK_SLOP_PX) {
          const { start, bounds } = drag.marquee;
          marquee?.show(marqueeRegion(start, { x: drag.x, y: drag.y }, bounds), bounds);
        }
        return;
      }
      const rect = target.getBoundingClientRect();
      const operations = dragOperations(drag.gesture, dx, dy, rect.width, rect.height);
      if (operations) accumulate(operations);
    });

    target.addEventListener('pointerup', endDrag);
    target.addEventListener('pointercancel', endDrag);
    target.addEventListener('lostpointercapture', (event) => {
      if (drag?.pointerId !== event.pointerId) return;
      pickGeneration++;
      clearDrag();
    });
    // Right-drag is a gesture here, so the menu would fire on every release.
    target.addEventListener('contextmenu', (event) => event.preventDefault());

    target.addEventListener('wheel', onWheel, { passive: false });
  }

  function onWheel(event: WheelEvent) {
    claim(event);
    if (!mayNavigate()) return;
    accumulate({ dolly: Math.exp(event.deltaY * DOLLY_PER_WHEEL) });
  }

  function surfaceSize(surface: Surface) {
    return typeof surface.videoWidth === 'number' && typeof surface.videoHeight === 'number'
      ? { width: surface.videoWidth, height: surface.videoHeight }
      : { width: surface.width, height: surface.height };
  }

  async function pickRegion(finished: CameraDrag, event: PointerEvent) {
    if (!finished.marquee) return;
    const { start, bounds, target, mode, selection: before, generation } = finished.marquee;
    const current = contentBounds(target.getBoundingClientRect(), surfaceSize(target));
    if (JSON.stringify(current) !== JSON.stringify(bounds)) return;
    const region = marqueeRegion(start, { x: event.clientX, y: event.clientY }, bounds);
    if (!region) return;
    const ticket = pickGeneration;
    try {
      if (!navigation.pick) throw new Error('Picking enabled without a pick service');
      const result = await navigation.pick(index, {
        ...region,
        maximum_hits: 4096,
        ...(typeof generation === 'number' ? { generation } : {}),
      });
      if (
        disposed ||
        ticket !== pickGeneration ||
        before !== selection.get() ||
        generation !== state.get('sim')?.generation
      )
        return;
      if (result.truncated) {
        state.report('pick', 'Too many prims in the rectangle. Draw a smaller rectangle; selection was kept.');
        return;
      }
      const paths = result.hits.map((hit) => {
        if (!hit.prim_path) throw new Error('A picked object has no USD prim path');
        return hit.prim_path;
      });
      selection.set(mergeSelection(before, paths, mode));
      state.clearError('pick');
    } catch (error) {
      if (!disposed && ticket === pickGeneration && pickFailure(error) !== 'ignore') state.fail('pick', error);
    }
  }

  /**
   * Select whatever is under a click.
   *
   * Nothing downstream needs changing: `selection.ts` is the single contract the stage
   * tree and the property pane already read, so a path put here lights up the row and
   * fills the inspector on its own.
   */
  async function pickAt(event: PointerEvent, mode: SelectionMode) {
    if (!pickingEnabled || disposed) return;
    const generation = ++pickGeneration;
    const before = selection.get();
    const surface = [canvas, video, imageCanvas].find((target) => target && !target.hidden);
    if (!surface) return;
    const content =
      'videoWidth' in surface
        ? { width: surface.videoWidth, height: surface.videoHeight }
        : { width: surface.width, height: surface.height };
    const point = contentPoint({ x: event.clientX, y: event.clientY }, surface.getBoundingClientRect(), content);
    // A click in the letterbox bars, or before any frame has arrived: nothing to ask about.
    if (!point) return;
    try {
      if (navigation.click) {
        await navigation.click(index, point);
        if (!disposed && generation === pickGeneration) state.clearError('pick');
        return;
      }
      if (!navigation.pick) throw new Error('Picking enabled without a pick service');
      const { hits } = await navigation.pick(index, point);
      if (disposed || generation !== pickGeneration || before !== selection.get()) return;
      // Cleared on ANY answer, not just a hit. Clicking empty space is a successful pick
      // that found nothing -- leaving a stale banner up through it meant the only way to
      // dismiss one was to click a prim, which is not something a user would guess.
      state.clearError('pick');
      const path = hits[0]?.prim_path;
      if (hits.length && !path) throw new Error('The picked object has no USD prim path');
      selection.set(mergeSelection(before, path ? [path] : [], mode));
    } catch (error) {
      if (disposed || generation !== pickGeneration) return;
      if (pickFailure(error) === 'ignore') return;
      state.fail('pick', error);
    }
  }

  function endDrag(event: PointerEvent) {
    if (!drag || event.pointerId !== drag.pointerId) return;
    event.stopPropagation();
    const finished = drag;
    clearDrag();
    if (event.type === 'pointercancel') {
      pickGeneration++;
      return;
    }
    if (finished.marquee && finished.movedPx > CLICK_SLOP_PX) pickRegion(finished, event);
    else if (finished.selectionMode && pickAction(finished) === 'pick') pickAt(event, finished.selectionMode);
  }

  function clearDrag() {
    if (!drag) return;
    const finished = drag;
    drag = null;
    marquee?.hide();
    if (finished.button === 2) {
      // Closing flight mode has to forget the keys too. omniui performs the same clear on
      // RMB release and calls it "no stuck velocity": a key still down when the mode ends
      // would otherwise fly the camera on with no way to stop but pressing it again.
      flightGate = false;
      releaseKeys();
    }
    for (const target of surfaces) {
      if (target.hasPointerCapture(finished.pointerId)) {
        target.releasePointerCapture(finished.pointerId);
      }
      target.classList.remove('navigating');
    }
    state.set('navigating', null);
  }

  lockButton.addEventListener('click', async () => {
    // `disabled` already stops the click; this guards the programmatic path too.
    if (disposed || !enabled || !lockable || (locked && !mayAuthorCamera())) return;
    try {
      // A plain toggle. No selection, no prim: the lock asks whether this viewport may
      // move the sensor it is bound to, and that question needs no target.
      applyState(await navigation.camera({ lock: !locked }, viewIndex));
      state.clearError('camera lock');
    } catch (error) {
      state.fail('camera lock', error);
    }
  });

  /** Translate from the keyboard. Returns false for a key this does not handle. */
  /**
   * Take a flight key down. Returns whether this viewport claims it.
   *
   * Claimed even while disabled, so a locked viewport swallows the key rather than
   * letting it fall through to the page.
   */
  function keyDown(key: string, modifiers: FlightModifiers = {}) {
    if (!(key in FLIGHT_KEYS)) return false;
    if (!mayNavigate()) return true;
    // Gated on the right button, as sim_viewer_omniui is: "RMB+WASD flies". Flight is
    // modal there, and the held button IS the mode indicator -- without it a key pressed
    // while attention moves elsewhere keeps flying with nothing on screen saying so.
    //
    // Claimed either way, so an ungated W does not fall through to the page. It simply
    // does not move the camera.
    if (!flightGate) return true;
    sprinting = Boolean(modifiers.sprint);
    crawling = Boolean(modifiers.crawl);
    if (!held.has(key)) {
      held.add(key);
      startFlying();
    }
    return true;
  }

  /** Let a flight key up. */
  function keyUp(key: string, modifiers: FlightModifiers = {}) {
    if (!(key in FLIGHT_KEYS)) return false;
    sprinting = Boolean(modifiers.sprint);
    crawling = Boolean(modifiers.crawl);
    // Claim the release only if this viewport was actually holding the key. Typing "was"
    // in the stage filter sends three key-ups for keys the camera never took -- the
    // key-downs were filtered by `routesToViewport` -- and reporting those as handled had
    // the caller call preventDefault on someone else's keystroke. Harmless today, since
    // text lands on keydown, but claiming an event you did not act on is how a viewport
    // starts quietly eating input meant for a text field.
    //
    // Deliberately NOT symmetric with `keyDown`, which claims a flight key even when the
    // gate is shut and nothing enters `held`. The rule is "claim what we act on", and the
    // two differ in what acting means: suppressing the page's own scroll on Space or W IS
    // the action on the way down, while a key-up has no default worth taking. So an
    // ungated press is claimed and its release is not, and after `releaseKeys` -- an RMB
    // release, or window blur -- the same is true of keys still physically held.
    if (!held.delete(key)) return false;
    if (held.size === 0) stopFlying();
    return true;
  }

  /**
   * Forget every held key.
   *
   * A viewport that loses focus mid-keypress never sees the key-up, so without this the
   * camera keeps flying after the user has moved on -- sim_viewer_omniui clears its held
   * set for the same reason, on focus loss and on RMB release.
   */
  function releaseKeys() {
    if (held.size === 0) return;
    held.clear();
    stopFlying();
  }

  /** Close flight mode outright: the window went away mid-gesture. */
  function endFlightMode() {
    flightGate = false;
    releaseKeys();
    pickGeneration++;
    clearDrag();
  }

  function startFlying() {
    if (flightFrame !== null) return;
    lastFlightAt = performance.now();
    const tick = () => {
      if (disposed || held.size === 0) {
        flightFrame = null;
        return;
      }
      const now = performance.now();
      const fly = flightStep(held, (now - lastFlightAt) / 1000, { sprint: sprinting, crawl: crawling });
      lastFlightAt = now;
      // Sent through the same coalescing path as a drag, so a frame's worth of flight
      // rides along with any orbit in flight rather than racing it.
      if (fly) accumulate({ fly });
      flightFrame = requestAnimationFrame(tick);
    };
    flightFrame = requestAnimationFrame(tick);
  }

  function stopFlying() {
    if (flightFrame === null) return;
    cancelAnimationFrame(flightFrame);
    flightFrame = null;
  }

  /**
   * Frame the current selection, as omniui's F does.
   *
   * A press, not a held key, so it does not belong in FLIGHT_KEYS: framing is one action
   * with an end, and repeating it while the key is down would fight the user.
   *
   * @returns Whether this viewport claimed the key.
   */
  function frameSelection() {
    if (!mayNavigate()) return true;
    const paths = selection.get();
    if (!paths.length) return true;
    navigation.camera({ frame: paths }, viewIndex).then(applyState).catch(navigationFailed);
    return true;
  }

  /** Refresh the camera pose while retaining this client's navigation lock. */
  function refresh() {
    const started = api.worldContext();
    const read: CameraRead = {};
    return navigation
      .cameraState(viewIndex, read)
      .then(applyState)
      .catch(async (error) => {
        const simulation = replaceableSimulation(error, read, started);
        if (simulation !== null && !api.wasReplaced(started, simulation)) {
          // A Stop of that simulation may still be in flight; its answer decides whether the read was overtaken.
          const stop = api.pendingStop(started, simulation);
          if (stop) {
            await stop;
            if (disposed) return;
          }
        }
        if (simulation === null || !api.wasReplaced(started, simulation)) state.fail('camera', error);
      });
  }

  function dispose() {
    stopFlying();
    disposed = true;
    clearDrag();
    unsubscribeScene();
    unsubscribeTool();
    unsubscribeCapabilities();
    unsubscribeSession();
    marquee?.dispose();
  }

  function mayAuthorCamera() {
    return state.get('capabilities')?.stage_writes === true && state.get('session')?.role === 'constructor';
  }

  function mayNavigate() {
    return enabled && (!lockable || (!locked && mayAuthorCamera()));
  }

  /** Reflect camera state, renderer availability, and permission changes in one place. */
  function syncLockEnabled() {
    if (disposed) return;
    const readOnly = !mayAuthorCamera();
    const cannotToggle = !lockable || (locked && readOnly);
    lockButton.hidden = !lockable;
    if (cameraSelect) {
      cameraSelect.title = lockable
        ? 'Choose another scene camera or a built-in viewport view'
        : 'Camera for this viewport. Bind a scene camera to lock its navigation';
    }
    lockButton.disabled = !enabled || cannotToggle;
    // Only bound scene cameras need authoring. A private camera remains navigable.
    const refusing = lockable && (locked || readOnly);
    lockButton.classList.toggle('locked', refusing);
    lockButton.classList.toggle('unavailable', cannotToggle);
    // Hidden without a bound scene camera; the camera selector's title says how to get a lock.
    lockButton.title = !lockable
      ? ''
      : readOnly
        ? !locked
          ? 'Lock navigation — this scene camera is read-only and cannot be moved'
          : state.get('capabilities')?.stage_writes === true
            ? 'Scene camera is read-only — the constructor role is required to move it'
            : 'Scene camera is read-only — this host does not allow scene edits'
        : locked
          ? 'Navigation locked — this viewport will not move the camera it is bound to'
          : 'Navigation unlocked — moving this camera moves it for every client';
    for (const surface of surfaces) surface.classList.toggle('locked', refusing);
    if (!mayNavigate()) {
      pending = null;
      if (drag?.gesture) clearDrag();
      releaseKeys();
    }
  }

  /** Enable interaction for ready outputs; the camera lock independently guards navigation. */
  function setEnabled(value: boolean, { picking = value, region = false } = {}) {
    enabled = Boolean(value);
    if (pickingEnabled && !picking) pickGeneration++;
    pickingEnabled = Boolean(picking);
    if (regionEnabled && !region) {
      pickGeneration++;
      if (drag?.marquee) clearDrag();
    }
    regionEnabled = Boolean(region);
    // Navigation and selection are independent backend capabilities. A state refresh
    // must not cancel an OpenGL drag or held flight keys merely because picking is unavailable.
    if (drag && (drag.gesture ? !enabled : !pickingEnabled)) clearDrag();
    syncLockEnabled();
    for (const target of surfaces) target.classList.toggle('navigation-disabled', !enabled);
    if (!enabled) pending = null;
  }

  const unsubscribeScene = state.subscribe(
    'sim',
    () => {
      pickGeneration++;
      clearDrag();
    },
    (sim) => sim?.generation,
  );
  const unsubscribeTool = state.subscribe('transformTool', () => {
    pickGeneration++;
    clearDrag();
  });
  const unsubscribeCapabilities = state.subscribe('capabilities', syncLockEnabled, (caps) => caps?.stage_writes);
  const unsubscribeSession = state.subscribe('session', syncLockEnabled, (session) => session?.role);
  element.addEventListener(
    'keydown',
    (event) => {
      if (event.key !== 'Escape' || !drag?.marquee) return;
      event.preventDefault();
      event.stopPropagation();
      pickGeneration++;
      clearDrag();
    },
    true,
  );

  return { keyDown, keyUp, releaseKeys, endFlightMode, frameSelection, refresh, setEnabled, dispose };
}
