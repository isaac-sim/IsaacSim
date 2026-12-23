// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

import type { EditingCapabilities, Pose, Vector3, FrameMetadata } from '../api-contracts.js';
import type { DragMotion, Geometry } from './transform-geometry.js';
import { required } from '../dom.js';
import { errorMessage } from '../errors.js';
import { oneOf } from '../protocol.js';
interface GestureState {
  paths: string[];
  space: 'Local' | 'World';
  generation: number;
  authoring: boolean;
  geometry: Geometry;
  direction: Vector3;
  rotationStart: Vector3;
  gesture: string;
  sequence: number;
  pose: Pose | null;
  chain: Promise<void>;
  heartbeat: ReturnType<typeof setInterval> | undefined;
  pending: boolean;
  sending: boolean;
  ending: boolean;
}
type ActiveDrag = DragMotion & GestureState;
type Capability = EditingCapabilities;

import { randomId } from '../id.js';
import * as api from '../api.js';
import * as selection from '../selection.js';
import * as state from '../state.js';
import {
  add,
  sub,
  scale,
  transformAxes,
  imageRect,
  project,
  ray,
  axisParameter,
  planePoint,
  handleSize,
  rotatePose,
  advanceDrag,
  rotationEndpoint,
} from './transform-geometry.js';
import { transformSpace } from './transform-space.js';

/** 3D transform handles projected using the displayed capture's camera and the active toolbar tool. */
export function createTransformControls(
  element: HTMLElement,
  index: number,
  frameMetadata: () => FrameMetadata | null | undefined,
  interaction: Pick<typeof api, 'editing' | 'manipulate'> = api,
) {
  const panel = document.createElement('div');
  panel.className = 'live-transform';
  panel.hidden = true;
  const title = document.createElement('span');
  let mode = state.get('transformTool');
  let space = transformSpace(mode);
  panel.append(title);
  const layer = document.createElement('div');
  layer.className = 'transform-gizmo';
  layer.hidden = true;
  const svg = document.createElementNS('http://www.w3.org/2000/svg', 'svg');
  svg.setAttribute('aria-label', '3D transform gizmo');
  layer.append(svg);
  element.append(layer, panel);
  let disposed = false,
    refreshing = false,
    painted = '';
  let active: ActiveDrag | null = null;
  let capability: Capability | null = null;
  let geometry: Geometry | null = null;

  async function refresh() {
    if (disposed || refreshing || active) return;
    const paths = selection.get();
    const sim = state.get('sim');
    if (!paths.length || sim?.scene?.loading || sim?.resetting) {
      capability = null;
      panel.hidden = true;
      layer.hidden = true;
      return;
    }
    refreshing = true;
    try {
      const result = await interaction.editing(paths);
      if (disposed || paths !== selection.get()) return;
      capability = result;
      panel.hidden = true;
      paint();
    } catch {
      // Passive capability probes may fail during loading or on hosts without editing.
      // Actual gesture failures are reported by the manipulation handlers.
      capability = null;
      panel.hidden = true;
      layer.hidden = true;
    } finally {
      refreshing = false;
    }
  }

  function shape(
    tag: keyof SVGElementTagNameMap,
    attributes: Record<string, string | number>,
    axis?: number,
    kind = 'axis',
  ) {
    const node = document.createElementNS('http://www.w3.org/2000/svg', tag);
    for (const [key, value] of Object.entries(attributes)) node.setAttribute(key, String(value));
    if (axis !== undefined) {
      node.dataset.axis = String(axis);
      node.dataset.kind = kind;
      node.dataset.mode = mode;
      node.setAttribute(
        'aria-label',
        kind === 'uniform' ? 'Scale uniformly' : `${mode} ${'XYZ'[axis]}${kind === 'plane' ? ' plane' : ''}`,
      );
      node.setAttribute('class', 'gizmo-handle');
    }
    svg.append(node);
    return node;
  }

  function paint() {
    if (disposed) return;
    panel.hidden = !active;
    const capture = frameMetadata()?.capture;
    const matrixKey = capability?.pivot_key;
    const matrix = matrixKey ? capture?.transforms[matrixKey] : undefined;
    const camera = capture?.camera;
    const bounds = element.getBoundingClientRect();
    if (
      mode === 'Selection' ||
      (mode === 'Scale' && !capability?.transform) ||
      !(capability?.live || capability?.transform) ||
      String(capability.generation) !== capture?.generation ||
      !matrix ||
      !camera ||
      !bounds.width ||
      !bounds.height
    ) {
      geometry = null;
      painted = '';
      layer.hidden = true;
      if (mode !== 'Selection' && capability && !(capability.live || capability.transform)) {
        panel.hidden = false;
        title.textContent = capability.reason;
      } else if (mode === 'Scale' && capability?.live) {
        panel.hidden = false;
        title.textContent = 'Stop the simulation to scale the selection';
      }
      return;
    }
    const origin: Vector3 =
      active && active.pose && !active.ending
        ? active.mode === 'Move'
          ? add(active.pose.position, active.translation)
          : active.pose.position
        : [matrix[12], matrix[13], matrix[14]];
    const key = `${capture.generation}/${capture.capture_id}/${capability.pivot_key}/${bounds.left}/${bounds.top}/${bounds.width}/${bounds.height}/${mode}/${space}/${active?.axis}/${active?.angle}/${active?.ending}/${origin}`;
    if (painted === key && !layer.hidden) return;
    painted = key;
    const rect = imageRect(camera, bounds.width, bounds.height);
    const center = project(origin, camera, rect);
    if (
      !center ||
      center[0] < rect.x ||
      center[0] > rect.x + rect.width ||
      center[1] < rect.y ||
      center[1] > rect.y + rect.height
    ) {
      geometry = null;
      layer.hidden = true;
      return;
    }
    const size = handleSize(origin, camera, rect);
    // Pin the basis throughout a gesture so simulation updates cannot change its constraints.
    const axes = active && !active.ending ? active.geometry.axes : transformAxes(matrix, mode, space);
    if (!axes) {
      geometry = null;
      layer.hidden = true;
      return;
    }
    geometry = { camera, rect, origin, bounds, size, axes };
    layer.hidden = false;
    svg.setAttribute('viewBox', `0 0 ${bounds.width} ${bounds.height}`);
    svg.dataset.captureId = capture.capture_id;
    svg.dataset.transformSpace = space;
    svg.replaceChildren();
    const colors = ['#f06a67', '#81cb65', '#669fff'];
    for (let axis = 0; axis < 3; axis++) {
      const color = active?.axis === axis ? '#ffe18a' : colors[axis]!;
      if (mode === 'Move' || mode === 'Scale') {
        // A plane facing the camera remains usable even when its normal's axis is edge-on.
        if (mode === 'Move') {
          const a = axes[(axis + 1) % 3]!,
            b = axes[(axis + 2) % 3]!;
          const points = [
            [0.18, 0.18],
            [0.38, 0.18],
            [0.38, 0.38],
            [0.18, 0.38],
          ].map(([u, v]) => project(add(origin, add(scale(a, u! * size), scale(b, v! * size))), camera, rect));
          if (points.every(Boolean))
            shape(
              'polygon',
              { points: points.join(' '), fill: color, 'fill-opacity': 0.18, stroke: color, 'stroke-width': 1 },
              axis,
              'plane',
            );
        }
        const tip = project(add(origin, scale(axes[axis]!, size)), camera, rect);
        if (!tip || Math.hypot(...sub(tip, center)) < 15) continue;
        const direction = sub(tip, center),
          length = Math.hypot(...direction);
        const tangent = scale(direction, 1 / length),
          normal: [number, number] = [-tangent[1], tangent[0]];
        const base = sub(tip, scale(tangent, 13));
        const line = `M ${center} L ${base}`;
        shape('path', { d: line, stroke: color, 'stroke-width': 3, fill: 'none' });
        if (mode === 'Move')
          shape(
            'path',
            { d: `M ${tip} L ${add(base, scale(normal, 6))} L ${sub(base, scale(normal, 6))} Z`, fill: color },
            axis,
          );
        else shape('rect', { x: tip[0] - 5, y: tip[1] - 5, width: 10, height: 10, fill: color }, axis);
        shape('path', { d: line, stroke: 'transparent', 'stroke-width': 14, fill: 'none' }, axis);
        const label = shape('text', {
          x: tip[0] + tangent[0] * 13,
          y: tip[1] + tangent[1] * 13 + 4,
          fill: color,
          'text-anchor': 'middle',
          'font-size': 12,
          'font-weight': 600,
        });
        label.textContent = 'XYZ'[axis]!;
      } else {
        const a = axes[(axis + 1) % 3]!,
          b = axes[(axis + 2) % 3]!;
        const points = Array.from({ length: 81 }, (_, i) => {
          const angle = (i / 80) * Math.PI * 2;
          return project(
            add(origin, add(scale(a, Math.cos(angle) * size), scale(b, Math.sin(angle) * size))),
            camera,
            rect,
          );
        });
        if (!points.every(Boolean)) continue;
        const d = `M ${points.join(' L ')}`;
        shape('path', { d, stroke: color, 'stroke-width': 2.5, fill: 'none' });
        shape('path', { d, stroke: 'transparent', 'stroke-width': 12, fill: 'none' }, axis);
      }
    }
    if (mode === 'Scale')
      shape('rect', { x: center[0] - 6, y: center[1] - 6, width: 12, height: 12, fill: '#eee' }, -1, 'uniform');
    else shape('circle', { cx: center[0], cy: center[1], r: 4, fill: '#eee' });
    if (active?.mode === 'Rotate' && !active.ending) {
      const endpoint = rotationEndpoint(active.rotationStart, active.origin, active.direction, active.angle, size);
      const tip = endpoint && project(add(origin, sub(endpoint, active.origin)), camera, rect);
      if (tip) {
        shape('path', {
          d: `M ${center} L ${tip}`,
          stroke: '#ffe18a',
          'stroke-width': 2,
          'stroke-dasharray': '2 5',
          'stroke-linecap': 'round',
          fill: 'none',
          'data-rotation-radius': '',
        });
        const degrees = (active.angle * 180) / Math.PI;
        const label = shape('text', {
          x: tip[0] + 12,
          y: tip[1] - 10,
          fill: '#ffe18a',
          'font-size': 12,
          'font-weight': 600,
          'paint-order': 'stroke',
          stroke: '#242424',
          'stroke-width': 3,
          'data-rotation-angle': '',
        });
        label.textContent = `${(Math.abs(degrees) < 0.05 ? 0 : degrees).toFixed(1)}°`;
      }
    }
  }

  function send(
    drag: ActiveDrag,
    action: 'begin' | 'heartbeat' | 'end' | 'cancel' | 'update',
    pose?: Pose & { scale?: Vector3 },
  ) {
    const gesture = {
      generation: drag.generation,
      authoring: drag.authoring,
      gesture: drag.gesture,
      sequence: drag.sequence++,
      paths: drag.paths,
      space: drag.space,
    };
    return interaction.manipulate(
      action === 'update'
        ? { ...gesture, action, ...required(pose, 'updated transform pose') }
        : { ...gesture, action },
    );
  }

  function finish(cancel = false) {
    const drag = active;
    if (!drag || drag.ending) return;
    drag.ending = true;
    clearInterval(drag.heartbeat);
    drag.chain = drag.chain
      .then(async () => {
        if (!drag.pose) return;
        if (!cancel && drag.pending) await send(drag, 'update', movedPose(drag));
        await send(drag, cancel ? 'cancel' : 'end');
      })
      .catch((error) => state.report('manipulation', errorMessage(error)))
      .finally(() => {
        if (active === drag) active = null;
        if (!disposed) refresh();
      });
  }

  function movedPose(drag: ActiveDrag) {
    const pose = required(drag.pose, 'begun gesture pose');
    return {
      position: add(pose.position, drag.translation),
      orientation: drag.mode === 'Rotate' ? rotatePose(pose.orientation, drag.direction, drag.angle) : pose.orientation,
      ...(drag.mode === 'Scale' ? { scale: drag.factors } : {}),
    };
  }

  function pump(drag: ActiveDrag) {
    if (!drag.pose || drag.sending || drag.ending) return;
    drag.sending = true;
    drag.chain = drag.chain
      .then(async () => {
        if (!drag.pose) return;
        const pose = drag.pending ? movedPose(drag) : null;
        drag.pending = false;
        await send(drag, pose ? 'update' : 'heartbeat', pose ?? undefined);
      })
      .catch((error) => {
        state.report('manipulation', errorMessage(error));
        finish(true);
      })
      .finally(() => {
        drag.sending = false;
        // Keep only the newest pointer position while a command is in flight.
        if (drag.pending) pump(drag);
      });
  }

  const pointerRay = (event: PointerEvent, g: Geometry) =>
    ray([event.clientX - g.bounds.left, event.clientY - g.bounds.top], g.camera, g.rect);
  svg.addEventListener('pointerdown', (event) => {
    const handle = (event.target as Element).closest<SVGElement>('[data-axis]');
    if (event.button !== 0 || !handle || !geometry || active) return;
    event.preventDefault();
    event.stopPropagation();
    const axis = Number(handle.dataset.axis);
    const kind = oneOf('axis', 'plane', 'uniform')(handle.dataset.kind, 'gizmo handle kind');
    if (mode === 'Selection') throw new Error('Selection mode has no transform handles');
    const r = pointerRay(event, geometry),
      origin = geometry.origin;
    if (!r) return;
    const direction = kind === 'uniform' ? ([0, 0, 0] as Vector3) : required(geometry.axes[axis], 'transform axis');
    const start =
      kind === 'uniform'
        ? event.clientX - event.clientY
        : (mode === 'Move' || mode === 'Scale') && kind === 'axis'
          ? axisParameter(r, origin, direction)
          : planePoint(r, origin, direction);
    if (start === null) return;
    if (mode === 'Rotate' && !rotationEndpoint(vectorInput(start), origin, direction, 0, geometry.size)) return;
    state.set('focusedView', index);
    element.focus();
    const motion: DragMotion = makeMotion(mode, kind, start, geometry, axis, direction);
    const drag: ActiveDrag = {
      ...required(capability, 'transform capability'),
      ...motion,
      space,
      direction,
      rotationStart: typeof start === 'number' ? origin : start,
      gesture: randomId(),
      sequence: 0,
      pose: null,
      chain: Promise.resolve(),
      heartbeat: undefined,
      pending: false,
      sending: false,
      ending: false,
    };
    active = drag;
    svg.setPointerCapture(event.pointerId);
    title.textContent = 'Mouse captured · Escape cancels';
    // Play can replace the world and change its run state between capability polls.
    // Recheck before acquiring a gesture; never send a stopped-authoring command into physics.
    drag.chain = interaction
      .editing(drag.paths)
      .then((current) => {
        if (
          current.generation !== drag.generation ||
          !(current.transform || current.live) ||
          (drag.mode === 'Scale' && !current.transform)
        ) {
          throw new Error('The scene changed before the gesture began');
        }
        drag.authoring = current.transform;
        return send(drag, 'begin');
      })
      .then((receipt) => {
        state.clearError('manipulation');
        drag.pose = { position: receipt.position, orientation: receipt.orientation };
        if (drag.pending) pump(drag);
      })
      .catch((error) => {
        state.report('manipulation', errorMessage(error));
        finish(true);
      });
    drag.heartbeat = setInterval(() => pump(drag), 250);
    paint();
  });
  svg.addEventListener('pointermove', (event) => {
    const drag = active;
    if (!drag || drag.ending) return;
    event.stopPropagation();
    const r = pointerRay(event, drag.geometry);
    if (!r) return;
    const value =
      drag.kind === 'uniform'
        ? event.clientX - event.clientY
        : (drag.mode === 'Move' || drag.mode === 'Scale') && drag.kind === 'axis'
          ? axisParameter(r, drag.origin, drag.direction)
          : planePoint(r, drag.origin, drag.direction);
    if (value === null) return;
    if (
      drag.mode === 'Rotate' &&
      !rotationEndpoint(vectorInput(value), drag.origin, drag.direction, 0, drag.geometry.size)
    )
      return;
    advanceDrag(drag, value, event.shiftKey);
    paint();
    drag.pending = true;
    pump(drag);
  });
  svg.addEventListener('pointerup', (event) => {
    event.stopPropagation();
    finish();
  });
  svg.addEventListener('pointercancel', () => finish(true));
  svg.addEventListener('lostpointercapture', () => finish(true));
  const escape = (event: KeyboardEvent) => {
    if (active && event.key === 'Escape') {
      event.preventDefault();
      event.stopImmediatePropagation();
      finish(true);
    } else if (active) event.stopImmediatePropagation();
  };
  element.addEventListener('keydown', escape, true);
  const blur = () => finish(true);
  const visibility = () => {
    if (document.hidden) finish(true);
  };
  globalThis.addEventListener?.('blur', blur);
  document.addEventListener?.('visibilitychange', visibility);
  const unselect = selection.subscribe(() => {
    finish(true);
    capability = null;
    layer.hidden = true;
    refresh();
  });
  const unmode = state.subscribe('transformTool', (value) => {
    const next = value;
    if (mode !== next) finish(true);
    mode = next;
    space = transformSpace(mode);
    element.dataset.transformTool = mode;
    painted = '';
    paint();
  });
  const unspace = state.subscribe('transformSpaces', () => {
    const next = transformSpace(mode);
    if (space === next) return;
    finish(true);
    space = next;
    painted = '';
    paint();
  });
  const timer = setInterval(refresh, 500);
  const painting = setInterval(paint, 33);
  refresh();
  return {
    dispose() {
      disposed = true;
      finish(true);
      clearInterval(timer);
      clearInterval(painting);
      unselect?.();
      unmode();
      unspace();
      element.removeEventListener('keydown', escape, true);
      globalThis.removeEventListener?.('blur', blur);
      document.removeEventListener?.('visibilitychange', visibility);
      panel.remove();
      layer.remove();
    },
  };
}

/** Keep pointer input dimensionality coupled to the selected handle. */
function makeMotion(
  mode: 'Move' | 'Rotate' | 'Scale',
  kind: 'axis' | 'plane' | 'uniform',
  previous: number | Vector3,
  geometry: Geometry,
  axis: number,
  direction: Vector3,
): DragMotion {
  const base = {
    geometry,
    axis,
    direction,
    origin: geometry.origin,
    translation: [0, 0, 0] as Vector3,
    angle: 0,
    scaleDelta: 0,
    factors: [1, 1, 1] as Vector3,
  };
  if (mode === 'Scale' && kind !== 'plane' && typeof previous === 'number') return { ...base, mode, kind, previous };
  if (mode === 'Move' && kind === 'axis' && typeof previous === 'number') return { ...base, mode, kind, previous };
  if (mode === 'Move' && kind === 'plane' && typeof previous !== 'number') return { ...base, mode, kind, previous };
  if (mode === 'Rotate' && kind === 'axis' && typeof previous !== 'number') return { ...base, mode, kind, previous };
  throw new Error(`Invalid ${mode} transform handle ${kind}`);
}

function vectorInput(value: number | Vector3): Vector3 {
  if (typeof value === 'number') throw new TypeError('Rotation drag requires vector input');
  return value;
}
