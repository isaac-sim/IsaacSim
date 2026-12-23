// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

import type { CameraCapture, Matrix4, Transform, Quaternion, Vector2, Vector3 } from '../geometry-types.js';
export interface Rect {
  x: number;
  y: number;
  width: number;
  height: number;
}
export interface Ray {
  origin: Vector3;
  direction: Vector3;
}
export interface Geometry {
  camera: CameraCapture;
  rect: Rect;
  origin: Vector3;
  bounds: DOMRect;
  size: number;
  axes: Vector3[];
}
interface Motion {
  direction: Vector3;
  geometry: Geometry;
  axis: number;
  origin: Vector3;
  translation: Vector3;
  angle: number;
  scaleDelta: number;
  factors: Vector3;
}
export type DragMotion = Motion &
  (
    | { mode: 'Scale'; kind: 'axis' | 'uniform'; previous: number }
    | { mode: 'Move'; kind: 'axis'; previous: number }
    | { mode: 'Move'; kind: 'plane'; previous: Vector3 }
    | { mode: 'Rotate'; kind: 'axis'; previous: Vector3 }
  );

// Column-vector camera matrices; world coordinates use the stage's units and up axis.
export const add = <T extends number[]>(a: T, b: NoInfer<T>): T => a.map((x, i) => x + b[i]!) as T;
export const sub = <T extends number[]>(a: T, b: NoInfer<T>): T => a.map((x, i) => x - b[i]!) as T;
export const scale = <T extends number[]>(a: T, s: number): T => a.map((x) => x * s) as T;
export const dot = (a: readonly number[], b: readonly number[]) => a.reduce((sum, x, i) => sum + x * b[i]!, 0);
export const cross = (a: Vector3, b: Vector3): Vector3 => [
  a[1] * b[2] - a[2] * b[1],
  a[2] * b[0] - a[0] * b[2],
  a[0] * b[1] - a[1] * b[0],
];
export const unit = (a: Vector3): Vector3 => scale(a, 1 / Math.hypot(...a));
export const axisVector = (axis: number): Vector3 => [Number(axis === 0), Number(axis === 1), Number(axis === 2)];
const mul = (m: Matrix4, p: Quaternion): Quaternion => [dot(m[0], p), dot(m[1], p), dot(m[2], p), dot(m[3], p)];

/** Axes from the captured row-vector object transform, expressed in world coordinates. */
export function transformAxes(
  matrix: Transform,
  mode: 'Selection' | 'Move' | 'Rotate' | 'Scale',
  space: 'World' | 'Local',
): [Vector3, Vector3, Vector3] | null {
  if (mode !== 'Scale' && space !== 'Local') return [axisVector(0), axisVector(1), axisVector(2)];
  const rows: [Vector3, Vector3, Vector3] = [
    [matrix[0], matrix[1], matrix[2]],
    [matrix[4], matrix[5], matrix[6]],
    [matrix[8], matrix[9], matrix[10]],
  ];
  if (rows.some((row) => !row.every(Number.isFinite) || Math.hypot(...row) < 1e-12)) return null;
  if (mode === 'Scale') return [unit(rows[0]), unit(rows[1]), unit(rows[2])];
  // Remove scale and shear: rotation rings and translation planes need an orthonormal frame.
  const x = unit(rows[0]);
  const y = sub(rows[1], scale(x, dot(rows[1], x)));
  if (Math.hypot(...y) < 1e-12) return null;
  return [x, unit(y), unit(cross(x, y))];
}

/** Invert a 4x4 matrix, including an asymmetric perspective projection. */
export function inverse(matrix: Matrix4): Matrix4 | null {
  const a = matrix.map((row, i) => [...row, ...[0, 1, 2, 3].map((j) => Number(i === j))]);
  for (let i = 0; i < 4; i++) {
    let pivot = i;
    for (let j = i + 1; j < 4; j++) if (Math.abs(a[j]![i]!) > Math.abs(a[pivot]![i]!)) pivot = j;
    if (Math.abs(a[pivot]![i]!) < 1e-12) return null;
    [a[i], a[pivot]] = [a[pivot]!, a[i]!];
    a[i]! = scale(a[i]!, 1 / a[i]![i]!);
    for (let j = 0; j < 4; j++) if (j !== i) a[j]! = sub(a[j]!, scale(a[i]!, a[j]![i]!));
  }
  return a.map((row) => row.slice(4)) as Matrix4;
}

/** Fit capture pixels into an object-fit:contain viewport, including letterboxing. */
export function imageRect(camera: CameraCapture, width: number, height: number): Rect {
  const ratio = Math.min(width / camera.width, height / camera.height);
  const w = camera.width * ratio,
    h = camera.height * ratio;
  return { x: (width - w) / 2, y: (height - h) / 2, width: w, height: h };
}

export function project(point: Vector3, camera: CameraCapture, rect: Rect): Vector2 | null {
  const clip = mul(camera.projection, mul(camera.view, [...point, 1]));
  if (clip[3] <= 0 || clip[2] < -clip[3] || clip[2] > clip[3]) return null;
  return [rect.x + ((clip[0] / clip[3] + 1) * rect.width) / 2, rect.y + ((1 - clip[1] / clip[3]) * rect.height) / 2];
}

export function ray(point: Vector2, camera: CameraCapture, rect: Rect): Ray | null {
  const invView = inverse(camera.view),
    invProjection = inverse(camera.projection);
  if (!invView || !invProjection) return null;
  const x = ((point[0] - rect.x) / rect.width) * 2 - 1;
  const y = 1 - ((point[1] - rect.y) / rect.height) * 2;
  const world = (z: number): Vector3 => {
    const p = mul(invView, mul(invProjection, [x, y, z, 1]));
    return scale([p[0], p[1], p[2]], 1 / p[3]);
  };
  const origin = world(-1);
  return { origin, direction: unit(sub(world(1), origin)) };
}

/** Closest point on a coordinate axis or unit direction to a camera ray; reject edge-on ambiguity. */
export function axisParameter(r: Ray, origin: Vector3, axis: number | Vector3) {
  const a = Array.isArray(axis) ? axis : axisVector(axis),
    b = dot(a, r.direction),
    denominator = 1 - b * b;
  if (denominator < 1e-5) return null;
  const offset = sub(r.origin, origin);
  return (dot(a, offset) - b * dot(r.direction, offset)) / denominator;
}

export function planePoint(r: Ray, origin: Vector3, normal: Vector3) {
  const denominator = dot(r.direction, normal);
  if (Math.abs(denominator) < 1e-5) return null;
  const t = dot(sub(origin, r.origin), normal) / denominator;
  return t < 0 ? null : add(r.origin, scale(r.direction, t));
}

/** World radius corresponding to a fixed number of vertical screen pixels. */
export function handleSize(origin: Vector3, camera: CameraCapture, rect: Rect, pixels = 85) {
  const p = mul(camera.view, [...origin, 1]);
  return (2 * Math.abs(p[2]) * pixels) / (camera.projection[1][1] * rect.height);
}

export function rotationAngle(start: Vector3, end: Vector3, origin: Vector3, axis: number | Vector3) {
  const a = unit(sub(start, origin)),
    b = unit(sub(end, origin));
  return Math.atan2(dot(Array.isArray(axis) ? axis : axisVector(axis), cross(a, b)), dot(a, b));
}

/** Endpoint on the rotation ring at the applied angle, including fine adjustment and full turns. */
export function rotationEndpoint(start: Vector3, origin: Vector3, axis: Vector3, radians: number, radius: number) {
  const offset = sub(start, origin);
  const radial = sub(offset, scale(axis, dot(offset, axis)));
  if (Math.hypot(...radial) < 1e-12) return null;
  const direction = unit(radial);
  return add(
    origin,
    scale(add(scale(direction, Math.cos(radians)), scale(cross(axis, direction), Math.sin(radians))), radius),
  );
}

/** Apply a rotation about a world coordinate axis or unit direction to xyzw orientation. */
export function rotatePose(q: Quaternion, axis: number | Vector3, radians: number): Quaternion {
  const direction = Array.isArray(axis) ? axis : axisVector(axis);
  const r: Quaternion = [...scale(direction, Math.sin(radians / 2)), Math.cos(radians / 2)];
  const [x, y, z, w] = r,
    [a, b, c, d] = q;
  return [
    w * a + x * d + y * c - z * b,
    w * b - x * c + y * d + z * a,
    w * c + x * b - y * a + z * d,
    w * d - x * a - y * b - z * c,
  ];
}

/** Accumulate only new pointer movement, so toggling fine adjustment preserves the current pose. */
export function advanceDrag(drag: DragMotion, value: number | Vector3, fine = false) {
  const factor = fine ? 0.1 : 1;
  if (drag.mode === 'Scale') {
    if (typeof value !== 'number') throw new TypeError('Scale drag requires scalar input');
    const distance = drag.kind === 'uniform' ? 100 : drag.geometry.size;
    drag.scaleDelta = Math.max(
      Math.log(0.001),
      Math.min(Math.log(1000), drag.scaleDelta + ((value - drag.previous) / distance) * factor),
    );
    const amount = Math.exp(drag.scaleDelta);
    drag.factors = [0, 1, 2].map((axis) => (drag.kind === 'uniform' || axis === drag.axis ? amount : 1)) as Vector3;
    drag.previous = value;
  } else if (drag.mode === 'Move') {
    let delta: Vector3;
    if (drag.kind === 'axis') {
      if (typeof value !== 'number') throw new TypeError('Axis drag requires scalar input');
      delta = scale(drag.direction, value - drag.previous);
      drag.previous = value;
    } else {
      if (typeof value === 'number') throw new TypeError('Plane drag requires vector input');
      delta = sub(value, drag.previous);
      drag.previous = value;
    }
    drag.translation = add(drag.translation, scale(delta, factor));
  } else {
    if (typeof value === 'number') throw new TypeError('Rotation drag requires vector input');
    drag.angle += rotationAngle(drag.previous, value, drag.origin, drag.direction) * factor;
    drag.previous = value;
  }
}
