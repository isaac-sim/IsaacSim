// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import type { CameraCapture, Transform, Vector3 } from '../../dist/renderer/geometry-types.js';
import type { DragMotion, Geometry } from '../../dist/renderer/panes/transform-geometry.js';
import { present } from '../helpers/assertions.ts';
import test from 'node:test';
import assert from 'node:assert/strict';
import {
  axisVector,
  imageRect,
  project,
  ray,
  axisParameter,
  planePoint,
  rotationAngle,
  handleSize,
  advanceDrag,
  transformAxes,
  rotatePose,
  dot,
  rotationEndpoint,
} from '../../dist/renderer/panes/transform-geometry.js';

const camera: CameraCapture = {
  meters_per_unit: 1,
  image_origin: 'top-left',
  clip_depth: 'minus-one-to-one',
  camera_forward: 'negative-z',
  vectors: 'column',
  width: 640,
  height: 480,
  view: [
    [1, 0, 0, 0],
    [0, 1, 0, 0],
    [0, 0, 1, -10],
    [0, 0, 0, 1],
  ],
  projection: [
    [2, 0, 0, 0],
    [0, 8 / 3, 0, 0],
    [0, 0, -1.002, -0.2002],
    [0, 0, -1, 0],
  ],
};
function geometry(): Geometry {
  const bounds = {
    x: 0,
    y: 0,
    top: 0,
    left: 0,
    bottom: 480,
    right: 640,
    width: 640,
    height: 480,
    toJSON() {
      return { x: this.x, y: this.y, width: this.width, height: this.height };
    },
  };
  return {
    camera,
    rect: imageRect(camera, 640, 480),
    origin: [0, 0, 0],
    bounds,
    size: 1,
    axes: [
      [1, 0, 0],
      [0, 1, 0],
      [0, 0, 1],
    ],
  };
}
function motion(axis = 0) {
  return {
    geometry: geometry(),
    axis,
    direction: axisVector(axis),
    origin: [0, 0, 0] as Vector3,
    translation: [0, 0, 0] as Vector3,
    angle: 0,
    scaleDelta: 0,
    factors: [1, 1, 1] as Vector3,
  };
}
const near = (actual: number | null, expected: number | undefined) =>
  assert.ok(Math.abs(present(actual) - present(expected)) < 1e-6, `${actual} != ${expected}`);

test('capture projection and unprojection include letterboxing and pixel scale', () => {
  const rect = imageRect(camera, 1000, 600);
  assert.deepEqual(rect, { x: 100, y: 0, width: 800, height: 600 });
  assert.deepEqual(project([0, 0, 0], camera, rect), [500, 300]);
  const pixel = project([2, 1, 0], camera, rect);
  const hit = planePoint(present(ray(present(pixel), camera, rect)), [0, 0, 0], [0, 0, 1]);
  present(hit).forEach((x, i) => near(x, [2, 1, 0][i]));
  near(axisParameter(present(ray(present(project([2, 0, 0], camera, rect)), camera, rect)), [0, 0, 0], 0), 2);
  assert.equal(axisParameter(present(ray([500, 300], camera, rect)), [0, 0, 0], 2), null);
  assert.equal(project([0, 0, 11], camera, rect), null);
});

test('handle size stays constant on screen across depth and resize', () => {
  for (const height of [300, 600, 900])
    for (const z of [0, -10, -50]) {
      const rect = imageRect(camera, 1000, height),
        origin: Vector3 = [0, 0, z];
      const size = handleSize(origin, camera, rect);
      near(present(project([size, 0, z], camera, rect))[0] - present(project(origin, camera, rect))[0], 85);
    }
});

test('rotation uses a signed angle in the selected world plane', () => {
  near(rotationAngle([1, 0, 0], [0, 1, 0], [0, 0, 0], 2), Math.PI / 2);
  near(rotationAngle([0, 1, 0], [1, 0, 0], [0, 0, 0], 2), -Math.PI / 2);
  assert.equal(planePoint({ origin: [0, 0, 1], direction: [1, 0, 0] }, [0, 0, 0], [0, 0, 1]), null);
});

for (const kind of ['axis', 'plane'] as const) {
  test(`Shift preserves ${kind} translation when pressed and released midway through a drag`, () => {
    const point = (value: number): number | Vector3 => (kind === 'axis' ? value : [value, value * 2, 0]);
    const drag: DragMotion =
      kind === 'axis'
        ? { ...motion(), mode: 'Move', kind, previous: 0 }
        : { ...motion(), mode: 'Move', kind, previous: [0, 0, 0] };
    advanceDrag(drag, point(10));
    const before = [...drag.translation];
    advanceDrag(drag, point(10), true);
    assert.deepEqual(drag.translation, before);
    advanceDrag(drag, point(20), true);
    near(drag.translation[0], 11);
    advanceDrag(drag, point(20), false);
    near(drag.translation[0], 11);
    advanceDrag(drag, point(30));
    assert.deepEqual(drag.translation, kind === 'axis' ? [21, 0, 0] : [21, 42, 0]);
  });
}

for (const kind of ['axis', 'uniform'] as const) {
  test(`Shift preserves ${kind} scale when pressed and released midway through a drag`, () => {
    const distance = kind === 'uniform' ? 100 : 10;
    const drag: DragMotion = {
      ...motion(),
      mode: 'Scale',
      kind,
      axis: 1,
      previous: 0,
      geometry: { ...geometry(), size: distance },
    };
    advanceDrag(drag, distance);
    const before = [...drag.factors];
    advanceDrag(drag, distance, true);
    assert.deepEqual(drag.factors, before);
    advanceDrag(drag, distance * 2, true);
    near(drag.factors[1], Math.exp(1.1));
    advanceDrag(drag, distance * 2, false);
    near(drag.factors[1], Math.exp(1.1));
    advanceDrag(drag, distance * 3);
    near(drag.factors[1], Math.exp(2.1));
    near(drag.factors[0], kind === 'uniform' ? Math.exp(2.1) : 1);
  });
}

test('incremental rotation crosses the angle wrap and applies fine movement continuously', () => {
  const point = (angle: number): Vector3 => [Math.cos(angle), Math.sin(angle), 0];
  const drag: DragMotion = { ...motion(2), mode: 'Rotate', kind: 'axis', previous: point(3) };
  advanceDrag(drag, point(-3));
  near(drag.angle, 2 * Math.PI - 6);
  const before = drag.angle;
  advanceDrag(drag, point(-3), true);
  near(drag.angle, before);
  advanceDrag(drag, point(-2), true);
  near(drag.angle, before + 0.1);
});

// Object rotated 90 degrees about Z, with nonuniform scale and a translated origin.
const rotated: Transform = [0, 2, 0, 0, -3, 0, 0, 0, 0, 0, 4, 0, 5, 6, 7, 1];
const nearVector = (actual: readonly number[] | null, expected: readonly number[] | undefined) =>
  present(actual).forEach((value, i) => near(value, present(expected)[i]));

test('local handles follow the captured object while world handles ignore its orientation', () => {
  for (const mode of ['Move', 'Rotate'] as const) {
    assert.deepEqual(transformAxes(rotated, mode, 'World'), [
      [1, 0, 0],
      [0, 1, 0],
      [0, 0, 1],
    ]);
    present(transformAxes(rotated, mode, 'Local')).forEach((axis, i) =>
      nearVector(
        axis,
        [
          [0, 1, 0],
          [-1, 0, 0],
          [0, 0, 1],
        ][i],
      ),
    );
  }
  present(transformAxes(rotated, 'Scale', 'World')).forEach((axis, i) =>
    nearVector(
      axis,
      [
        [0, 1, 0],
        [-1, 0, 0],
        [0, 0, 1],
      ][i],
    ),
  );
});

test('local X dragging moves along world Y and preserves fine adjustment', () => {
  const direction = present(transformAxes(rotated, 'Move', 'Local'))[0];
  const rect = imageRect(camera, 640, 480);
  near(axisParameter(present(ray(present(project([0, 2, 0], camera, rect)), camera, rect)), [0, 0, 0], direction), 2);
  const drag: DragMotion = { ...motion(), mode: 'Move', kind: 'axis', direction, previous: 0 };
  advanceDrag(drag, 2);
  advanceDrag(drag, 3, true);
  nearVector(drag.translation, [0, 2.1, 0]);
});

test('local planes constrain movement and rotations use the same oriented axis', () => {
  const direction = present(transformAxes(rotated, 'Rotate', 'Local'))[0];
  const hit = planePoint({ origin: [3, 4, 5], direction: [0, -1, 0] }, [0, 0, 0], direction);
  nearVector(hit, [3, 0, 5]);
  const move: DragMotion = { ...motion(), mode: 'Move', kind: 'plane', direction, previous: [0, 0, 0] };
  advanceDrag(move, present(hit));
  near(dot(move.translation, direction), 0);
  const drag: DragMotion = { ...motion(), mode: 'Rotate', kind: 'axis', direction, previous: [0, 0, 1] };
  advanceDrag(drag, [1, 0, 0]);
  near(drag.angle, Math.PI / 2);
  const s = Math.SQRT1_2;
  // World Y * original Z equals original Z * local X.
  nearVector(rotatePose([0, 0, s, s], direction, drag.angle), [0.5, 0.5, 0.5, 0.5]);
  nearVector(rotatePose([0, 0, s, s], 0, drag.angle), [0.5, -0.5, 0.5, 0.5]);
});

test('local rotation frames remove shear and reject collapsed axes without NaNs', () => {
  const sheared: Transform = [...rotated];
  sheared[5] = 2;
  const axes = present(transformAxes(sheared, 'Rotate', 'Local'));
  for (let i = 0; i < 3; i++)
    for (let j = 0; j < 3; j++) near(dot(present(axes[i]), present(axes[j])), Number(i === j));
  assert.equal(transformAxes([0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0], 'Move', 'Local'), null);
});

test('rotation radius tracks the applied angle on the selected ring, including negative and full turns', () => {
  const origin: Vector3 = [2, 3, 4],
    start: Vector3 = [2, 3, 5],
    axis: Vector3 = [0, 1, 0];
  nearVector(rotationEndpoint(start, origin, axis, Math.PI / 2, 2), [4, 3, 4]);
  nearVector(rotationEndpoint(start, origin, axis, -Math.PI / 2, 2), [0, 3, 4]);
  nearVector(rotationEndpoint(start, origin, axis, Math.PI * 2, 2), [2, 3, 6]);
  assert.equal(rotationEndpoint(origin, origin, axis, 0, 2), null);
});
