// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

import type { CameraOperations, CameraState, Matrix4, Vector3 } from './api-contracts.js';
import type { WorldStateClient } from './worldstate-client.js';
import { ApiError } from './errors.js';
import { add, sub, scale, cross, unit, dot, inverse } from './panes/transform-geometry.js';

const angles: Record<string, [number, number]> = {
  perspective: [45, 30],
  top: [0, 89],
  front: [0, 0],
  left: [-90, 0],
  right: [90, 0],
};
const clamp = (x: number, low: number, high: number) => Math.max(low, Math.min(high, x));

function basis(camera: CameraState) {
  const worldUp = camera.world_up;
  if (!worldUp) throw new Error('Camera discovery is missing the host up axis');
  const east = unit(cross(worldUp, Math.abs(worldUp[0]) < 0.9 ? [1, 0, 0] : [0, 1, 0]));
  const north = cross(worldUp, east);
  const az = (camera.azimuth_deg * Math.PI) / 180,
    el = (camera.elevation_deg * Math.PI) / 180;
  const horizontal = sub(scale(east, Math.sin(az)), scale(north, Math.cos(az)));
  const forward = unit(sub(scale(horizontal, Math.cos(el)), scale(worldUp, Math.sin(el))));
  const right = unit(cross(forward, worldUp));
  const up = cross(right, forward);
  return { forward, right, up, eye: sub(camera.target, scale(forward, camera.distance)) };
}

/** Apply relative gestures in the same order as the host's orbit-camera model. */
export function navigateCamera(current: CameraState, operations: CameraOperations): CameraState {
  const camera = structuredClone(current);
  for (const [name, count] of [
    ['orbit', 2],
    ['look', 2],
    ['pan', 2],
    ['dolly', 1],
    ['fly', 3],
  ] as const) {
    const raw = operations[name];
    if (raw === undefined) continue;
    const values = Array.isArray(raw) ? raw : [raw];
    if (values.length !== count || !values.every(Number.isFinite))
      throw new TypeError(`${name} requires ${count} finite numbers`);
    const { forward, right, up, eye } = basis(camera);
    const [x = 0, y = 0, z = 0] = values;
    if (name === 'orbit' || name === 'look') {
      camera.azimuth_deg = (((camera.azimuth_deg + x) % 360) + 360) % 360;
      camera.elevation_deg = clamp(camera.elevation_deg + y, -89, 89);
      if (name === 'look') camera.target = add(eye, scale(basis(camera).forward, camera.distance));
    } else if (name === 'pan') {
      camera.target = add(sub(camera.target, scale(right, x * camera.distance)), scale(up, y * camera.distance));
    } else if (name === 'dolly') {
      if (x <= 0) throw new RangeError('dolly factor must be positive');
      camera.distance = clamp(camera.distance * x, 0.05, 10000);
    } else {
      camera.target = add(add(add(camera.target, scale(right, x)), scale(up, y)), scale(forward, z));
    }
  }
  camera.eye = basis(camera).eye;
  return camera;
}

function matrix(value: unknown): Matrix4 {
  if (!Array.isArray(value)) throw new Error('Missing camera transform');
  const flat: unknown[] = value.flat();
  if (flat.length !== 16 || !flat.every((v) => typeof v === 'number' && Number.isFinite(v)))
    throw new Error('Invalid camera transform');
  return [flat.slice(0, 4), flat.slice(4, 8), flat.slice(8, 12), flat.slice(12, 16)] as Matrix4;
}

const identity = (): Matrix4 => [
  [1, 0, 0, 0],
  [0, 1, 0, 0],
  [0, 0, 1, 0],
  [0, 0, 0, 1],
];
const multiply = (a: Matrix4, b: Matrix4): Matrix4 =>
  a.map((row) => [0, 1, 2, 3].map((j) => row.reduce((sum, value, k) => sum + value * b[k]![j]!, 0))) as Matrix4;

async function worldTransforms(data: WorldStateClient, paths: readonly string[], simulationId: string) {
  const ancestors = new Set<string>();
  for (let path of paths) {
    while (path && path !== '/') {
      ancestors.add(path);
      path = path.slice(0, path.lastIndexOf('/'));
    }
  }
  const { rows } = await data.read(
    [...ancestors],
    [
      'usd-prim-type',
      'omni:fabric:worldMatrix',
      'omni:xform',
      'omni:resetXformStack',
      'size',
      'radius',
      'extent',
      'focusDistance',
    ],
    { simulationId },
  );
  const transforms = new Map<string, Matrix4>();
  for (const path of paths) {
    if (!rows[path]) continue;
    let pose = identity();
    for (let ancestor = path; ancestor; ancestor = ancestor.slice(0, ancestor.lastIndexOf('/'))) {
      const row = rows[ancestor];
      if (row?.['omni:fabric:worldMatrix']) {
        pose = multiply(pose, matrix(row['omni:fabric:worldMatrix']));
        break;
      }
      if (row?.['omni:xform']) pose = multiply(pose, matrix(row['omni:xform']));
      if (row?.['omni:resetXformStack']) break;
    }
    transforms.set(path, pose);
  }
  return { rows, transforms };
}

/** Validate a built-in free-camera view before changing the viewport binding. */
export function standardViewAngles(name: string) {
  const preset = angles[name];
  if (!preset) throw new Error('Unknown standard view');
  return preset;
}

function cameraFromMatrix(current: CameraState, pose: Matrix4): CameraState {
  const worldUp = current.world_up!;
  const forward = unit(scale(pose[2].slice(0, 3) as Vector3, -1));
  const eye = pose[3].slice(0, 3) as Vector3;
  const east = unit(cross(worldUp, Math.abs(worldUp[0]) < 0.9 ? [1, 0, 0] : [0, 1, 0]));
  const north = cross(worldUp, east);
  const sine = clamp(-dot(forward, worldUp), -1, 1);
  const horizontal = add(forward, scale(worldUp, sine));
  const camera = {
    ...current,
    eye,
    azimuth_deg:
      Math.hypot(...horizontal) < 1e-6
        ? 0
        : ((Math.atan2(dot(horizontal, east), -dot(horizontal, north)) * 180) / Math.PI + 360) % 360,
    elevation_deg: clamp((Math.asin(sine) * 180) / Math.PI, -89, 89),
  };
  camera.target = add(eye, scale(basis(camera).forward, camera.distance));
  return camera;
}

/** Compute navigation in the client and publish a typed pose for either camera ownership model. */
export async function writeCameraPose(
  data: WorldStateClient,
  current: CameraState,
  operations: CameraOperations,
  simulationId: string,
  view = 0,
) {
  if (!current.free || !current.world_up) throw new Error('The host does not advertise camera navigation state');
  if (
    Object.keys(operations).some(
      (key) => !['orbit', 'look', 'pan', 'dolly', 'fly', 'standard_view', 'frame'].includes(key),
    )
  )
    throw new TypeError('Unsupported camera operation');
  if (current.active && current.locked)
    throw new ApiError('Navigation is locked; unlock this viewport to move the camera', 'navigation_locked');
  let camera = structuredClone(current);
  let parentInverse = identity();
  if (current.active) {
    if (operations.standard_view !== undefined)
      throw new Error('Unbind the scene camera before selecting a standard view');
    const path = current.active;
    const parent = path.slice(0, path.lastIndexOf('/'));
    const { rows, transforms } = await worldTransforms(data, parent ? [path, parent] : [path], simulationId);
    const scenePose = transforms.get(path);
    if (!scenePose) throw new Error('The scene camera no longer exists');
    camera = cameraFromMatrix(current, scenePose);
    if (parent && !rows[path]?.['omni:resetXformStack']) {
      const parentPose = transforms.get(parent);
      const inv = parentPose && inverse(parentPose);
      if (!inv) throw new Error('The scene camera parent transform is missing or singular');
      parentInverse = inv;
    }
  }
  if (operations.standard_view !== undefined) {
    const preset = standardViewAngles(operations.standard_view);
    [camera.azimuth_deg, camera.elevation_deg] = preset;
  } else if (operations.frame !== undefined) {
    if (!operations.frame.length) throw new Error('Nothing is selected to frame');
    const { rows, transforms } = await worldTransforms(data, operations.frame, simulationId);
    const positions: Vector3[] = [];
    let radius = 0;
    for (const path of operations.frame) {
      const row = rows[path];
      const pose = transforms.get(path);
      if (!row || !pose) continue;
      positions.push(pose[3].slice(0, 3) as Vector3);
      if (typeof row.size === 'number') radius = Math.max(radius, (row.size * Math.sqrt(3)) / 2);
      else if (typeof row.radius === 'number') radius = Math.max(radius, row.radius);
      else if (Array.isArray(row.extent)) {
        const extent = row.extent.flat();
        if (extent.length === 6 && extent.every((v) => typeof v === 'number'))
          radius = Math.max(radius, Math.hypot(...sub(extent.slice(3) as Vector3, extent.slice(0, 3) as Vector3)) / 2);
      }
    }
    if (!positions.length) throw new Error('The selection has no position to frame');
    camera.target = scale(
      positions.reduce((sum, position) => add(sum, position), [0, 0, 0] as Vector3),
      1 / positions.length,
    );
    const spread = Math.max(...positions.map((position) => Math.hypot(...sub(position, camera.target))));
    camera.distance = clamp(((spread + radius || 1) / Math.sin(0.75 / 2)) * 1.25, 0.05, 10000);
  } else camera = navigateCamera(camera, operations);
  const { right, up, forward, eye } = basis(camera);
  const pose: Matrix4 = [
    [...right, 0],
    [...up, 0],
    [...scale(forward, -1), 0],
    [...eye, 1],
  ];
  if (current.active) {
    await data.write(
      [
        {
          keys: { packed_string: { values: [current.active] } },
          attributes: ['omni:xform'],
          columns: [{ packed_matrix4d: { values: [multiply(pose, parentInverse).flat()] } }],
        },
      ],
      { simulationId, camera: { view } },
    );
  } else
    await data.write(
      [
        {
          keys: { packed_string: { values: [current.free] } },
          attributes: ['omni:xform', 'focusDistance', 'omni:resetXformStack'],
          columns: [
            { packed_matrix4d: { values: [pose.flat()] } },
            { packed_float: { values: [camera.distance] } },
            { packed_bool: { values: [true] } },
          ],
        },
      ],
      { simulationId },
    );
  return { ...camera, eye, camera_revision: camera.camera_revision + 1 };
}

/** Read published poses, carrying orbit distance into scene bindings and restoring the free camera's own distance. */
export async function readCameraPose(
  data: WorldStateClient,
  configuration: { cameras: { active: string; free: string; world_up: Vector3 } },
  simulationId: string,
  previous?: CameraState,
): Promise<CameraState> {
  const { active: path, free, world_up: hostUp } = configuration.cameras;
  // Orbit around the host's axis, not the stage metadata: the host restores poses around its own axis.
  const length = Math.hypot(...hostUp);
  if (!Number.isFinite(length) || length === 0) throw new Error('The host reported an invalid camera up axis');
  const worldUp = scale(hostUp, 1 / length);
  const active = path === free ? '' : path;
  const [{ rows, transforms }, metadata] = await Promise.all([
    worldTransforms(data, active ? [path, free] : [path], simulationId),
    data.read(['/'], ['usd-metadata:metersPerUnit'], { simulationId }),
  ]);
  const pose = transforms.get(path);
  if (!pose) throw new Error('The viewport camera no longer exists');
  // A scene camera's lens focus is not its navigation pivot distance.
  const focus = rows[free]?.focusDistance;
  const metersPerUnit = metadata.rows['/']?.['usd-metadata:metersPerUnit'];
  const fallbackDistance =
    15 / (typeof metersPerUnit === 'number' && Number.isFinite(metersPerUnit) && metersPerUnit > 0 ? metersPerUnit : 1);
  const distance =
    previous?.free === free && (Boolean(active) || previous.active === active)
      ? previous.distance
      : typeof focus === 'number' && Number.isFinite(focus) && focus > 0
        ? focus
        : fallbackDistance;
  return cameraFromMatrix(
    {
      active,
      free,
      world_up: worldUp,
      locked: Boolean(active),
      lockable: Boolean(active),
      camera_revision: 0,
      target: [0, 0, 0],
      eye: [0, 0, 0],
      azimuth_deg: 0,
      elevation_deg: 0,
      distance: clamp(distance, 0.05, 10000),
    },
    pose,
  );
}
