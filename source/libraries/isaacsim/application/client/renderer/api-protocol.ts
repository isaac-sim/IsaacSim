// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import * as p from './protocol.js';
import { vector2, vector3, quaternion, transform } from './frame-protocol.js';
import type * as API from './api-contracts.js';
import type { DataValue } from './desktop-contracts.js';

export const dataValue: p.Decoder<DataValue> = (value, path) => {
  if (value === null || typeof value === 'string' || typeof value === 'boolean' || typeof value === 'bigint')
    return value;
  if (typeof value === 'number') return p.number(value, path);
  if (Array.isArray(value)) return p.array(dataValue)(value, path);
  return p.dictionary(dataValue)(value, path);
};
export const cameraLock = p.object({ locked: p.boolean, lockable: p.boolean });
export const viewportConfiguration = p.object({
  cameras: p.object({ active: p.text, free: p.text, world_up: vector3 }),
});
export const renderVar: p.Decoder<API.RenderVar> = p.object({
  source: p.oneOf('presentation', 'stage'),
  output: p.text,
  name: p.text,
  product: p.text,
  camera: p.text,
  result_id: p.nullable(p.text),
  resolution: (value, path) => (Array.isArray(value) && value.length === 0 ? ([] as []) : vector2(value, path)),
  selectable: p.boolean,
  active: p.boolean,
  unsupported_reason: p.nullable(p.text),
  preview_description: p.optional(p.text),
  source_name: p.optional(p.text),
  source_type: p.optional(p.text),
  data_type: p.optional(p.text),
});
export const renderVars: p.Decoder<API.RenderVars> = p.object({
  view: p.integer,
  vars: p.array(renderVar),
  camera: p.text,
  pending: p.boolean,
  sources: p.object({ presentation: p.boolean, stage: p.boolean }),
});
/** The packed kind a write must carry. A host without it is from an older build; client and host share a build. */
const writeKind: p.Decoder<string | null> = (value, path) => {
  if (value === undefined)
    throw new TypeError(`${path}: missing; this host is older than the client, use both from one build`);
  return p.nullable(p.text)(value, path);
};
const attribute: p.Decoder<API.AttributeMetadata> = p.object({
  name: p.text,
  display_name: p.text,
  type_name: p.text,
  value_type: p.text,
  readable: p.boolean,
  writable: p.boolean,
  is_array: p.boolean,
  lanes: p.integer,
  group: p.text,
  authored: p.boolean,
  semantic: p.text,
  total_value_count: p.integer,
  truncated: p.boolean,
  time_sampled: p.boolean,
  allowed_values: p.nullable(p.array(dataValue)),
  soft_range: p.tuple(p.nullable(p.number), p.nullable(p.number)),
  hard_range: p.tuple(p.nullable(p.number), p.nullable(p.number)),
  write_reason: p.text,
  compatible: p.boolean,
  kind: writeKind,
});
export const primMetadata: p.Decoder<API.PrimMetadata> = p.object({
  valid: p.boolean,
  attributes: p.array(attribute),
  simulation_id: p.text,
  paths: p.array(p.text),
  schemas: p.array(p.text),
  schemas_available: p.boolean,
});
export const pose: p.Decoder<API.Pose> = p.object({ position: vector3, orientation: quaternion });
export const livePose: p.Decoder<API.LivePose> = p.object({
  position: vector3,
  orientation: quaternion,
  scheduled: p.optional(p.oneOf('next_step', 'on_resume')),
});
export const inspection: p.Decoder<API.InspectionSnapshot> = (value, path) => {
  const input = p.object({ generation: p.integer, state: p.oneOf('idle', 'pending', 'unsupported', 'error', 'ready') })(
    value,
    path,
  );
  switch (input.state) {
    case 'idle':
    case 'pending':
    case 'unsupported':
      return { generation: input.generation, state: input.state };
    case 'error':
      return { ...input, state: 'error', message: p.text(p.record(value, path).message, `${path}.message`) };
    case 'ready':
      return {
        ...input,
        state: 'ready',
        ...p.object({
          time_ns: p.timestamp,
          objects: p.dictionary(
            p.object({
              pose: p.nullable(pose),
              transform: p.nullable(
                p.object({ matrix: transform, position: vector3, rotation: vector3, scale: vector3 }),
              ),
              values: p.dictionary(dataValue),
            }),
          ),
        })(value, path),
      };
  }
};
export const directory: p.Decoder<API.DirectoryListing> = p.object({
  path: p.text,
  parent: p.nullable(p.text),
  entries: p.array(
    p.object({
      name: p.text,
      is_dir: p.boolean,
      is_link: p.boolean,
      size: p.integer,
      modified: p.number,
      kind: p.text,
      openable: p.boolean,
    }),
  ),
});
export const editing: p.Decoder<API.EditingCapabilities> = p.object({
  generation: p.integer,
  transform: p.boolean,
  live: p.boolean,
  authoring: p.boolean,
  reason: p.text,
  world_matrix: p.nullable(transform),
  paths: p.array(p.text),
  roots: p.array(p.text),
  pivot_key: p.nullable(p.text),
});
export const pathResult = p.object({ path: p.text });
export const roots = p.object({ roots: p.array(p.object({ path: p.text, name: p.text })) });
export const presentationAnswer: p.Decoder<API.PresentationAnswer> = p.object({
  id: p.text,
  sdp: p.text,
  codec: p.oneOf('h264', 'vp8'),
});
export const managedFramePresented = p.object({ ready: p.boolean });
export const managedOutput = p.object({
  path: p.text,
  name: p.text,
  source_name: p.text,
  active: p.boolean,
  selectable: p.boolean,
  preview: p.nullable(p.text),
  reason: p.nullable(p.text),
});
export const managedOutputs = p.object({ outputs: p.array(managedOutput) });
export const sceneAdmission = p.object({ accepted: p.boolean, path: p.text, reason: p.optional(p.text) });
export const pick: p.Decoder<API.PickResult> = p.object({
  hits: p.array(
    p.object({
      object_id: p.text,
      prim_path: p.optional(p.text),
      world_position: p.optional(vector3),
      distance: p.optional(p.number),
    }),
  ),
  total_hit_count: p.optional(p.integer),
  truncated: p.optional(p.boolean),
  pick_id: p.optional(p.integer),
  sim_time_ns: p.optional(p.number),
});
export const presentation: p.Decoder<API.PresentationDescriptor> = p.object({ type: p.text });
const managedViewport: p.Decoder<API.ManagedViewport> = (value, path) => {
  const base = p.object({ id: p.text, phase: p.oneOf('starting', 'ready', 'failed') })(value, path);
  const fields = p.record(value, path);
  switch (base.phase) {
    case 'ready':
      return {
        ...base,
        phase: 'ready',
        presentation: presentation(fields.presentation, `${path}.presentation`),
        error: p.oneOf(null)(fields.error, `${path}.error`),
      };
    case 'starting':
      return {
        ...base,
        phase: 'starting',
        presentation: p.nullable(presentation)(fields.presentation, `${path}.presentation`),
        error: p.nullable(p.text)(fields.error, `${path}.error`),
      };
    case 'failed':
      return {
        ...base,
        phase: 'failed',
        presentation: p.nullable(presentation)(fields.presentation, `${path}.presentation`),
        error: p.text(fields.error, `${path}.error`),
      };
  }
};
export const managedViewports = p.object({ viewports: p.array(managedViewport) });
export function receipt<T extends object>(result: p.Decoder<T>): p.Decoder<API.CommandReceipt<T>> {
  return (value, path) => {
    const input = p.record(value, path);
    const state = p.oneOf('unknown', 'pending', 'failed', 'applied')(input.state, `${path}.state`);
    if (state === 'failed') return { state, error: p.text(input.error, `${path}.error`) };
    if (state === 'applied') return { ...result(value, path), state };
    return { state };
  };
}
export function admission<T extends object>(
  result: p.Decoder<T>,
): p.Decoder<API.AcceptedCommand | API.CommandReceipt<T>> {
  return (value, path) => {
    const input = p.record(value, path);
    if ('state' in input) return receipt(result)(input, path);
    return p.object({
      accepted: p.oneOf(true),
      command_id: p.text,
      at_ns: p.nullable((_, at) => p.invalid(at, 'null')),
    })(input, path);
  };
}
