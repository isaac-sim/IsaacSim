// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import type { DataValue } from './desktop-contracts.js';
import type { RendererState } from './contracts.js';
import type { Capture, Vector2, Vector3, Quaternion, Transform } from './geometry-types.js';
export type { Capture, Vector2, Vector3, Quaternion, Matrix4, CameraCapture, FrameMetadata } from './geometry-types.js';

export interface Cameras {
  available: string[];
  active: string;
  free: string;
  view: string;
  orthographic: boolean;
}
export interface CameraLock {
  locked: boolean;
  lockable: boolean;
}
export interface CameraState extends CameraLock {
  free?: string;
  world_up?: Vector3;
  active: string | null;
  camera_revision: number;
  eye: Vector3;
  target: Vector3;
  distance: number;
  azimuth_deg: number;
  elevation_deg: number;
}
/** PATCH-like inputs: omitted operations intentionally leave their state unchanged. */
export interface CameraOperations {
  orbit?: Vector2;
  look?: Vector2;
  pan?: Vector2;
  fly?: Vector3;
  dolly?: number;
  click?: Vector2;
  lock?: boolean;
  bind?: string | null;
  standard_view?: string;
  frame?: readonly string[];
}
export interface ViewState {
  index: number;
  active: boolean;
  output: RenderVar | null;
  renderer: RendererState;
  cameras: Cameras;
  stream_id: string | null;
  fallback_encoding: string;
  viewport: { width: number; height: number };
  phase: 'active' | 'inactive';
  attached: boolean;
  alive: boolean;
  died: boolean;
  completed: number;
  failed: number;
  idle_skipped: number;
  subscribers: number;
  presented_frame: number;
  presented_sim_time_ns: number;
  // Null when no output is selected, including after clearing a scene camera's output
  // and before restoring the viewport camera during a camera switch.
  render_product_path: string | null;
  jpeg_error: string | null;
  last_error: string | null;
}
export interface RenderVar {
  source: 'presentation' | 'stage';
  output: string;
  name: string;
  product: string;
  camera: string;
  result_id: string | null;
  resolution: Vector2 | [];
  selectable: boolean;
  active: boolean;
  unsupported_reason: string | null;
  // Authored camera outputs include preview details; viewport-owned outputs do not.
  preview_description?: string;
  source_name?: string;
  source_type?: string;
  data_type?: string;
}
export interface RenderVars {
  view: number;
  vars: RenderVar[];
  camera: string;
  pending: boolean;
  sources: { presentation: boolean; stage: boolean };
}
export interface TreeNode {
  path: string;
  name: string;
  type_name: string;
  schemas: string[];
  visible: boolean;
  visibility: string;
  has_visibility: boolean;
  can_hide: boolean;
  has_children: boolean;
  children: TreeNode[] | null;
}
export interface AttributeMetadata {
  name: string;
  display_name: string;
  type_name: string;
  value_type: string;
  readable: boolean;
  writable: boolean;
  is_array: boolean;
  lanes: number;
  group: string;
  authored: boolean;
  semantic: string;
  total_value_count: number;
  truncated: boolean;
  time_sampled: boolean;
  allowed_values: DataValue[] | null;
  soft_range: [number | null, number | null];
  hard_range: [number | null, number | null];
  // Empty when this attribute has no write restriction.
  write_reason: string;
  compatible: boolean;
  /** The packed type a write must carry, such as `packed_float3`; null when the host knows none. */
  kind: string | null;
}
export interface Attribute extends AttributeMetadata {
  value: DataValue;
  ambiguous: boolean;
  mixed_lanes: boolean[];
  /** The read left the value out on every selected prim, which still take a typed edit. */
  omitted?: boolean;
}
export interface PrimMetadata {
  valid: boolean;
  attributes: AttributeMetadata[];
  simulation_id: string;
  paths: string[];
  schemas: string[];
  schemas_available: boolean;
}
export interface PrimInspection extends Omit<PrimMetadata, 'attributes'> {
  attributes: Attribute[];
}
export interface Pose {
  position: Vector3;
  orientation: Quaternion;
}
/** Result of a manipulation command. */
export interface LivePose extends Pose {
  /**
   * When physics applies a live gesture's pose: at its next step, or when the paused simulation resumes. It describes
   * scheduling only; absent for authored transforms.
   */
  scheduled?: 'next_step' | 'on_resume';
}
export interface InspectionObject {
  pose: Pose | null;
  /** Current world transform; rotation uses XYZ Euler angles in degrees. */
  transform: { matrix: Transform; position: Vector3; rotation: Vector3; scale: Vector3 } | null;
  values: Record<string, DataValue | undefined>;
}
export type InspectionSnapshot<T = InspectionObject> = { generation: number } & (
  | { state: 'idle' | 'pending' | 'unsupported' }
  | { state: 'error'; message: string }
  | { state: 'ready'; time_ns: string; objects: Record<string, T> }
);
export interface ContentEntry {
  name: string;
  is_dir: boolean;
  is_link: boolean;
  size: number;
  modified: number;
  kind: string;
  openable: boolean;
}
export interface DirectoryListing {
  path: string;
  parent: string | null;
  entries: ContentEntry[];
}
export type CommandReceipt<T = Record<string, never>> =
  { state: 'unknown' | 'pending' } | { state: 'failed'; error: string } | ({ state: 'applied' } & T);
export interface AcceptedCommand {
  accepted: true;
  command_id: string;
  at_ns: null;
}
export interface EditingCapabilities {
  generation: number;
  transform: boolean;
  live: boolean;
  authoring: boolean;
  reason: string;
  // Only live manipulation targets have a current stage matrix.
  world_matrix: Transform | null;
  paths: string[];
  roots: string[];
  pivot_key: string | null;
}
export type PropertyOperation =
  { kind: 'set'; value: DataValue } | { kind: 'set_component'; component: number; value: DataValue };
interface Gesture {
  generation: number;
  authoring: boolean;
  gesture: string;
  sequence: number;
  paths: readonly string[];
  space: 'Local' | 'World';
}
export type Manipulation = Gesture &
  ({ action: 'begin' | 'heartbeat' | 'end' | 'cancel' } | ({ action: 'update'; scale?: Vector3 } & Pose));
/** Registered presenters define their own payloads and validate them before mounting. */
export interface PresentationDescriptor {
  type: string;
  [key: string]: unknown;
}
/** One RenderVar of a managed source's product, offered when the product has several. */
export interface ManagedOutput {
  path: string;
  name: string;
  source_name: string;
  active: boolean;
  selectable: boolean;
  preview: string | null;
  reason: string | null;
}
export interface ManagedImageDescriptor {
  type: 'managed-image';
  id: string;
  navigation: boolean;
  picking?: boolean;
  gpu_view?: number;
  video_view?: number;
  outputs?: ManagedOutput[];
}
export type ManagedViewport = { id: string } & (
  | { phase: 'starting'; presentation: PresentationDescriptor | null; error: string | null }
  | { phase: 'failed'; error: string; presentation: PresentationDescriptor | null }
  | { phase: 'ready'; presentation: PresentationDescriptor; error: null }
);
export interface PresentationAnswer {
  id: string;
  sdp: string;
  codec: 'h264' | 'vp8';
}
export type PickRequest = { capture?: Capture; maximum_hits?: number; generation?: number } & (
  { x: number; y: number } | { left: number; top: number; right: number; bottom: number }
);
export interface PickHit {
  object_id: string;
  // Providers without USD geometry need not expose a prim path or world coordinates.
  prim_path?: string;
  world_position?: Vector3;
  distance?: number;
}
export interface PickResult {
  hits: PickHit[];
  total_hit_count?: number;
  truncated?: boolean;
  pick_id?: number;
  sim_time_ns?: number;
}
