// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

import type {
  Capabilities,
  Session,
  SimulationState,
  DataMetadata,
  RendererState,
} from '../../dist/renderer/contracts.js';
import type {
  CameraState,
  Cameras,
  RenderVar,
  RenderVars,
  Attribute,
  PrimMetadata,
  TreeNode,
  ViewState,
} from '../../dist/renderer/api-contracts.js';
import type { Capture } from '../../dist/renderer/geometry-types.js';

// Complete wire fixtures. Overrides describe a scenario; protocol-rejection tests use raw payloads.
export function capabilities(overrides: Partial<Capabilities> = {}): Capabilities {
  return {
    verbs: [],
    streams: [],
    encodings: [],
    renderer: null,
    history: false,
    stage_writes: true,
    native_textures: false,
    webrtc: [],
    view_capacity: null,
    active_views: [],
    view_streams: [],
    command_scheduling: ['immediate'],
    late_policies: [],
    subscription_policies: ['newest-wins'],
    viewport_sources: [],
    ...overrides,
  };
}
export function connection(
  overrides: Partial<Session> & { capabilities?: Partial<Capabilities> } = {},
): Session & { capabilities: Capabilities } {
  return { session_id: 'test', role: 'constructor', ...overrides, capabilities: capabilities(overrides.capabilities) };
}
export function simulation(
  overrides: Partial<Omit<SimulationState, 'data_api'>> & { data_api?: Partial<DataMetadata> } = {},
): SimulationState {
  return {
    viewport_sources: [],
    generation: 0,
    run_state: 'stopped',
    resetting: false,
    scene: { path: '/test.usda', loading: false, error: null },
    ticks: 0,
    sim_time_ns: 0,
    presentation_time_ns: 0,
    step_count: 0,
    sim_epoch: 0,
    failure: null,
    views: [],
    streams: {},
    webrtc_status: 'disabled',
    ...overrides,
    data_api: {
      generation: overrides.generation ?? 0,
      hidden_roots: [],
      // Wire value of WORLD_STATE_SCHEMA_VERSION in isaacsim.application.host; the client decodes it only as text.
      schema_version: '5.0.0',
      ...overrides.data_api,
    },
  };
}
export function renderer(overrides: Partial<RendererState> = {}): RendererState {
  return {
    modes: [],
    picking: false,
    pick_capabilities: {
      point: false,
      region: false,
      multiple_hits: false,
      exact_capture: false,
      native_events: false,
    },
    current: 'lite.gl',
    interactive: 'lite.gl',
    requested: null,
    pending: false,
    phase: 'idle',
    error: null,
    ...overrides,
  };
}

export function capture(overrides: Partial<Capture> = {}): Capture {
  return {
    source: 'view',
    generation: '0',
    sequence: '0',
    capture_id: '0',
    time_ns: '0',
    timeline: 'simulation',
    input_ordinal: null,
    output_ordinal: null,
    camera: null,
    transforms: {},
    depth: null,
    ...overrides,
  };
}
export function camera(overrides: Partial<CameraState> = {}): CameraState {
  return {
    locked: false,
    lockable: true,
    active: null,
    camera_revision: 0,
    eye: [0, 0, 1],
    target: [0, 0, 0],
    distance: 1,
    azimuth_deg: 0,
    elevation_deg: 0,
    ...overrides,
  };
}
export function renderVar(overrides: Partial<RenderVar> = {}): RenderVar {
  return {
    source: 'presentation',
    output: '',
    name: 'Color',
    product: '',
    camera: '',
    result_id: null,
    resolution: [],
    selectable: true,
    active: false,
    unsupported_reason: null,
    ...overrides,
  };
}
export function renderVars(overrides: Partial<RenderVars> = {}): RenderVars {
  return { view: 0, vars: [], camera: '', pending: false, sources: { presentation: true, stage: true }, ...overrides };
}

export function attribute(overrides: Partial<Attribute> = {}): Attribute {
  return {
    value: 0,
    ambiguous: false,
    mixed_lanes: Array(overrides.lanes ?? 1).fill(overrides.ambiguous ?? false) as boolean[],
    compatible: true,
    write_reason: '',
    name: 'gain',
    display_name: 'Gain',
    type_name: 'float',
    value_type: 'number',
    readable: true,
    writable: true,
    is_array: false,
    lanes: 1,
    group: '',
    authored: true,
    semantic: '',
    total_value_count: 1,
    truncated: false,
    time_sampled: false,
    allowed_values: null,
    soft_range: [null, null],
    hard_range: [null, null],
    kind: 'packed_float',
    ...overrides,
  };
}
export function primMetadata(overrides: Partial<PrimMetadata> = {}): PrimMetadata {
  return {
    valid: true,
    attributes: [],
    simulation_id: 'one',
    paths: [],
    schemas: [],
    schemas_available: true,
    ...overrides,
  };
}

export function cameras(overrides: Partial<Cameras> = {}): Cameras {
  return { available: [], active: '/Free', free: '/Free', view: 'perspective', orthographic: false, ...overrides };
}
export function view(overrides: Partial<ViewState> = {}): ViewState {
  return {
    index: 0,
    active: true,
    output: null,
    renderer: renderer(),
    cameras: cameras(),
    stream_id: null,
    fallback_encoding: 'jpeg',
    viewport: { width: 640, height: 360 },
    phase: 'active',
    attached: true,
    alive: true,
    died: false,
    completed: 0,
    failed: 0,
    idle_skipped: 0,
    subscribers: 0,
    presented_frame: -1,
    presented_sim_time_ns: -1,
    render_product_path: '',
    jpeg_error: null,
    last_error: null,
    ...overrides,
  };
}
export function treeNode(path: string, overrides: Partial<TreeNode> = {}): TreeNode {
  return {
    path,
    name: path.split('/').at(-1) || '/',
    type_name: 'Xform',
    schemas: [],
    visible: true,
    visibility: 'inherited',
    has_visibility: true,
    can_hide: true,
    has_children: false,
    children: [],
    ...overrides,
  };
}

export function simulations(simulationId = 'test-world') {
  return { simulations: [{ simulation_id: simulationId }], total: 1, limit: 10, offset: 0 };
}

/** Published camera and root metadata rows used by navigation transport tests. */
export function cameraData(path = '/Spectator') {
  return {
    read_watermark_ns: 1,
    result_sets: [
      {
        simulation_time_ns: 1,
        attributes: ['usd-path', 'usd-metadata:upAxis'],
        columns: [{ packed_string: { values: ['/'] } }, { packed_token: { values: ['Z'] } }],
      },
      {
        simulation_time_ns: 1,
        attributes: ['usd-path', 'usd-prim-type', 'omni:xform', 'focusDistance'],
        columns: [
          { packed_string: { values: [path] } },
          { packed_token: { values: ['Camera'] } },
          { packed_matrix4d: { values: [[1, 0, 0, 0, 0, 0, 1, 0, 0, -1, 0, 0, 1, 2, 3, 1]] } },
          { packed_float: { values: [15] } },
        ],
      },
    ],
  };
}
