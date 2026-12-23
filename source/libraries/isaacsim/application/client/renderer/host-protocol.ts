// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import * as p from './protocol.js';
import { renderVar } from './api-protocol.js';
import type { ApplicationHostState, Capabilities, DataMetadata, RendererState, SimulationState } from './contracts.js';
import type { ViewState } from './api-contracts.js';

export const dataMetadata: p.Decoder<DataMetadata> = p.object({
  generation: p.integer,
  hidden_roots: p.array(p.text),
  schema_version: p.text,
});
export const viewportSource = p.object({ id: p.text, label: p.text });
export const capabilities: p.Decoder<Capabilities> = p.object({
  verbs: p.array(p.text),
  streams: p.array(p.text),
  encodings: p.array(p.text),
  renderer: p.nullable(p.text),
  history: p.boolean,
  stage_writes: p.boolean,
  native_textures: p.boolean,
  webrtc: p.array(p.object({ index: p.integer, remote_only: p.boolean, codecs: p.array(p.oneOf('h264', 'vp8')) })),
  view_capacity: p.nullable(p.integer),
  active_views: p.array(p.integer),
  view_streams: p.array(p.object({ index: p.integer, stream: p.text })),
  command_scheduling: p.array(p.text),
  late_policies: p.array(p.text),
  subscription_policies: p.array(p.text),
  viewport_sources: p.array(viewportSource),
});
export const rendererState: p.Decoder<RendererState> = p.object({
  modes: p.array(
    p.object({ mode: p.text, label: p.text, renderer: p.optional(p.text), loaded: p.optional(p.boolean) }),
  ),
  picking: p.boolean,
  pick_capabilities: p.object({
    point: p.boolean,
    region: p.boolean,
    multiple_hits: p.boolean,
    exact_capture: p.boolean,
    native_events: p.boolean,
  }),
  current: p.nullable(p.text),
  renderer: p.optional(p.nullable(p.text)),
  interactive: p.text,
  requested: p.nullable(p.text),
  requested_renderer: p.optional(p.nullable(p.text)),
  pending: p.boolean,
  phase: p.text,
  error: p.nullable(p.text),
});
export const sceneState = p.object({ loading: p.boolean, path: p.text, error: p.nullable(p.text) });
const viewState: p.Decoder<ViewState> = p.object({
  index: p.integer,
  active: p.boolean,
  renderer: rendererState,
  cameras: p.object({
    available: p.array(p.text),
    active: p.text,
    free: p.text,
    view: p.text,
    orthographic: p.boolean,
  }),
  stream_id: p.nullable(p.text),
  fallback_encoding: p.text,
  viewport: p.object({ width: p.integer, height: p.integer }),
  phase: p.oneOf('active', 'inactive'),
  attached: p.boolean,
  alive: p.boolean,
  died: p.boolean,
  completed: p.integer,
  failed: p.integer,
  idle_skipped: p.integer,
  subscribers: p.integer,
  presented_frame: p.number,
  presented_sim_time_ns: p.number,
  render_product_path: p.nullable(p.text),
  jpeg_error: p.nullable(p.text),
  last_error: p.nullable(p.text),
  output: p.nullable(renderVar),
});
export const simulationState: p.Decoder<SimulationState> = p.object({
  viewport_sources: p.array(viewportSource),
  generation: p.integer,
  run_state: p.oneOf('stopped', 'playing', 'paused'),
  resetting: p.boolean,
  scene: sceneState,
  data_api: dataMetadata,
  ticks: p.integer,
  sim_time_ns: p.number,
  presentation_time_ns: p.number,
  step_count: p.integer,
  sim_epoch: p.integer,
  failure: p.nullable(p.text),
  views: p.array(p.nullable(viewState)),
  streams: p.dictionary(p.object({ encoding: p.nullable(p.text) })),
  webrtc_status: p.oneOf('available', 'disabled'),
});
export function hostState(value: unknown, path: string): ApplicationHostState {
  const input = p.record(value, path);
  // A simulation payload is all-or-nothing. A malformed one must not pass as a generic host.
  if (['run_state', 'generation', 'scene', 'data_api'].some((key) => key in input)) return simulationState(input, path);
  return p.object({ viewport_sources: p.array(viewportSource) })(input, path);
}

/** Standard collection fields used to discover this host's single simulation. */
export const simulations = p.object({
  simulations: p.array(p.object({ simulation_id: p.text })),
  total: p.integer,
  limit: p.integer,
  offset: p.integer,
});
