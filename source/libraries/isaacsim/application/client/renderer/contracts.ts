// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

import type { ViewState } from './api-contracts.js';
import type { WorldStateClient } from './worldstate-client.js';
import type { ApplicationStore } from './state.js';
import type { StageService, PropertyService, PanelErrors } from './panel-services.js';

import type { HostState, MenuDefinition, Unsubscribe } from './desktop-contracts.js';
export type {
  DataValue,
  Nanoseconds,
  Unsubscribe,
  HostStatus,
  HostState,
  HostBridge,
  HostLaunch,
  MainManifest,
  MenuItem,
  MenuDefinition,
} from './desktop-contracts.js';

export interface RendererMode {
  mode: string;
  label: string;
  /** Renderer offering the mode; two renderers may offer modes of the same name. */
  renderer?: string;
  /** Whether the world runs this mode's renderer; switching to a mode it does not run restarts the simulation. */
  loaded?: boolean;
}
export interface RendererState {
  modes: readonly RendererMode[];
  picking: boolean;
  pick_capabilities: {
    point: boolean;
    region: boolean;
    multiple_hits: boolean;
    exact_capture: boolean;
    native_events: boolean;
  };
  current: string | null;
  /** Renderer of the current mode. */
  renderer?: string | null;
  interactive: string;
  requested: string | null;
  /** Renderer of the requested mode. */
  requested_renderer?: string | null;
  pending: boolean;
  /** ``idle``, ``preparing`` while the viewport moves to a running renderer, or ``loading`` while the world reopens. */
  phase: string;
  error: string | null;
}
export interface RendererView {
  renderer: RendererState;
}
export interface RendererViewState {
  current: string | null;
  /** Renderer of the current mode, named as in RendererState; null or absent when the host names no renderers. */
  renderer?: string | null;
  requested: string | null;
  /** Renderer of the requested mode, named as in RendererState; null or absent when the host names no renderers. */
  requested_renderer?: string | null;
  pending: boolean;
  phase: string;
  error: string | null;
}
export const SIMULATION_ACTIONS = ['play', 'resume', 'pause', 'step', 'stop'] as const;
export type SimulationAction = (typeof SIMULATION_ACTIONS)[number];

export function isSimulationAction(value: string): value is SimulationAction {
  return SIMULATION_ACTIONS.some((action) => action === value);
}

export interface SimulationResource {
  simulation_id: string;
}
export interface DataMetadata {
  generation: number;
  hidden_roots: readonly string[];
  schema_version: string;
}
export interface Session {
  session_id: string;
  role: 'observer' | 'operator' | 'constructor';
}
export interface ViewportSource {
  id: string;
  label: string;
}
export interface Capabilities {
  verbs: readonly string[];
  streams: readonly string[];
  encodings: readonly string[];
  renderer: string | null;
  history: boolean;
  stage_writes: boolean;
  native_textures: boolean;
  webrtc: readonly { index: number; remote_only: boolean; codecs: readonly ('h264' | 'vp8')[] }[];
  view_capacity: number | null;
  active_views: readonly number[];
  view_streams: readonly { index: number; stream: string }[];
  command_scheduling: readonly string[];
  late_policies: readonly string[];
  subscription_policies: readonly string[];
  viewport_sources: readonly ViewportSource[];
}
export interface SceneState {
  loading: boolean;
  path: string;
  error: string | null;
}
export interface ApplicationHostState {
  viewport_sources: readonly ViewportSource[];
}
export interface SimulationState extends ApplicationHostState {
  generation: number;
  run_state: 'stopped' | 'playing' | 'paused';
  resetting: boolean;
  scene: SceneState;
  data_api: DataMetadata;
  ticks: number;
  sim_time_ns: number;
  presentation_time_ns: number;
  step_count: number;
  sim_epoch: number;
  failure: string | null;
  views: (ViewState | null)[];
  streams: Record<string, { encoding: string | null }>;
  webrtc_status: 'available' | 'disabled';
}
export function isSimulationState(state: ApplicationHostState): state is SimulationState {
  return 'run_state' in state;
}
export interface DisplayTransport {
  method: string;
  encoding?: string | null;
  fallback?: string | null;
  /** Whether the viewport offers WebRTC presentation. */
  webrtcOffered?: boolean;
  /** Actual HTTP image codec, when known. */
  imageCodec?: string;
}
export interface ApplicationState {
  host: HostState;
  capabilities: Capabilities | null;
  session: Session | null;
  /** Why the host refused this page a session, when retrying cannot change the answer. */
  connectRefusal: string | null;
  sim: SimulationState | null;
  scene: SceneState | null;
  hostLatency: { roundTripMs?: number | null; pendingSince: number | null } | null;
  selection: readonly string[];
  focusedView: number;
  viewportTransports: Readonly<Record<number, DisplayTransport>>;
  viewportErrors: Readonly<Record<number, string>>;
  managedViewportStatus: Readonly<Record<number, { label: string; phase: string }>>;
  presentationChoices: Readonly<Record<number, { method: 'auto' | 'webrtc' | 'images'; request: number }>>;
  navigating: 'orbit' | 'pan' | 'dolly' | 'look' | null;
  transformTool: 'Selection' | 'Move' | 'Rotate' | 'Scale';
  transformSpaces: Readonly<Record<'Move' | 'Rotate', 'World' | 'Local'>>;
  error: { source: string; message: string } | null;
}
export type BuiltinPanel = 'toolbar' | 'stage' | 'property' | 'content' | 'viewports';
export type LayoutNode =
  | { panel: string; instance?: string; size?: number }
  | { type: 'split'; direction: 'horizontal' | 'vertical'; children: readonly LayoutNode[]; size?: number }
  | {
      type: 'tabs';
      panels: readonly (string | { panel: string; instance?: string })[];
      active?: number;
      size?: number;
    };
export interface PanelServices {
  stage: StageService;
  properties: PropertyService;
  errors: PanelErrors;
  api: typeof import('./api.js');
  worldState: WorldStateClient;
  state: Pick<ApplicationStore<ApplicationState>, 'get' | 'set' | 'subscribe'>;
  selection: typeof import('./selection.js');
  commands: typeof import('./commands.js');
  openPanel(key: string): void;
  closePanel(key: string): void;
}
export interface PanelContext extends PanelServices {
  instance: string;
  signal: AbortSignal;
  isVisible(): boolean;
}
export interface PanelDefinition {
  id: string;
  title: string;
  placement?: 'dock' | 'left' | 'right' | 'top' | 'bottom';
  singleton?: boolean;
  retain?: boolean;
  mount(element: HTMLElement, services: PanelContext): void | Unsubscribe;
}
export interface RendererManifest {
  id?: string;
  title?: string;
  panels?: readonly (BuiltinPanel | PanelDefinition)[];
  layout?: LayoutNode;
  workspaces?: Readonly<Record<string, { title?: string; layout?: LayoutNode }>>;
  workspace?: string;
  layoutEditing?: boolean;
  initialSources?: readonly string[];
  menus?: readonly MenuDefinition[];
  commands?: Readonly<Record<string, (...args: unknown[]) => unknown>>;
  routes?: Readonly<Record<string, { path: string; method?: string; session?: boolean }>>;
}
