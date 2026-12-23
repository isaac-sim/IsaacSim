// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

import type { RendererManifest, PanelDefinition } from '@isaacsim/application/renderer';
import type { ApplicationState, HostBridge } from '../../dist/renderer/contracts.js';
import type { ApplicationStore } from '../../dist/renderer/state.js';
import type { WorldStateClient } from '../../dist/renderer/worldstate-client.js';

declare const store: ApplicationStore<ApplicationState>;
declare const worldState: WorldStateClient;
declare const bridge: HostBridge;
declare const submit: typeof import('../../dist/renderer/api.js').submit;
submit('play');
submit('resume');
submit('pause');
submit('step', { count: 3 });
submit('stop');
// @ts-expect-error Simulation actions reject misspellings.
submit('pasue');
// @ts-expect-error Local panel commands are not simulation actions.
submit('open-panel');
declare const arbitraryVerb: string;
// @ts-expect-error Untrusted command strings must be narrowed before submission.
submit(arbitraryVerb);
store.set('focusedView', 1);
store.subscribe('selection', (paths) => paths.map((path) => path.toUpperCase()));
// @ts-expect-error Selection is an ordered array, not a single prim.
store.set('selection', '/World');
// @ts-expect-error State keys are checked.
store.get('selectedPrim');
// @ts-expect-error Nullable state must be narrowed before access.
store.get('sim').generation;
worldState.read(['/World'], ['mass'], { time: 9223372036854775807n });
// @ts-expect-error Nanoseconds are exact integers, not a date string.
worldState.read(['/World'], ['mass'], { time: 'now' });
// @ts-expect-error GPU leases are strings, not boolean availability flags.
bridge.gpuFrame(0, true);
const panel: PanelDefinition = {
  id: 'metrics',
  title: 'Metrics',
  mount(element, { worldState, signal }) {
    void worldState.read(['/World'], ['mass'], { signal });
    element.textContent = 'Metrics';
    return () => element.remove();
  },
};
const manifest: RendererManifest = { panels: ['viewports', panel] };
void manifest;
// @ts-expect-error Unknown built-in panels are rejected.
const invalid: RendererManifest = { panels: ['viewprot'] };
void invalid;
// @ts-expect-error Panel mount is synchronous; asynchronous work uses the supplied signal.
const invalidPanel: PanelDefinition = { id: 'async', title: 'Async', mount: async () => {} };
void invalidPanel;

import type { CameraOperations, CameraState, CommandReceipt, Pose } from '../../dist/renderer/api-contracts.js';
import type { Capture, Vector3 } from '../../dist/renderer/geometry-types.js';
// @ts-expect-error An optional operation may be omitted, but not explicitly undefined.
const invalidOperation: CameraOperations = { dolly: undefined };
void invalidOperation;
// @ts-expect-error Host camera state must provide the complete pose and lock contract.
const partialCamera: CameraState = { locked: false };
void partialCamera;
// @ts-expect-error A vector has exactly three components.
const shortVector: Vector3 = [1, 2];
void shortVector;
declare const capture: Capture;
// @ts-expect-error Capture identities must preserve uint64 precision as strings.
capture.sequence = 42;
declare const receipt: CommandReceipt<Pose>;
// @ts-expect-error Only applied receipts carry a pose.
receipt.position;

// External consumers use package exports rather than implementation paths.
import { mountStagePanel, mountPropertyPanel } from '@isaacsim/application/panels';
import type {
  StagePanelOptions,
  PropertyPanelOptions,
  PanelState,
  PanelStateValues,
} from '@isaacsim/application/panels';
import { HostClient, createSceneServices } from '@isaacsim/application/services';
declare const container: HTMLElement;
declare const stageOptions: StagePanelOptions;
declare const propertyOptions: PropertyPanelOptions;
const disposeStage: () => void = mountStagePanel(container, stageOptions);
const disposeProperty: () => void = mountPropertyPanel(container, propertyOptions);
mountPropertyPanel(container, {
  ...propertyOptions,
  selection: { get: propertyOptions.selection.get, subscribe: propertyOptions.selection.subscribe },
});
disposeStage();
disposeProperty();
const services = createSceneServices(new HostClient());
services.stage.readHierarchy('/World', 2);
services.properties.inspect(['/World']);
declare const panelState: PanelState;
// Embedders only provide state observed by the panels, without unrelated host fields.
const panelValues: PanelStateValues = {
  session: { session_id: 'standalone' },
  sim: { generation: 1, run_state: 'paused', resetting: false, scene: { loading: false, path: '', error: null } },
  capabilities: { renderer: 'none', streams: [], encodings: [], history: false, verbs: [] },
};
void panelValues;
// @ts-expect-error Panels observe shared state; they cannot mutate the application store.
panelState.set('sim', null);
// @ts-expect-error Standalone panels require explicit services.
mountStagePanel(container, {});
// @ts-expect-error Property operations are typed.
services.properties.write(['/World'], 'size', { kind: 'increment' });
