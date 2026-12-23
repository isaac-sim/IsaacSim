// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

import type { InspectionSnapshot, PrimInspection, PropertyOperation, TreeNode } from './api-contracts.js';
import type { Capabilities, Session, SimulationState, Unsubscribe } from './contracts.js';

/** Cancellation for reads. Cancelling a panel never reverses an admitted edit. */
export interface PanelReadOptions {
  signal?: AbortSignal;
}

/** Hierarchy queries and visibility edits, independent of the panel's DOM. */
export interface StageService {
  readHierarchy(root?: string | null, depth?: number, options?: PanelReadOptions): Promise<{ root: TreeNode | null }>;
  setVisibility(path: string, value: string): Promise<unknown>;
}

/** Property metadata, live inspection demand, and ordered attribute edits. */
export interface PropertyService {
  isConnected(): boolean;
  inspect(paths: readonly string[], options?: PanelReadOptions): Promise<PrimInspection>;
  inspectLive(
    paths: readonly string[],
    names: readonly string[],
    generation: number,
    refresh?: boolean,
    options?: PanelReadOptions,
  ): Promise<InspectionSnapshot>;
  write(paths: readonly string[], name: string, operation: PropertyOperation, generation?: number): Promise<unknown>;
}

/** Only the host observations needed to render and invalidate the panels. */
export interface PanelStateValues {
  session: Pick<Session, 'session_id'> | null;
  sim: Pick<SimulationState, 'generation' | 'run_state' | 'resetting' | 'scene'> | null;
  capabilities: Pick<Capabilities, 'renderer' | 'streams' | 'encodings' | 'history' | 'verbs'> | null;
}

/** Read-only connection and simulation state; subscriptions immediately deliver the current value. */
export interface PanelState {
  get<K extends keyof PanelStateValues>(key: K): PanelStateValues[K];
  subscribe<K extends keyof PanelStateValues>(key: K, listener: (value: PanelStateValues[K]) => void): Unsubscribe;
}

/** Ordered, deduplicated prim selection shared by related panels. */
export interface SelectionModel {
  get(): readonly string[];
  active(): string | null;
  set(paths: readonly string[]): void;
  toggle(path: string, additive?: boolean): void;
  clear(): void;
  subscribe(listener: (paths: readonly string[]) => void): Unsubscribe;
}

/** Report errors to the embedding application without mutating its state store. */
export interface PanelErrors {
  fail(source: string, error: unknown): void;
  report(source: string, message: string): void;
  clearError(source: string): void;
}

export interface StagePanelServices {
  stage: StageService;
  state: PanelState;
  selection: SelectionModel;
  errors: PanelErrors;
}

export interface PropertyPanelServices {
  properties: PropertyService;
  state: PanelState;
  selection: Pick<SelectionModel, 'get' | 'subscribe'>;
  errors: PanelErrors;
}

export interface StagePanelOptions extends StagePanelServices, PanelReadOptions {}
export interface PropertyPanelOptions extends PropertyPanelServices, PanelReadOptions {
  isVisible?(): boolean;
}
