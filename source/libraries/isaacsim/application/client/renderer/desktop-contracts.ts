// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

/** Exact OV Sim Data values; integer timestamps must never be rounded to float64. */
import type { Capture } from './geometry-types.js';

export type DataValue = null | boolean | string | number | bigint | DataValue[] | { [key: string]: DataValue };
export type Nanoseconds = number | bigint;
export type Unsubscribe = () => void;
export type HostStatus = 'starting' | 'ready' | 'stopped' | 'failed';
export interface HostState {
  status: HostStatus;
  detail: string;
}
export type DesktopMenuItem =
  | { type: 'separator' }
  | { type: 'normal'; id: string; label: string; enabled: boolean; accelerator?: string; shortcutLabel?: string };
export interface DesktopMenu {
  label: string;
  items: readonly DesktopMenuItem[];
}
export interface HostBridge {
  menus(): Promise<readonly DesktopMenu[] | null>;
  runMenuCommand(id: string): Promise<void>;
  url(): Promise<string>;
  token(): Promise<string | null>;
  status(): Promise<HostStatus>;
  onStatus(callback: (state: HostState) => void): Unsubscribe;
  onMenuCommand(callback: (verb: string) => void): Unsubscribe;
  reportViewports(canOpen: boolean, reason?: string): void;
  reportAuthoring(canSave: boolean): void;
  gpuOpen(view: number, session: string | null): Promise<string | false>;
  gpuFrame(
    view: number,
    lease: string,
  ): Promise<{ sequence: string; capture: Capture } | { imageFallback: string } | null>;
  gpuClose(view: number, lease: string): Promise<void>;
}
export interface HostLaunch {
  command: string;
  launcher: readonly string[];
  extraArgs?: readonly string[];
  cwd?: string;
  env?: Record<string, string>;
}
export interface MainManifest {
  title: string;
  rendererDir: string;
  rendererEntry?: string;
  envPrefix: string;
  defaultPort?: number;
  host?: HostLaunch;
  menus?: readonly MenuDefinition[];
}
export interface MenuItem {
  label: string;
  verb: string;
  accelerator?: string;
}
export interface MenuDefinition {
  label: string;
  items: readonly MenuItem[];
}
