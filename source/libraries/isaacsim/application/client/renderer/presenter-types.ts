// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import type { Capabilities } from './contracts.js';
import type { FlightModifiers } from './panes/viewport-camera.js';
export interface PresenterContext {
  focusIndex?: number;
  /**
   * Called whenever the presenter shows a frame, or its own explanation of why it cannot; only presenters with
   * `reportsContent` call it.
   */
  onShown?(): void;
}
export interface ViewportPresenter {
  element: HTMLElement;
  /** The presenter calls `onShown`, so its pane can keep waiting until a frame or an explanation is shown. */
  reportsContent?: boolean;
  bind(capabilities: Capabilities | null): Promise<void>;
  dispose(): void;
  keyDown?(key: string, modifiers: FlightModifiers): boolean;
  keyUp?(key: string, modifiers: FlightModifiers): boolean;
  releaseKeys?(): void;
  endFlightMode?(): void;
  frameSelection?(): boolean;
  setWaiting?(text: string): void;
}
