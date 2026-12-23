// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import type { Cameras, CameraOperations, ViewState } from '../api-contracts.js';
interface PendingCamera {
  value: string;
  request: CameraOperations;
  waiting: boolean;
}
//
// What a viewport can look through.
//
// Two different things share one control, as they do in sim_viewer_omniui. The built-in
// views are POSES on the viewport's own camera -- picking "Top" moves that camera and
// binds nothing. The scene cameras are authored USD prims, and picking one changes only
// this View's RenderProduct relationship; the scene stays their owner.
//
// The host reports every camera the View can see, which includes the runtime's own
// per-viewport cameras -- viewport 1 is offered viewport 2's camera. Those are plumbing,
// not scene content, and offering them would let a user point a viewport at another
// viewport's camera for no reason anyone has.

//: Prims the runtime composes for its own presentation, including each viewport's free
//: camera. Everything under here is plumbing rather than authored scene content.
const RUNTIME_PREFIX = '/_OvRuntimePresentation';

//: The built-in views, in the order they are offered. `perspective` first because it is
//: the one that means "give me my camera back".
export const STANDARD_VIEWS = ['perspective', 'top', 'front', 'left', 'right'];

/**
 * The scene cameras worth offering, from what the host reported.
 *
 * @param cameras The view's camera report.
 * @returns Authored camera prim paths, runtime plumbing removed.
 */
export function sceneCameras(cameras: Cameras | null) {
  const available = (cameras && cameras.available) || [];
  return available.filter((path) => !path.startsWith(RUNTIME_PREFIX));
}

/**
 * A short label for a camera prim path: the prim name, which is what a user named it.
 *
 * Falls back to the whole path rather than an empty string, because an unnamed entry in a
 * picker is worse than a long one.
 */
export function cameraLabel(path: string) {
  const name = String(path || '')
    .split('/')
    .filter(Boolean)
    .pop();
  return name || String(path || '');
}

/**
 * Which option the control should show.
 *
 * A bound scene camera wins, because that is a fact about the world the host reports.
 * With nothing bound the viewport is on its own camera, and the host reports which
 * built-in view it last applied -- which beats remembering it here, where it would go
 * stale on a reload or whenever anything but this client moved the view.
 *
 * @param cameras The view's report.
 * @returns An option value: `view:<name>` or `camera:<path>`.
 */
export function selectedOption(cameras: Cameras | null) {
  const active = (cameras && cameras.active) || '';
  const free = (cameras && cameras.free) || '';
  if (active && active !== free && !active.startsWith(RUNTIME_PREFIX)) {
    return `camera:${active}`;
  }
  return `view:${(cameras && cameras.view) || 'perspective'}`;
}

/**
 * The request that an option value means.
 *
 * @param value An option value from {@link selectedOption}.
 * @returns A client navigation operation, or null if the
 *   value is not one this control produces.
 */
export function requestFor(value: string) {
  const text = String(value || '');
  if (text.startsWith('view:')) return { standard_view: text.slice(5) };
  if (text.startsWith('camera:')) return { bind: text.slice(7) };
  return null;
}

/** Restore viewport color before applying a camera choice; advance from existing /state updates. */
export function createCameraSwitch({
  restoreOutput,
  applyCamera,
  onApplied,
  onError,
}: {
  restoreOutput(): Promise<unknown>;
  applyCamera(request: CameraOperations): Promise<unknown>;
  onApplied(): void | Promise<unknown>;
  onError(error: unknown): void;
}) {
  let pending: PendingCamera | null = null;

  async function apply(entry: PendingCamera) {
    entry.waiting = false;
    try {
      await applyCamera(entry.request);
      if (pending === entry) await onApplied();
    } catch (error) {
      if (pending === entry) onError(error);
    } finally {
      if (pending === entry) pending = null;
    }
  }

  return {
    value: () => pending?.value ?? null,
    cancel: () => {
      pending = null;
    },
    async choose(value: string, view: ViewState | null) {
      const request = requestFor(value);
      if (pending || !request) return;
      const entry = { value, request, waiting: false };
      pending = entry;
      if (!view?.output) return apply(entry);
      try {
        await restoreOutput();
        if (pending === entry) entry.waiting = true;
      } catch (error) {
        if (pending === entry) {
          pending = null;
          onError(error);
        }
      }
    },
    observe(view: ViewState | null) {
      if (!view || !pending?.waiting || view.renderer.pending) return;
      if (!view?.output) {
        void apply(pending);
      } else if (view.renderer.error) {
        pending = null;
        onError(new Error(view.renderer.error));
      }
    },
  };
}
