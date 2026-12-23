// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import type { HostBridge } from '../desktop-contracts.js';

import type { Capture } from '../geometry-types.js';
import { capture } from '../frame-protocol.js';

import * as api from './../api.js';

/** Try native presentation while keeping the current image visible until validated. */
export function createGpuPresentation({
  index,
  canvas,
  onFrame,
  onFallback,
  bridge = globalThis.simHost,
}: {
  index: number;
  canvas: HTMLCanvasElement | null;
  onFrame(count: number, atMs: number, capture: Capture): void;
  onFallback(error: unknown): void;
  bridge?: HostBridge;
}) {
  if (canvas)
    Object.defineProperty(canvas, 'frameMetadata', {
      configurable: true,
      get: () =>
        canvas.dataset.frameCapture
          ? { capture: capture(JSON.parse(canvas.dataset.frameCapture), 'GPU capture') }
          : null,
    });
  let closed = false;
  let opened: string | false = false;
  let callback: number | null = null;
  let displayed = 0;
  const started = performance.now();

  async function next() {
    if (closed) return;
    try {
      if (!opened) throw new Error('Native presentation unavailable');
      const result = await bridge.gpuFrame(index, opened);
      if (closed) return;
      if (result && 'imageFallback' in result) {
        close();
        onFallback(result.imageFallback);
        return;
      }
      if (result) onFrame(++displayed, performance.now(), result.capture);
      if (!displayed && performance.now() - started > 4000) throw new Error('GPU texture probe timed out');
      callback = requestAnimationFrame(next);
    } catch (error) {
      if (!closed) {
        close();
        onFallback(error);
      }
    }
  }

  async function start() {
    try {
      if (!canvas || typeof bridge?.gpuOpen !== 'function') throw new Error('Native presentation unavailable');
      opened = await bridge.gpuOpen(index, api.session());
      if (closed) {
        if (opened) await bridge.gpuClose(index, opened);
        return;
      }
      if (!opened) throw new Error('Native presentation unavailable');
      canvas.dataset.gpuLease = opened;
      await next();
    } catch (error) {
      if (!closed) {
        close();
        onFallback(error);
      }
    }
  }

  function close() {
    if (closed) return;
    closed = true;
    if (callback !== null) cancelAnimationFrame(callback);
    if (canvas && (!opened || canvas.dataset.gpuLease === opened)) {
      canvas.hidden = true;
      delete canvas.dataset.frameCapture;
      delete canvas.dataset.gpuLease;
    }
    if (opened) bridge.gpuClose(index, opened).catch(() => {});
  }

  void start();
  return { close };
}
