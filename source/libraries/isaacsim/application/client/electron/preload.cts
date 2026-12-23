// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// The only bridge between the page and Node. `contextIsolation` is on and
// `nodeIntegration` is off, so the renderer cannot reach Node except through what is
// exposed here -- a deliberately narrow, auditable surface.
//
// Note what is NOT exposed: no filesystem, no child_process, no arbitrary IPC. The page
// talks to the simulation over plain HTTP like any other client; the only privileged
// operations are the ones that need the OS -- host supervision state and the menu.
//
// A native file dialog used to be here too, for File > Open Scene. The content browser
// replaced it, so the channel went: an unused hole in this surface is still a hole.

import { contextBridge, ipcRenderer, sharedTexture } from 'electron';
import { HOST_BRIDGE_METHODS, createHostBridge } from './preload-contract.cjs';
import type { Capture } from '../renderer/geometry-types.js';

interface TextureMetadata {
  view: number;
  lease: string;
  receipt: number;
  capture: Capture;
  samples: [number, number, number, number, number, number][] | null;
}

// Exposed FROM the contract rather than beside it. `HOST_BRIDGE_METHODS` is the list of
// what the renderer may see, so building the exposed object out of it is what makes the
// list mean something here: a method added to the factory but not declared never reaches
// the page. The build bundles this contract into the sandboxed preload. Tests execute
// the emitted bundle with only Electron's permitted require available.
const bridge = createHostBridge(ipcRenderer);
contextBridge.exposeInMainWorld('simHost', Object.fromEntries(HOST_BRIDGE_METHODS.map((name) => [name, bridge[name]])));

// Native handles stay in the main process. This sandboxed receiver only draws a
// VideoFrame into the requested viewport and acknowledges a successful display.
if (sharedTexture?.setSharedTextureReceiver) {
  sharedTexture.setSharedTextureReceiver(async ({ importedSharedTexture }, metadata: TextureMetadata) => {
    let frame: VideoFrame | undefined;
    try {
      const canvas = globalThis.document.querySelector<HTMLCanvasElement>(`[data-gpu-viewport="${metadata.view}"]`);
      if (!canvas || canvas.dataset.gpuLease !== metadata.lease) throw new Error('GPU viewport lease expired');
      frame = importedSharedTexture.getVideoFrame();
      if (canvas.width !== frame.displayWidth) canvas.width = frame.displayWidth;
      if (canvas.height !== frame.displayHeight) canvas.height = frame.displayHeight;
      const context = canvas.getContext('2d');
      if (!context || context.isContextLost()) throw new Error('GPU canvas context lost');
      delete canvas.dataset.frameCapture;
      context.drawImage(frame, 0, 0);
      if (metadata.samples) {
        const samples = metadata.samples;
        if (!samples.some((s) => s.slice(2, 5).some((v) => v > 16))) {
          throw new Error('Cannot validate GPU import against an entirely black probe');
        }
        for (const [x, y, ...expected] of samples) {
          const actual = context.getImageData(x, y, 1, 1).data;
          if (
            expected.some((value, channel) => actual[channel] === undefined || Math.abs(value - actual[channel]) > 3)
          ) {
            throw new Error(
              `GPU texture import mismatch at ${x},${y}: expected ${expected}, received ${Array.from(actual)}`,
            );
          }
        }
      }
      // DOM attributes are shared with the main world; expando properties are not.
      canvas.dataset.frameCapture = JSON.stringify(metadata.capture);
      ipcRenderer.send('gpu:drawn', metadata.receipt, null);
    } catch (error) {
      ipcRenderer.send('gpu:drawn', metadata.receipt, error instanceof Error ? error.message : String(error));
    } finally {
      frame?.close();
      importedSharedTexture.release();
    }
  });
}
