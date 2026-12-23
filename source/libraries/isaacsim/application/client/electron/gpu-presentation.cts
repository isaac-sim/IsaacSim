// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import type { TextureSession, TexturePacket, TextureWorkerReply, Pending } from './texture-contracts.cjs';
import { capture as decodeCapture } from '../renderer/frame-protocol.js';
import * as p from '../renderer/protocol.js';
const nativeFrame = p.object({
  capture: decodeCapture,
  sequence: p.decimal,
  synchronization: p.oneOf('producer-complete'),
  textureInfo: p.object({
    pixelFormat: p.oneOf('rgba'),
    codedSize: p.object({ width: p.integer, height: p.integer }),
    handle: p.object({
      nativePixmap: p.object({
        modifier: p.decimal,
        supportsZeroCopyWebGpuImport: p.boolean,
        planes: p.array(p.object({ size: p.integer, stride: p.integer, offset: p.integer })),
      }),
    }),
  }),
  samples: p.optional(p.array(p.tuple(p.integer, p.integer, p.integer, p.integer, p.integer, p.integer))),
});
import { Worker } from 'node:worker_threads';
import { existsSync, closeSync } from 'node:fs';
import path = require('node:path');

/** Local native textures are optional; HTTP remains usable through every failure. */
function registerGpuPresentation({
  ipcMain,
  sharedTexture,
  getHostUrl,
  getWindow,
}: {
  ipcMain: Electron.IpcMain;
  sharedTexture: Electron.SharedTexture;
  getHostUrl(): string;
  getWindow(): Electron.BrowserWindow | null;
}) {
  const sessions = new Map<number, TextureSession>();
  const generations = new Map<number, number>();
  const requests = new Map<number, Pending<TexturePacket>>();
  const acknowledgements = new Map<number, Pending<void>>();
  let worker: Worker | null = null;
  let serial = 0;
  let closed = false;
  const local = ['127.0.0.1', 'localhost', '[::1]'].includes(new URL(getHostUrl()).hostname);
  const available =
    local &&
    process.platform === 'linux' &&
    typeof sharedTexture?.importSharedTexture === 'function' &&
    existsSync(process.env.ISAACSIM_TEXTURE_TRANSPORT || require('@isaacsim/application-runtime').textureTransport());

  function authorize(event: Electron.IpcMainInvokeEvent, view: number) {
    const window = getWindow();
    if (
      !window ||
      window.isDestroyed() ||
      event.sender !== window.webContents ||
      event.senderFrame !== window.webContents.mainFrame ||
      !Number.isInteger(view) ||
      view < 0 ||
      view >= 16
    ) {
      throw new Error('Invalid GPU presentation caller');
    }
    return window.webContents.mainFrame;
  }

  async function route(action: string, session: string, view: number, body: Record<string, unknown> = {}) {
    const response = await fetch(
      `${getHostUrl()}/presentation/gpu/${action}?session=${encodeURIComponent(session)}&view=${view}`,
      {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(body),
        signal: AbortSignal.timeout(2000),
      },
    );
    const result: { path?: unknown; id?: unknown; message?: string } = await response.json();
    if (!response.ok) throw new Error(result.message || 'GPU presentation unavailable');
    return result;
  }

  function receive(
    entry: TextureSession,
    action: { after?: string; releases?: string[] } = {},
  ): Promise<TexturePacket> {
    if (!worker) {
      worker = new Worker(path.join(__dirname, 'texture-worker.cjs'));
      worker.on('message', ({ serial, packet, error }: TextureWorkerReply) => {
        const pending = requests.get(serial);
        if (!pending) {
          if (packet) for (const fd of packet.fds) closeSync(fd);
          return;
        }
        requests.delete(serial);
        clearTimeout(pending.timer);
        if (error) pending.reject(new Error(error));
        else if (packet) pending.resolve(packet);
        else pending.reject(new Error('Missing native texture packet'));
      });
      worker.on('error', (error) => {
        for (const pending of requests.values()) {
          clearTimeout(pending.timer);
          pending.reject(error);
        }
        requests.clear();
      });
      worker.unref();
    }
    const receiver = worker;
    return new Promise<TexturePacket>((resolve, reject) => {
      const id = ++serial;
      const timer = setTimeout(() => {
        requests.delete(id);
        reject(new Error('Native texture receive timed out'));
      }, 2000);
      requests.set(id, { resolve, reject, timer });
      receiver.postMessage({ serial: id, path: entry.path, request: { id: entry.id, probe: entry.probe, ...action } });
    });
  }

  async function release(view: number, lease: string | null = null) {
    const entry = sessions.get(view);
    if (!entry || (lease !== null && entry.id !== lease)) return;
    sessions.delete(view);
    entry.closed = true;
    try {
      await route('close', entry.session, view, { id: entry.id });
    } catch {
      /* Host leases also expire. */
    }
  }

  ipcMain.on('gpu:drawn', (event, id, error) => {
    const pending = acknowledgements.get(id);
    if (!pending || event.sender !== getWindow()?.webContents) return;
    acknowledgements.delete(id);
    clearTimeout(pending.timer);
    if (error) pending.reject(new Error(String(error)));
    else pending.resolve();
  });

  ipcMain.handle('gpu:open', async (event, view, session) => {
    authorize(event, view);
    if (!available || closed) return false;
    if (typeof session !== 'string' || session.length > 256) throw new Error('Invalid session');
    const generation = (generations.get(view) || 0) + 1;
    generations.set(view, generation);
    await release(view);
    const result = await route('open', session, view);
    // The authenticated host creates sockets beneath its private user directory.
    // The native receiver also verifies the socket peer's UID before sending data.
    if (
      typeof result.path !== 'string' ||
      !path.isAbsolute(result.path) ||
      path.normalize(result.path) !== result.path ||
      result.path.includes('\0') ||
      !/\/\.isaacsim-gpu\/gpu-[a-zA-Z0-9]{6}\/frames\.sock$/.test(result.path) ||
      typeof result.id !== 'string'
    ) {
      throw new Error('Invalid local texture endpoint');
    }
    if (closed || generations.get(view) !== generation) {
      await route('close', session, view, { id: result.id });
      return false;
    }
    sessions.set(view, {
      path: result.path,
      id: result.id,
      session,
      probe: true,
      busy: false,
      closed: false,
      outstanding: 0,
      releases: [],
    });
    return result.id;
  });

  ipcMain.handle('gpu:frame', async (event, view, lease) => {
    const frame = authorize(event, view);
    const entry = sessions.get(view);
    if (!entry || entry.id !== lease || entry.closed || closed) throw new Error('GPU presentation closed');
    if (entry.busy) return null;
    if (entry.outstanding >= 3) {
      entry.blockedAt ??= Date.now();
      if (Date.now() - entry.blockedAt > 2000) throw new Error('GPU stopped releasing frames');
      return null;
    }
    entry.blockedAt = null;
    entry.busy = true;
    let descriptors: number[] = [];
    let imported: Electron.SharedTextureImported | null = null;
    let receipt: number | null = null;
    let allocation: string | null = null;
    let handedOff = false;
    const releaseAllocation = () => {
      if (allocation && !closed && !entry.closed) entry.releases.push(allocation);
    };
    try {
      const packet = await receive(entry, {
        ...(entry.identity ? { after: entry.identity } : {}),
        releases: entry.releases.splice(0),
      });
      descriptors = packet.fds;
      const input = p.record(JSON.parse(packet.json), 'native reply');
      if ('allocation' in input) allocation = p.text(input.allocation, 'native allocation');
      if ('error' in input) throw new Error(p.text(input.error, 'native error'));
      if (entry.closed) return null;
      if ('imageFallback' in input) {
        if (allocation !== null || descriptors.length !== 0) throw new Error('Invalid native image fallback');
        return { imageFallback: p.text(input.imageFallback, 'native image fallback') };
      }
      if ('unchanged' in input && p.oneOf(true)(input.unchanged, 'native unchanged')) {
        entry.pendingAt = null;
        return null;
      }
      if ('pending' in input && p.oneOf(true)(input.pending, 'native pending')) {
        entry.pendingAt ??= Date.now();
        if (Date.now() - entry.pendingAt >= 4000) throw new Error('Native textures are unavailable');
        return null;
      }
      entry.pendingAt = null;
      // A paused renderer can retain the same valid texture indefinitely.
      const data = nativeFrame(input, 'native frame');
      const { capture, sequence } = data;
      if (!allocation) throw new Error('Invalid native allocation');
      const identity = JSON.stringify([capture.source, capture.generation, capture.sequence]);
      if (identity === entry.identity) return null;
      const info = data.textureInfo;
      const planes = info?.handle?.nativePixmap?.planes;
      const size = info?.codedSize;
      if (
        info?.pixelFormat !== 'rgba' ||
        !size ||
        !Number.isInteger(size.width) ||
        !Number.isInteger(size.height) ||
        size.width < 1 ||
        size.height < 1 ||
        size.width > 16384 ||
        size.height > 16384 ||
        !Array.isArray(planes) ||
        planes.length !== 1 ||
        descriptors.length !== 1 ||
        !Number.isSafeInteger(planes[0]!.size) ||
        planes[0]!.size <= 0 ||
        !Number.isInteger(planes[0]!.stride) ||
        planes[0]!.stride < size.width * 4 ||
        !Number.isInteger(planes[0]!.offset) ||
        planes[0]!.offset < 0 ||
        planes[0]!.size < planes[0]!.offset + planes[0]!.stride * size.height ||
        !/^\d{1,20}$/.test(info.handle.nativePixmap!.modifier)
      )
        throw new Error('Invalid native texture metadata');
      const layout = JSON.stringify([size, info.handle.nativePixmap!.modifier]);
      if (entry.layout !== layout) {
        entry.probe = true;
      }
      const textureInfo: Electron.SharedTextureImportTextureInfo = {
        ...info,
        handle: { nativePixmap: { ...info.handle.nativePixmap, planes: [{ ...planes[0]!, fd: descriptors[0]! }] } },
      };
      const owned = descriptors;
      imported = sharedTexture.importSharedTexture({
        textureInfo,
        allReferencesReleased() {
          entry.outstanding -= 1;
          releaseAllocation();
        },
      });
      handedOff = true;
      entry.outstanding += 1;
      // Electron duplicates the descriptors during import. Its references own the
      // immutable allocation, so our receive descriptors can close immediately.
      descriptors = [];
      for (const fd of owned) closeSync(fd);
      const receiptId = ++serial;
      receipt = receiptId;
      const acknowledged = new Promise<void>((resolve, reject) => {
        const timer = setTimeout(() => {
          acknowledgements.delete(receiptId);
          reject(new Error('GPU frame display timed out'));
        }, 1500);
        acknowledgements.set(receiptId, { resolve, reject, timer });
      });
      // Install the rejection handler immediately while the transfer is pending.
      await Promise.all([
        sharedTexture.sendSharedTexture(
          { frame, importedSharedTexture: imported },
          {
            view,
            receipt,
            lease: entry.id,
            capture,
            samples: entry.probe ? (data.samples ?? null) : null,
          },
        ),
        acknowledged,
      ]);
      entry.probe = false;
      entry.layout = layout;
      entry.identity = identity;
      return { sequence, capture };
    } finally {
      entry.busy = false;
      if (receipt !== null) {
        const pending = acknowledgements.get(receipt);
        if (pending) {
          clearTimeout(pending.timer);
          acknowledgements.delete(receipt);
          pending.resolve();
        }
      }
      imported?.release();
      if (!handedOff) releaseAllocation();
      for (const fd of descriptors) closeSync(fd);
    }
  });
  ipcMain.handle('gpu:close', (event, view, lease) => {
    // After shutdown or a GPU process failure every lease is already released, and a page closing with its window
    // can no longer be authorized.
    if (closed) return;
    authorize(event, view);
    if (typeof lease !== 'string') throw new Error('Invalid texture lease');
    return release(view, lease);
  });

  return async () => {
    closed = true;
    await Promise.all([...sessions.keys()].map((view) => release(view)));
    if (worker) await worker.terminate();
  };
}

export { registerGpuPresentation };
