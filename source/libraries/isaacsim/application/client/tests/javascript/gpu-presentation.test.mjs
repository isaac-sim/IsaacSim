// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import { capture } from '../helpers/host-fixtures.ts';
import { test } from 'node:test';
import assert from 'node:assert/strict';
import { createRequire } from 'node:module';
import { EventEmitter } from 'node:events';
const require = createRequire(import.meta.url);
const { registerGpuPresentation } = require('../../dist/electron/gpu-presentation.cjs');

function harness(url) {
  const ipc = new EventEmitter();
  const handlers = new Map();
  ipc.handle = (name, fn) => handlers.set(name, fn);
  const frame = {};
  const contents = { mainFrame: frame };
  const window = { isDestroyed: () => false, webContents: contents };
  const stop = registerGpuPresentation({
    ipcMain: ipc, sharedTexture: { importSharedTexture() {} }, getHostUrl: () => url, getWindow: () => window,
  });
  return { handlers, stop, event: { sender: contents, senderFrame: frame } };
}

test('remote hosts use network presentation without touching a local socket', async () => {
  const h = harness('http://192.0.2.1:8214');
  assert.equal(await h.handlers.get('gpu:open')(h.event, 0, 'session'), false);
  await h.stop();
});

test('GPU IPC rejects subframes, other windows, and invalid viewport indices', async () => {
  const h = harness('http://127.0.0.1:8214');
  for (const [event, view] of [[{ ...h.event, senderFrame: {} }, 0], [{ ...h.event, sender: {} }, 0], [h.event, -1], [h.event, 16], [h.event, 0.5]]) {
    await assert.rejects(h.handlers.get('gpu:open')(event, view, 'session'), /Invalid GPU presentation caller/);
  }
  await h.stop();
});

test('a page closing after shutdown releases nothing and reports no caller error', async () => {
  const h = harness('http://127.0.0.1:8214');
  const gone = { ...h.event, sender: {}, senderFrame: {} };
  await assert.rejects(async () => h.handlers.get('gpu:close')(gone, 0, 'lease'), /Invalid GPU presentation caller/);
  await h.stop();
  assert.equal(await h.handlers.get('gpu:close')(gone, 0, 'lease'), undefined);
  // Only the release is quiet after shutdown: opening and reading frames still fail.
  await assert.rejects(async () => h.handlers.get('gpu:open')(gone, 0, 'session'), /Invalid GPU presentation caller/);
  assert.equal(await h.handlers.get('gpu:open')(h.event, 0, 'session'), false);
  await assert.rejects(async () => h.handlers.get('gpu:frame')(h.event, 0, 'lease'), /GPU presentation closed/);
});

for (const cpuSamples of [false, true]) test(`GPU import with CPU samples=${cpuSamples}: lost textures time out, paused textures remain valid`, async () => {
  const { readFileSync } = await import('node:fs');
  const { runInNewContext } = await import('node:vm');
  let now = 0;
  let endpoint = '/run/user/1000/.isaacsim-gpu/gpu-Ab1234/frames.sock';
  let fds = null;
  const closedFds = [];
  let packet = {
    sequence: "1",
    allocation: "allocation-1",
    capture: capture({ source: "camera", generation: "1", sequence: "1" }),
    synchronization: "producer-complete",
    ...(cpuSamples ? { samples: [[0, 0, 100, 100, 100, 255]] } : {}),
    textureInfo: { pixelFormat: 'rgba', codedSize: { width: 2, height: 2 },
      handle: { nativePixmap: { modifier: '0', supportsZeroCopyWebGpuImport: false, planes: [{ size: 16, stride: 8, offset: 0 }] } } },
  };
  class Worker extends EventEmitter {
    unref() {}
    terminate() {}
    postMessage({ serial, request }) {
      if (request.release) {
        queueMicrotask(() => this.emit('message', { serial, packet: { json: '{"released":true}', fds: [] } }));
        return;
      }
      queueMicrotask(() => this.emit('message', {
        serial, packet: { json: JSON.stringify(packet), fds: fds ?? (packet.textureInfo ? [7] : []) },
      }));
    }
  }
  const module = { exports: {} };
  runInNewContext(readFileSync(new URL('../../dist/electron/gpu-presentation.cjs', import.meta.url), 'utf8'), {
    module, exports: module.exports, __dirname: '/test', process: { platform: 'linux', env: {} }, URL, AbortSignal,
    setTimeout, clearTimeout, Date: { now: () => now },
    fetch: async () => ({ ok: true, json: async () => ({ path: endpoint, id: 'lease' }) }),
    require: name => name === 'node:worker_threads' ? { Worker }
      : name === 'node:fs' ? { existsSync: () => true, closeSync: (fd) => closedFds.push(fd) } : require(name.startsWith('../renderer/') ? '../../dist/' + name.slice(3) : name),
  });
  const ipc = new EventEmitter();
  const handlers = new Map();
  ipc.handle = (name, fn) => handlers.set(name, fn);
  const contents = { mainFrame: {} };
  const event = { sender: contents, senderFrame: contents.mainFrame };
  let released;
  const stop = module.exports.registerGpuPresentation({
    ipcMain: ipc, getHostUrl: () => 'http://127.0.0.1:8214',
    getWindow: () => ({ isDestroyed: () => false, webContents: contents }),
    sharedTexture: {
      importSharedTexture({ allReferencesReleased }) {
        released = allReferencesReleased;
        return { release: () => released() };
      },
      async sendSharedTexture(_, { receipt }) { ipc.emit('gpu:drawn', event, receipt); },
    },
  });
  try {
    const validEndpoint = endpoint;
    for (endpoint of [
      '/tmp/unrelated.sock', '/tmp/isaacsim-gpu-test/frames.sock',
      'relative/.isaacsim-gpu/gpu-Ab1234/frames.sock',
      '/home/user/../other/.isaacsim-gpu/gpu-Ab1234/frames.sock',
      '/home/user/.isaacsim-gpu/gpu-Ab1234/other.sock',
      '/home/user\0/.isaacsim-gpu/gpu-Ab1234/frames.sock', null,
    ]) {
      await assert.rejects(handlers.get('gpu:open')(event, 0, 'session'), /Invalid local texture endpoint/);
    }
    endpoint = '/home/user/.isaacsim-gpu/gpu-Ab1234/frames.sock';
    assert.equal(await handlers.get('gpu:open')(event, 0, 'session'), 'lease');
    endpoint = validEndpoint;
    const lease = await handlers.get('gpu:open')(event, 0, 'session');
    const frame = () => handlers.get('gpu:frame')(event, 0, lease);
    assert.equal((await frame()).sequence, "1");
    packet.capture.generation = "2";
    assert.equal((await frame()).capture.generation, "2"); // Recreated sources can reuse sequences.
    now = 60_000;
    assert.equal(await frame(), null); // A valid unchanged texture is a paused image.
    const valid = packet;
    packet = { pending: true };
    assert.equal(await frame(), null);
    now += 3000;
    packet = valid;
    assert.equal(await frame(), null); // Recovery resets the unavailable interval.
    packet = { pending: true };
    assert.equal(await frame(), null);
    now += 3999;
    assert.equal(await frame(), null);
    now += 1;
    await assert.rejects(frame(), /Native textures are unavailable/);
    // A completed CPU-only publication requests fallback immediately, even at time zero.
    packet = { imageFallback: 'This renderer published pixels without a native texture' };
    now = 0;
    assert.equal((await frame()).imageFallback, packet.imageFallback);
    packet = { ...valid, imageFallback: 'Invalid fallback with a texture allocation' };
    await assert.rejects(frame(), /Invalid native image fallback/);
    // A fallback carrying descriptors without an allocation is also invalid, and its descriptors are closed.
    packet = { imageFallback: 'Invalid fallback with texture descriptors' };
    fds = [9];
    closedFds.length = 0;
    await assert.rejects(frame(), /Invalid native image fallback/);
    assert.deepEqual(closedFds, [9]);
    fds = null;
    packet = { error: 'Native renderer failed' };
    await assert.rejects(frame(), /Native renderer failed/);
  } finally {
    await stop();
  }
});
