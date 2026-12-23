// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

import assert from 'node:assert/strict';
import { createRequire } from 'node:module';
import { test } from 'node:test';

const require = createRequire(import.meta.url);
const { HOST_BRIDGE_METHODS, createHostBridge } = require('../../dist/electron/preload-contract.cjs');

function recordingIpc() {
  const listeners = new Map();
  const removed = [];
  return {
    listeners,
    removed,
    invoke: async (channel) => `reply:${channel}`,
    sent: [],
    send(channel, ...args) {
      this.sent.push([channel, ...args]);
    },
    on(channel, listener) {
      listeners.set(channel, listener);
    },
    removeListener(channel, listener) {
      removed.push([channel, listener]);
      if (listeners.get(channel) === listener) listeners.delete(channel);
    },
  };
}

test('the preload bridge exposes only the reviewed methods', () => {
  const bridge = createHostBridge(recordingIpc());
  assert.deepEqual(Object.keys(bridge), HOST_BRIDGE_METHODS);
});

test('host queries use only the three registered invoke channels', async () => {
  const bridge = createHostBridge(recordingIpc());
  assert.equal(await bridge.url(), 'reply:host:url');
  assert.equal(await bridge.token(), 'reply:host:token');
  assert.equal(await bridge.status(), 'reply:host:status');
});

test('subscriptions forward payloads and remove the exact listener', () => {
  for (const [method, channel, payload] of [
    ['onStatus', 'host:status-changed', { status: 'ready' }],
    ['onMenuCommand', 'menu:command', 'play'],
  ]) {
    const ipc = recordingIpc();
    const bridge = createHostBridge(ipc);
    const received = [];
    const unsubscribe = bridge[method]((value) => received.push(value));
    const listener = ipc.listeners.get(channel);
    assert.equal(typeof listener, 'function');
    listener({}, payload);
    assert.deepEqual(received, [payload]);
    unsubscribe();
    assert.deepEqual(ipc.removed, [[channel, listener]]);
    assert.equal(ipc.listeners.has(channel), false);
  }
});

test('reporting viewport capacity is one way, on its own channel', () => {
  // The renderer reports host/factory availability so native menus stay consistent
  // with browser menus without introducing a fixed viewport count.
  const ipc = recordingIpc();
  const bridge = createHostBridge(ipc);
  assert.equal(bridge.reportViewports(false, 'Waiting for host'), undefined,
    'nothing comes back: send(), not invoke()');
  assert.deepEqual(ipc.sent, [['viewport:capacity', false, 'Waiting for host']]);
});

test('authoring availability sends only booleans to the native menu', () => {
  const ipc = recordingIpc();
  const bridge = createHostBridge(ipc);
  bridge.reportAuthoring(1);
  assert.deepEqual(ipc.sent, [['authoring:export', true]]);
});

test('capacity arguments are coerced before they cross', () => {
  // The main process uses these to build a menu label, so a stray object or undefined
  // would end up rendered as "[object Object]" in the application menu.
  const ipc = recordingIpc();
  const bridge = createHostBridge(ipc);
  bridge.reportViewports(1, undefined);
  bridge.reportViewports(undefined, { toString: () => 'odd' });
  assert.deepEqual(ipc.sent, [
    ['viewport:capacity', true, ''],
    ['viewport:capacity', false, 'odd'],
  ]);
});

test('menu bridge exposes only list and selected command operations', async () => {
  const invoked = [];
  const ipc = recordingIpc();
  ipc.invoke = async (...args) => { invoked.push(args); return null; };
  const bridge = createHostBridge(ipc);
  assert.equal(await bridge.menus(), null);
  await bridge.runMenuCommand('0:2');
  assert.deepEqual(invoked, [['menu:list'], ['menu:run', '0:2']]);
});
