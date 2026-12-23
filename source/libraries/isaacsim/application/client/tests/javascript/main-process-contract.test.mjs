// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

import assert from 'node:assert/strict';
import { createRequire } from 'node:module';
import path from 'node:path';
import { test } from 'node:test';

const require = createRequire(import.meta.url);
const {
  browserWindowOptions,
  ensureHostReady,
  registerHostHandlers,
  guardNavigation,
  isTrustedRenderer,
} = require('../../dist/electron/main-process-contract.cjs');

test('the real BrowserWindow contract isolates the renderer', () => {
  const options = browserWindowOptions('/client', 'Some App');
  assert.deepEqual(options.webPreferences, {
    preload: path.join('/client', 'preload.cjs'),
    contextIsolation: true,
    nodeIntegration: false,
    sandbox: true,
  });
  assert.equal(options.width, 1400);
  assert.equal(options.height, 860);
  assert.equal(options.title, 'Some App', 'the app names its window');
});

test('the main process registers only the three host query handlers', async () => {
  const handlers = new Map();
  const ipcMain = {
    handle(channel, callback) {
      assert.equal(handlers.has(channel), false, `duplicate handler ${channel}`);
      handlers.set(channel, callback);
    },
  };
  let status = 'starting';
  const event = {};
  registerHostHandlers(ipcMain, 'http://127.0.0.1:8214', () => status, 'a'.repeat(48), value => value === event);
  for (const handler of handlers.values()) assert.throws(() => handler({}), /Untrusted/);

  assert.deepEqual([...handlers.keys()], ['host:url', 'host:token', 'host:status']);
  assert.equal(await handlers.get('host:token')(event), 'a'.repeat(48));
  assert.equal(await handlers.get('host:url')(event), 'http://127.0.0.1:8214');
  assert.equal(await handlers.get('host:status')(event), 'starting');
  status = 'ready';
  assert.equal(await handlers.get('host:status')(event), 'ready');
});

test('an attached client marks ready without starting another host', async () => {
  let started = 0;
  let ready = 0;
  const mode = await ensureHostReady(
    'http://127.0.0.1:8214',
    async () => { started += 1; },
    () => { ready += 1; },
  );

  assert.equal(mode, 'attached');
  assert.equal(started, 0);
  assert.equal(ready, 1);
});

test('a supervising client waits for its own host', async () => {
  let started = 0;
  let ready = 0;
  const mode = await ensureHostReady(
    null,
    async () => { started += 1; },
    () => { ready += 1; },
  );

  assert.equal(mode, 'started');
  assert.equal(started, 1);
  assert.equal(ready, 0);
});


const shellUrl = 'app://renderer/index.html?entry=app%2Fmain.js';

test('privileged IPC requires the current main frame and exact shell document', () => {
  const frame = { url: shellUrl };
  const contents = { mainFrame: frame, isDestroyed: () => false };
  const event = { sender: contents, senderFrame: frame };
  assert.equal(isTrustedRenderer(event, contents, shellUrl), true);
  frame.url += '#workspace';
  assert.equal(isTrustedRenderer(event, contents, shellUrl), true);
  for (const url of ['https://example.com', 'app://renderer/other.html',
    'app://renderer/index.html?entry=other.js', 'app://renderer.evil/index.html', 'about:blank']) {
    frame.url = url;
    assert.equal(isTrustedRenderer(event, contents, shellUrl), false);
  }
  frame.url = shellUrl;
  assert.equal(isTrustedRenderer({ ...event, senderFrame: { url: shellUrl } }, contents, shellUrl), false);
  assert.equal(isTrustedRenderer({ ...event, sender: {} }, contents, shellUrl), false);
  assert.equal(isTrustedRenderer({ ...event, senderFrame: null }, contents, shellUrl), false);
  assert.equal(isTrustedRenderer(event, null, shellUrl), false);
  contents.isDestroyed = () => true;
  assert.equal(isTrustedRenderer(event, contents, shellUrl), false);
});

test('shell navigation and redirects are constrained without blocking visualizer frames', () => {
  const events = new Map();
  let openWindow;
  guardNavigation({ on: (name, handler) => events.set(name, handler),
    setWindowOpenHandler: handler => { openWindow = handler; } }, shellUrl);
  for (const name of ['will-navigate', 'will-redirect']) {
    for (const url of [shellUrl, shellUrl + '#tab', 'https://example.com', 'app://renderer/other.html']) {
      let prevented = false;
      events.get(name)({ url, isMainFrame: true, preventDefault() { prevented = true; } });
      assert.equal(prevented, !url.startsWith(shellUrl));
    }
  }
  events.get('will-redirect')({ url: 'https://visualizer.test', isMainFrame: false,
    preventDefault() { assert.fail('embedded visualizers retain their navigation'); } });
  assert.deepEqual(openWindow({ url: shellUrl }), { action: 'deny' });
  assert.deepEqual(openWindow({ url: 'https://example.com' }), { action: 'deny' });
});
