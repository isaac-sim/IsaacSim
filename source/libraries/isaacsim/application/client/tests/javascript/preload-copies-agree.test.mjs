// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

import { test } from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { createRequire } from 'node:module';
import vm from 'node:vm';

const require = createRequire(import.meta.url);
const { HOST_BRIDGE_METHODS, createHostBridge } = require('../../dist/electron/preload-contract.cjs');
const preloadSource = readFileSync(new URL('../../dist/electron/preload.cjs', import.meta.url), 'utf8');

test('the shipping sandboxed preload exposes precisely the typed bridge contract', async () => {
  let exposed;
  const invoked = [];
  const ipcRenderer = { invoke: async (...args) => { invoked.push(args); return 'lease'; },
    on() {}, removeListener() {}, send() {} };
  vm.runInNewContext(preloadSource, {
    require(name) {
      assert.equal(name, 'electron', 'the bundled sandbox preload cannot require sibling modules');
      return { ipcRenderer, contextBridge: { exposeInMainWorld(name, bridge) {
        assert.equal(name, 'simHost');
        exposed = bridge;
      } } };
    },
  });
  assert.deepEqual(Object.keys(exposed).sort(), [...HOST_BRIDGE_METHODS].sort());
  assert.deepEqual(Object.keys(createHostBridge(ipcRenderer)).sort(), Object.keys(exposed).sort());
  assert.equal(await exposed.gpuOpen(2, 'session'), 'lease');
  assert.deepEqual(invoked, [['gpu:open', 2, 'session']]);
  assert.equal(typeof exposed.onStatus(() => {}), 'function');
});
