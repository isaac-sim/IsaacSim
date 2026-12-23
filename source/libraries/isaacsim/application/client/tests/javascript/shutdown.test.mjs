// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

import assert from 'node:assert/strict';
import { EventEmitter } from 'node:events';
import { PassThrough } from 'node:stream';
import { createRequire } from 'node:module';
import { test } from 'node:test';

const require = createRequire(import.meta.url);
const { registerShutdown } = require('../../dist/electron/shutdown.cjs');
function makeApp() {
  const app = new EventEmitter();
  app.getAppMetrics = () => assert.fail('normal shutdown must let Chromium release its own GPU process');
  return app;
}

const flush = () => new Promise(resolve => setImmediate(resolve));

test('window close arms the supervisor deadline before presentation cleanup', async () => {
  const app = makeApp();
  const signals = new EventEmitter();
  const messages = [];
  signals.connected = true;
  signals.send = message => messages.push(message);
  app.exit = () => {};
  const shutdown = registerShutdown(app, signals, () => null, async () => {
    assert.deepEqual(messages, [{ type: 'shutdown-started' }]);
    return 'terminated';
  });
  app.emit('before-quit', { preventDefault() {} });
  shutdown();
  await flush();
  assert.deepEqual(messages, [{ type: 'shutdown-started' }]);
});

test('close dismisses an unresponsive window before waiting for the host', async () => {
  const app = makeApp();
  const signals = new EventEmitter();
  const calls = [];
  app.exit = code => calls.push(['exit', code]);
  let complete;
  const stopped = new Promise(resolve => { complete = resolve; });
  const window = {
    isDestroyed: () => false,
    hide: () => calls.push('hide'),
    destroy: () => { throw new Error('must not enter GPU teardown before host cleanup'); },
    close: () => { throw new Error('must not wait for renderer close acknowledgement'); },
  };
  const shutdown = registerShutdown(app, signals, () => window, () => {
    calls.push('stop');
    return stopped;
  });
  shutdown();
  assert.equal(app.isQuitting, true);
  assert.deepEqual(calls, ['hide']);
  await flush();
  // Repeated close, quit and terminal signals cannot bypass pending cleanup.
  shutdown();
  let prevented = false;
  app.emit('before-quit', { preventDefault: () => { prevented = true; } });
  signals.emit('SIGTERM');
  app.emit('window-all-closed');
  assert.equal(prevented, true);
  assert.deepEqual(calls, ['hide', 'stop']);
  complete('terminated');
  await flush();
  assert.deepEqual(calls, ['hide', 'stop', ['exit', 0]]);
});

for (const trigger of ['before-quit', 'window-all-closed', 'SIGINT', 'SIGTERM', 'SIGHUP', 'disconnect']) {
  test(`${trigger} shuts down even without a window`, async () => {
    const app = makeApp();
    const signals = new EventEmitter();
    let exitCode;
    let stops = 0;
    app.exit = code => { exitCode = code; };
    registerShutdown(app, signals, () => null, async () => { stops += 1; });
    if (trigger.startsWith('SIG') || trigger === 'disconnect') signals.emit(trigger);
    else app.emit(trigger, { preventDefault() {} });
    await flush();
    assert.equal(app.isQuitting, true);
    assert.equal(stops, 1);
    assert.equal(exitCode, 0);
  });
}

test('shutdown errors are reported and do not leave Electron running', async () => {
  const app = makeApp();
  let exitCode;
  const errors = [];
  app.exit = code => { exitCode = code; };
  const error = new Error('unable to signal host');
  const shutdown = registerShutdown(app, new EventEmitter(), () => null,
    () => { throw error; }, (...args) => errors.push(args));
  shutdown();
  await flush();
  assert.deepEqual(errors, [['[host] shutdown failed', error]]);
  assert.equal(exitCode, 1);
});

test('a surviving host produces a failure exit status', async () => {
  const app = makeApp();
  let exitCode;
  app.exit = code => { exitCode = code; };
  const shutdown = registerShutdown(app, new EventEmitter(), () => ({ isDestroyed: () => true }),
    async () => 'survived');
  shutdown();
  await flush();
  assert.equal(exitCode, 1);
});

test('Windows control pipe waits for host cleanup before exiting', async () => {
  const app = makeApp();
  const signals = new EventEmitter();
  signals.platform = 'win32';
  signals.stdin = new PassThrough();
  const calls = [];
  app.exit = code => calls.push(['exit', code]);
  registerShutdown(app, signals, () => null, async () => { calls.push('stop'); });
  signals.stdin.end('shutdown\n');
  await flush();
  assert.deepEqual(calls, ['stop', ['exit', 0]]);
});
