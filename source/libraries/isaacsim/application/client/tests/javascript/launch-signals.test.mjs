// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

import assert from 'node:assert/strict';
import { spawn, spawnSync } from 'node:child_process';
import { once } from 'node:events';
import { mkdtemp, readFile, rm, writeFile } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { test } from 'node:test';
import { setTimeout as delay } from 'node:timers/promises';
import { fileURLToPath } from 'node:url';

const launcher = fileURLToPath(new URL('../../dist/electron/launch.cjs', import.meta.url));

test('terminal Ctrl-C lets Electron clean up before its children exit', {
  skip: process.platform === 'win32', timeout: 10000,
}, async () => {
  const directory = await mkdtemp(join(tmpdir(), 'viewer-signals-'));
  const preload = join(directory, 'preload.cjs');
  const fixture = join(directory, 'electron.cjs');
  const ready = join(directory, 'ready');
  const interrupted = join(directory, 'interrupted');
  // Exercise the real launcher using Node in place of the Electron executable.
  await writeFile(preload, `
    const Module = require('node:module');
    const original = Module.prototype.require;
    Module.prototype.require = function(name) {
      return name === 'electron' ? process.execPath : original.call(this, name);
    };
  `);
  await writeFile(fixture, `
    const fs = require('node:fs');
    const child = require('node:child_process').spawn(process.execPath, ['-e', \`
      process.on('SIGINT', () => require('node:fs').writeFileSync(${JSON.stringify(interrupted)}, 'interrupted'));
      console.log('ready');
      setInterval(() => {}, 1000);
    \`], { stdio: ['ignore', 'pipe', 'inherit'] });
    child.stdout.once('data', () => fs.writeFileSync(${JSON.stringify(ready)}, String(process.pid)));
    process.on('SIGINT', () => setTimeout(() => child.kill('SIGTERM'), 100));
  `);
  const processUnderTest = spawn(process.execPath, ['--require', preload, launcher, fixture], {
    detached: true, stdio: 'ignore', env: { ...process.env, ISAACSIM_EGL_PRESENTATION: '0', ISAACSIM_ELECTRON_EXECUTABLE: process.execPath },
  });
  const exited = once(processUnderTest, 'exit');
  let electronPid;
  try {
    for (let attempt = 0; attempt < 100; attempt++) {
      try { electronPid = Number(await readFile(ready, 'utf8')); break; }
      catch (error) { if (error.code !== 'ENOENT') throw error; }
      await delay(25);
    }
    assert.ok(electronPid, 'fixture must start before terminal interruption');
    process.kill(-processUnderTest.pid, 'SIGINT');
    const result = await Promise.race([exited, delay(3000).then(() => 'timeout')]);
    assert.deepEqual(result, [0, null], 'launcher must wait for cleanup');
    await assert.rejects(readFile(interrupted), { code: 'ENOENT' });
  } finally {
    for (const pid of [processUnderTest.pid, electronPid].filter(Boolean)) {
      try { process.kill(-pid, 'SIGKILL'); }
      catch (error) { if (error.code !== 'ESRCH') throw error; }
    }
    await rm(directory, { recursive: true, force: true });
  }
});

test('the Windows launcher dismisses the window even when the GUI has no stdin', () => {
  const shutdown = fileURLToPath(new URL('../../dist/electron/shutdown.cjs', import.meta.url));
  // Exercise the Windows forwarding path on all platforms with real supervisor and GUI processes.
  const supervisor = `
    Object.defineProperty(process, 'platform', { value: 'win32' });
    require(process.argv[1]);
  `;
  const gui = `
    Object.defineProperty(process, 'platform', { value: 'win32' });
    Object.defineProperty(process, 'stdin', { value: undefined });
    const { registerShutdown } = require(process.argv[1]);
    const app = new (require('node:events').EventEmitter)();
    const window = { isDestroyed: () => false, hide: () => console.log('hidden') };
    app.exit = code => process.exit(code);
    registerShutdown(app, process, () => window, async () => 'already-gone');
    setTimeout(() => process.exit(23), 2000);
  `;
  const result = spawnSync(process.execPath, ['-e', supervisor, launcher, '-e', gui, shutdown], {
    input: 'shutdown\n', encoding: 'utf8', timeout: 5000,
    env: { ...process.env, ISAACSIM_ELECTRON_EXECUTABLE: process.execPath },
  });
  assert.ifError(result.error);
  assert.equal(result.status, 0, result.stderr);
  assert.equal(result.stdout.trim(), 'hidden');
});
