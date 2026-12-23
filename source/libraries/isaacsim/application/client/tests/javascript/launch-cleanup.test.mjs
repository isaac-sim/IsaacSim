// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

import assert from 'node:assert/strict';
import { spawn } from 'node:child_process';
import { once } from 'node:events';
import { mkdtemp, readFile, rm, writeFile } from 'node:fs/promises';
import { createServer } from 'node:net';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { test } from 'node:test';
import { setTimeout as delay } from 'node:timers/promises';
import { fileURLToPath } from 'node:url';

const launcher = fileURLToPath(new URL('../../dist/electron/launch.cjs', import.meta.url));

for (const mode of ['exit', 'crash', 'hang', 'window-hang']) {
  test(`launcher drains host and inherited pipes after GUI ${mode}`, {
    skip: process.platform === 'win32', timeout: 20000,
  }, async () => {
    const directory = await mkdtemp(join(tmpdir(), 'viewer-cleanup-'));
    const fixture = join(directory, 'electron.cjs');
    const ready = join(directory, 'ready.json');
    await writeFile(fixture, `
      const {spawn} = require('node:child_process');
      const fs = require('node:fs');
      const server = "const server=require('node:net').createServer(); server.listen(0,'127.0.0.1',()=>process.send({port:server.address().port}));";
      const children = [false, true].map(detached => spawn(process.execPath, ['-e', server], {
        detached, stdio: ['ignore', 'ignore', 'inherit', 'ipc'],
      }));
      Promise.all(children.map(child => new Promise(resolve => child.once('message', row => {
        resolve({pid:child.pid, port:row.port});
      })))).then(rows => {
        const ready = () => {
          fs.writeFileSync(${JSON.stringify(ready)}, JSON.stringify({pid:process.pid, rows}));
          ${mode === 'exit' ? 'process.exit(23);' : "process.on('SIGTERM', () => {});"}
          ${mode === 'window-hang' ? "process.send({type:'shutdown-started'});" : ''}
        };
        process.send({type:'host-started', pid:children[1].pid}, ready);
      });
    `);
    const child = spawn(process.execPath, [launcher, fixture], {
      detached: true, stdio: ['ignore', 'ignore', 'pipe'],
      env: { ...process.env, ISAACSIM_EGL_PRESENTATION: '0', ISAACSIM_ELECTRON_EXECUTABLE: process.execPath },
    });
    let diagnostics = '';
    child.stderr.on('data', chunk => { diagnostics += chunk; });
    const exited = once(child, 'exit');
    let state;
    try {
      for (let attempt = 0; attempt < 100; attempt++) {
        try { state = JSON.parse(await readFile(ready, 'utf8')); break; }
        catch (error) { if (error.code !== 'ENOENT') throw error; }
        await delay(20);
      }
      assert.ok(state, `fixture did not start: ${diagnostics}`);
      if (mode === 'crash') process.kill(state.pid, 'SIGKILL');
      if (mode === 'hang') child.kill('SIGTERM');
      const result = await Promise.race([exited, delay(mode.endsWith('hang') ? 12000 : 8500, undefined, { ref: false }).then(() => 'timeout')]);
      assert.notEqual(result, 'timeout', `launcher left inherited pipes open: ${diagnostics}`);
      assert.deepEqual(result, [mode === 'exit' ? 23 : 143, null], diagnostics);
      for (const row of state.rows) {
        const server = createServer();
        try {
          server.listen(row.port, '127.0.0.1');
          await once(server, 'listening');
        } finally {
          await new Promise(resolve => server.close(resolve));
        }
      }
    } finally {
      for (const pid of [child.pid, state?.pid, state?.rows[1].pid].filter(Boolean)) {
        try { process.kill(-pid, 'SIGKILL'); }
        catch (error) { if (error.code !== 'ESRCH') throw error; }
      }
      await exited;
      await rm(directory, { recursive: true, force: true });
    }
  });
}
