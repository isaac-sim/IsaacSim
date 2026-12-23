// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// How this window starts its host.
//
// One of these arguments is load-bearing in a way nothing reports when it is missing.
// `--ui-backend` defaults to `native` on the host, which makes the host launch a client
// of its own -- so a window that omits it spawns a host that spawns a SECOND window.
// Both windows work. Both talk to the same host. The only symptom is that there are two.

import { test } from 'node:test';
import assert from 'node:assert/strict';
import { createRequire } from 'node:module';

const require = createRequire(import.meta.url);
const { hostArgs, hostEnvironment, TOKEN_VARIABLE } = require('../../dist/electron/host-args.cjs');

const base = { launcher: ['/repo/run.py', 'run', 'some_app', '--'], port: 8214 };
const pairFor = (args, flag) => args[args.indexOf(flag) + 1];

test('the host is told not to open a window of its own', () => {
  const args = hostArgs(base);
  assert.ok(args.includes('--ui-backend'), 'the front end must be stated, not defaulted');
  assert.equal(pairFor(args, '--ui-backend'), 'web');
});

test('the app launcher leads, unchanged', () => {
  const args = hostArgs(base);
  assert.deepEqual(args.slice(0, 4), base.launcher);
});

test('the shared host flags follow the launcher', () => {
  const afterSeparator = hostArgs(base).slice(base.launcher.length);
  assert.equal(afterSeparator[0], '--serve');
  assert.equal(pairFor(afterSeparator, '--port'), '8214');
});

test('app arguments come last, and only when given', () => {
  const bare = hostArgs(base);
  assert.equal(bare.at(-1), 'web');
  const args = hostArgs({ ...base, extra: ['--scene', '/s/tower.usda', '--viewport-hz', 4] });
  assert.deepEqual(args.slice(-4), ['--scene', '/s/tower.usda', '--viewport-hz', '4']);
});

test('numbers are stringified, because argv is strings', () => {
  const args = hostArgs({ ...base, port: 8215, extra: ['--viewport-hz', 2] });
  for (const value of args) assert.equal(typeof value, 'string');
  assert.equal(pairFor(args, '--port'), '8215');
});

test('a missing launcher is refused rather than spawning nothing useful', () => {
  assert.throws(() => hostArgs({ port: 1 }), /launcher/);
  assert.throws(() => hostArgs({ launcher: [], port: 1 }), /launcher/);
});

test('the host gets the launch token, and nothing in the app environment can replace it', () => {
  const token = 'f'.repeat(48);
  const env = hostEnvironment({ PATH: '/bin', [TOKEN_VARIABLE]: 'stale' }, { [TOKEN_VARIABLE]: 'app' }, token);
  assert.equal(env[TOKEN_VARIABLE], token);
  assert.equal(env.PATH, '/bin');
  assert.throws(() => hostEnvironment({}, {}, 'short'), /token/);
});
