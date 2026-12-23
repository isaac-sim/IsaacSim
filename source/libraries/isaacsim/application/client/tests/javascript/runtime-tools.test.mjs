// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import test from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { createRequire } from 'node:module';
import vm from 'node:vm';
const require = createRequire(import.meta.url);
const tools = new URL('../../../../application_runtime/tools/', import.meta.url);

function run(name, overrides = {}) {
  const context = { require, module: { exports: {} }, __dirname: '/runtime/tools', console,
    process: { platform: 'linux', env: {}, argv: ['node', 'script'], execPath: '/node' }, ...overrides };
  vm.runInNewContext(readFileSync(new URL(name, tools), 'utf8'), context);
  return context;
}

test('runtime locator uses the Pixi distribution and reports a missing optional bridge', () => {
  const warnings = [];
  const context = run('runtime.cjs', { console: { warn: message => warnings.push(message) },
    process: { platform: 'linux', env: { ISAACSIM_PIXI_BUILD_PREFIX: '/pixi' } },
    require: name => name === 'node:fs'
      ? { existsSync: filename => filename === '/pixi/electron/electron' } : require(name) });
  assert.equal(context.module.exports.executable(), '/pixi/electron/electron');
  assert.equal(context.module.exports.textureTransport(), '/runtime/.build/textures/build/Release/texture_transport.node');
  assert.match(warnings[0], /build:textures/);
});

test('runtime locator supports an explicit distribution on Windows and rejects a missing binary', () => {
  const context = run('runtime.cjs', {
    process: { platform: 'win32', env: { ISAACSIM_ELECTRON_DIST: '/custom/electron' } },
    require: name => name === 'node:fs' ? { existsSync: () => true } : require(name) });
  assert.equal(context.module.exports.executable(), '/custom/electron/electron.exe');
  const missing = run('runtime.cjs', {
    require: name => name === 'node:fs' ? { existsSync: () => false } : require(name) });
  assert.throws(() => missing.module.exports.executable(), /install the Pixi runtime/);
});

test('native build propagates node-gyp failure instead of accepting a stale bridge', () => {
  const mockRequire = name => name === 'node:fs' ? { mkdirSync() {}, copyFileSync() {} }
    : name === 'node:child_process' ? { spawnSync: () => ({ status: 17 }) } : require(name);
  mockRequire.resolve = () => '/node-gyp.js';
  assert.equal(run('build-textures.cjs', { require: mockRequire }).process.exitCode, 17);
});

test('desktop entry preserves manifest data and rejects malformed JSON before startup', () => {
  const code = readFileSync(new URL('../../dist/electron/desktop-main.cjs', import.meta.url), 'utf8');
  let received;
  const context = { exports: {}, process: { env: { ISAACSIM_APPLICATION_MANIFEST: '{"title":"Example"}' } },
    require: () => ({ startMain: manifest => { received = manifest; } }) };
  vm.runInNewContext(code, context);
  assert.equal(received.title, 'Example');
  context.process.env.ISAACSIM_APPLICATION_MANIFEST = '{broken';
  received = null;
  assert.throws(() => vm.runInNewContext(code, context));
  assert.equal(received, null);
});
