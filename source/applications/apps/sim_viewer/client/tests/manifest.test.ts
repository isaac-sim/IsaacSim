// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// This app's manifests, as the framework will read them.

import test from 'node:test';
import assert from 'node:assert/strict';
import path from 'node:path';
import { createRequire } from 'node:module';

import manifest from '../dist/renderer/manifest.js';
import { present, normalizeAppManifest, normalizeManifest, hostArgs } from './framework.ts';

const require = createRequire(import.meta.url);
const { appManifest } = require('../dist/main-manifest.cjs') as typeof import('../dist/main-manifest.cjs');

test('the renderer manifest is one the framework accepts', () => {
  const normalized = normalizeAppManifest(manifest);
  assert.equal(normalized.title, 'Isaac Sim Viewer');
  assert.deepEqual(normalized.builtinPanels, ['toolbar', 'stage', 'property', 'content', 'viewports']);
});

test('the toolbar is enabled through the shared panel list', () => {
  assert.ok(manifest.panels.includes('toolbar'));
  assert.equal(Object.hasOwn(manifest, 'transport'), false);
});

test('the main manifest is one the framework accepts, with the same title', () => {
  const normalized = normalizeManifest(appManifest({}, 'linux'));
  assert.equal(normalized.title, manifest.title);
  assert.equal(normalized.envPrefix, 'SIM_VIEWER');
  assert.equal(normalized.rendererEntry, 'index.js');
  assert.ok(path.isAbsolute(normalized.rendererDir));
});

test('direct Electron launches prepare Pixi through the supported isaacsim-cli wrapper', () => {
  const host = present(appManifest({}, 'linux').host);
  assert.match(host.command, /isaacsim-cli\.sh$/);
  assert.deepEqual(host.launcher, ['run', 'applications.sim_viewer', '--']);
  const windows = present(appManifest({}, 'win32').host);
  assert.equal(windows.command, 'cmd.exe');
  assert.deepEqual(windows.launcher.slice(0, 3), ['/d', '/s', '/c']);
  assert.match(present(windows.launcher[3]), /isaacsim-cli\.bat$/);
  const explicit = present(appManifest({ SIM_VIEWER_PYTHON: '/py' }, 'linux').host);
  assert.equal(explicit.command, '/py');
  assert.match(present(explicit.launcher[0]), /source[\\/]cli[\\/]_run\.py$/);
  assert.equal(present(host.env).PYTHONDONTWRITEBYTECODE, '1');
});

test('scene reaches the host only when asked for', () => {
  const bare = present(appManifest({}, 'linux').host);
  assert.deepEqual(bare.extraArgs, []);
  const host = present(appManifest({ SIM_VIEWER_SCENE: '/s/tower.usda' }, 'linux').host);
  const args = hostArgs({ launcher: host.launcher, port: 8214, extra: present(host.extraArgs) });
  assert.deepEqual(args.slice(-2), ['--scene', '/s/tower.usda']);
  assert.equal(args[args.indexOf('--ui-backend') + 1], 'web');
});

test('a prepared host starts directly in the validated Python environment', () => {
  const launch = {
    command: '/prepared/python',
    launcher: ['/viewer/host.py'],
    extraArgs: ['--scene', '/scene with spaces.usda', '--ui-backend', 'web', '--port', '8239'],
  };
  const host = present(
    appManifest({
      SIM_VIEWER_HOST_LAUNCH: JSON.stringify(launch),
      SIM_VIEWER_SCENE: '/stale.usda',
    }).host,
  );
  assert.equal(host.command, launch.command);
  assert.deepEqual(host.launcher, launch.launcher);
  assert.deepEqual(host.extraArgs, launch.extraArgs);
  const args = hostArgs({ launcher: host.launcher, port: 8239, extra: present(host.extraArgs) });
  assert.equal(args[args.lastIndexOf('--ui-backend') + 1], 'web');
});

test('malformed prepared launches fail explicitly', () => {
  for (const value of ['{', '{}', JSON.stringify({ command: '/py', launcher: [], extraArgs: [] })]) {
    assert.throws(() => appManifest({ SIM_VIEWER_HOST_LAUNCH: value }));
  }
});
