// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

import assert from 'node:assert/strict';
import { createRequire } from 'node:module';
import { test } from 'node:test';

const require = createRequire(import.meta.url);
const { graphicsLaunch, restoreHostGraphicsEnvironment, ENABLED } = require('../../dist/electron/graphics-launch.cjs');
const { browserWindowOptions } = require('../../dist/electron/main-process-contract.cjs');
const { hostEnvironment } = require('../../dist/electron/host-args.cjs');
const options = { platform: 'linux', exists: () => true, env: { DISPLAY: ':1' }, args: ['.', '--example'] };

test('NVIDIA EGL keeps the sandbox and uses an opaque alpha-capable window', () => {
  const result = graphicsLaunch(options);
  assert.deepEqual(result.args, ['--use-gl=angle', '--use-angle=gl-egl', '--ozone-platform=x11', '.', '--example']);
  assert.equal(result.env[ENABLED], '1');
  assert.match(result.env.LD_PRELOAD, /nvidia-drm_gbm.so$/);
  const window = browserWindowOptions('/client', 'App', result.env);
  assert.equal(window.transparent, true);
  assert.equal(window.backgroundColor, '#1b1d21');
  assert.equal(window.webPreferences.sandbox, true);
  assert.deepEqual(options.env, { DISPLAY: ':1' });
});

test('unsupported sessions, missing drivers, opt-out and explicit switches preserve default graphics', () => {
  for (const override of [
    { platform: 'win32' }, { platform: 'darwin' }, { exists: () => false },
    { exists: name => !name.endsWith('_gbm.so') },
    { env: {} }, { env: { DISPLAY: ':1', WAYLAND_DISPLAY: 'wayland-0' } },
    { env: { DISPLAY: ':1', XDG_SESSION_TYPE: 'wayland' } },
    { env: { DISPLAY: ':1', ISAACSIM_EGL_PRESENTATION: '0' } },
    { env: { DISPLAY: ':1', GBM_BACKEND: 'other' } },
    { env: { DISPLAY: ':1', __EGL_VENDOR_LIBRARY_FILENAMES: '/custom.json' } },
    ...['--disable-gpu', '--use-angle=vulkan', '--use-gl=desktop', '--ozone-platform=wayland'].map(arg => ({ args: ['.', arg] })),
  ]) {
    const input = { ...options, ...override };
    const result = graphicsLaunch(input);
    assert.deepEqual(result.args, input.args);
    assert.deepEqual(result.env, input.env);
    assert.equal(browserWindowOptions('/client', 'App', result.env).transparent, undefined);
  }
});

test('Electron-only environment changes do not reach the host or overwrite user settings', () => {
  for (const original of [{ DISPLAY: ':1' }, { DISPLAY: ':1', LD_PRELOAD: '/custom.so', GBM_BACKEND: 'nvidia-drm' }]) {
    const result = graphicsLaunch({ ...options, env: original });
    assert.deepEqual(restoreHostGraphicsEnvironment(result.env), original);
    assert.deepEqual(hostEnvironment(result.env, { GBM_BACKEND: 'host-override' }, 'a'.repeat(32)),
      { ...original, GBM_BACKEND: 'host-override', ISAACSIM_APP_TOKEN: 'a'.repeat(32) });
  }
});
