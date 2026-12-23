// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// The viewport's camera selector.
//
// Two different things share one control. The built-in views are POSES on the viewport's
// own camera -- picking "Top" moves that camera and binds nothing, so the host has no way
// to report which one is showing. The scene cameras are authored prims, and the host does
// report which is bound. The control has to tell those apart.

import type { CameraOperations } from '../../dist/renderer/api-contracts.js';
import { view, cameras, renderVar, renderer, simulation } from '../helpers/host-fixtures.ts';
import { simulationState } from '../../dist/renderer/host-protocol.js';
import { test } from 'node:test';
import assert from 'node:assert/strict';

import {
  STANDARD_VIEWS,
  cameraLabel,
  createCameraSwitch,
  requestFor,
  sceneCameras,
  selectedOption,
} from '../../dist/renderer/panes/viewport-cameras.js';

const FREE = '/_OvRuntimePresentation/Viewports/Viewport1/Camera';
const settle = () => new Promise((resolve) => setImmediate(resolve));

function switchHarness(overrides: Partial<Parameters<typeof createCameraSwitch>[0]> = {}) {
  const calls: (string | CameraOperations)[] = [];
  const errors: string[] = [];
  const control = createCameraSwitch({
    restoreOutput: async () => {
      calls.push('restore');
    },
    applyCamera: async (request) => {
      calls.push(request);
    },
    onApplied: () => {
      calls.push('refresh');
    },
    onError: (error) => {
      assert.ok(error instanceof Error);
      errors.push(error.message);
    },
    ...overrides,
  });
  return { control, calls, errors };
}

test('changing an interactive camera does not replace the output', async () => {
  const { control, calls } = switchHarness();
  await control.choose('camera:/World/Front', view({ output: null }));
  assert.deepEqual(calls, [{ bind: '/World/Front' }, 'refresh']);
  assert.equal(control.value(), null);
});

test('authored camera changes restore first and apply exactly once after commit', async () => {
  const { control, calls } = switchHarness();
  await control.choose('camera:/World/Front', view({ output: renderVar() }));
  control.observe(view({ output: renderVar(), renderer: renderer({ pending: false }) }));
  control.observe(view({ output: renderVar(), renderer: renderer({ pending: true }) }));
  assert.deepEqual(calls, ['restore']);
  assert.equal(control.value(), 'camera:/World/Front');
  control.observe(view({ output: null, renderer: renderer({ pending: false }) }));
  control.observe(view({ output: null, renderer: renderer({ pending: false }) }));
  await settle();
  assert.deepEqual(calls, ['restore', { bind: '/World/Front' }, 'refresh']);
  assert.equal(control.value(), null);
});

test('standard views follow the same authored-output exit path', async () => {
  const { control, calls } = switchHarness();
  await control.choose('view:top', view({ output: renderVar() }));
  await control.choose('view:front', view({ output: renderVar() }));
  control.observe(view({ output: null, renderer: renderer({ pending: false }) }));
  await settle();
  assert.deepEqual(calls, ['restore', { standard_view: 'top' }, 'refresh']);
});

test('returning from a scene camera advances through the host state with no render product', async () => {
  const { control, calls, errors } = switchHarness();
  await control.choose('view:perspective', view({ output: renderVar() }));
  // Clearing the authored output leaves no product until the free camera is restored.
  const payload = simulation({
    views: [{ ...view(), output: null, stream_id: null, render_product_path: null }],
  });
  const report = simulationState(payload, '/state');
  control.observe(report.views[0] ?? null);
  await settle();
  assert.deepEqual(calls, ['restore', { standard_view: 'perspective' }, 'refresh']);
  assert.deepEqual(errors, []);
  assert.equal(control.value(), null);
});

test('a rejected restore or failed replacement never applies a camera to an authored product', async () => {
  const rejected = switchHarness({
    restoreOutput: async () => {
      throw new Error('busy');
    },
  });
  await rejected.control.choose('view:top', view({ output: renderVar() }));
  assert.deepEqual(rejected.errors, ['busy']);
  assert.deepEqual(rejected.calls, []);
  assert.equal(rejected.control.value(), null);
  const failed = switchHarness();
  await failed.control.choose('view:top', view({ output: renderVar() }));
  failed.control.observe(
    view({ output: renderVar(), renderer: renderer({ pending: false, error: 'restore failed' }) }),
  );
  assert.deepEqual(failed.errors, ['restore failed']);
  assert.deepEqual(failed.calls, ['restore']);
  assert.equal(failed.control.value(), null);
});

test('closing or reloading while restore is in flight cancels the deferred camera command', async () => {
  let resolve!: () => void;
  const { control, calls } = switchHarness({
    restoreOutput: () =>
      new Promise<void>((r) => {
        resolve = r;
      }),
  });
  const request = control.choose('view:top', view({ output: renderVar() }));
  control.cancel();
  resolve();
  await request;
  control.observe(view({ output: null, renderer: renderer({ pending: false }) }));
  await settle();
  assert.deepEqual(calls, []);
  assert.equal(control.value(), null);
});

test('a failed camera request clears the pending choice so it can be retried', async () => {
  const { control, errors } = switchHarness({
    applyCamera: async () => {
      throw new Error('camera missing');
    },
  });
  await control.choose('camera:/World/Front', view({ output: null }));
  assert.deepEqual(errors, ['camera missing']);
  assert.equal(control.value(), null);
});

const OTHER = '/_OvRuntimePresentation/Viewports/Viewport2/Camera';
const REPORT = cameras({
  available: ['/World/Projectile/Camera', '/World/ViewportCamera', FREE, OTHER],
  active: FREE,
  free: FREE,
});

test('the runtime own cameras are not offered', () => {
  // The host reports every camera the View can see, which includes the OTHER viewport's
  // free camera. Offering it would let a viewport point at another viewport's plumbing.
  assert.deepEqual(sceneCameras(REPORT), ['/World/Projectile/Camera', '/World/ViewportCamera']);
});

test('a view with no scene cameras still works', () => {
  assert.deepEqual(sceneCameras(cameras({ available: [FREE], free: FREE })), []);
  assert.deepEqual(sceneCameras(null), []);
});

test('a camera is labelled by its prim name', () => {
  assert.equal(cameraLabel('/World/Projectile/Camera'), 'Camera');
});

test('an unnamed path falls back to the path itself', () => {
  // A blank entry in a picker is worse than a long one.
  assert.equal(cameraLabel('/'), '/');
});

test('with nothing bound the control shows the view the HOST reports', () => {
  // Not a locally remembered one: that goes stale on a reload, or whenever anything but
  // this client moves the view.
  assert.equal(selectedOption(cameras({ ...REPORT, view: 'top' })), 'view:top');
});

test('a bound scene camera wins over the reported view', () => {
  const bound = cameras({ ...REPORT, active: '/World/ViewportCamera', view: 'top' });
  assert.equal(selectedOption(bound), 'camera:/World/ViewportCamera');
});

test('the other viewport camera never shows as a selection', () => {
  assert.equal(selectedOption(cameras({ ...REPORT, active: OTHER, view: 'front' })), 'view:front');
});

test('a host that reports no view falls back to perspective', () => {
  assert.equal(selectedOption(REPORT), 'view:perspective');
});

test('option values map to the request the host expects', () => {
  assert.deepEqual(requestFor('view:top'), { standard_view: 'top' });
  assert.deepEqual(requestFor('camera:/World/Cam'), { bind: '/World/Cam' });
});

test('an unrecognised value asks for nothing', () => {
  // Unknown choices must not produce a navigation operation.
  assert.equal(requestFor('nonsense'), null);
  assert.equal(requestFor(''), null);
});

test('perspective is offered first, as the way back to your own camera', () => {
  assert.equal(STANDARD_VIEWS[0], 'perspective');
});
