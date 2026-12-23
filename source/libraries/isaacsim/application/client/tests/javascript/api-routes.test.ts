// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// App routes: an app extends the route table instead of calling fetch() itself, so
// api.js stays the only place that talks to the host.

import { jsonBody, present } from '../helpers/assertions.ts';
import type { TestContext } from 'node:test';
import { connection, capabilities, cameraData, simulations, renderVars, renderer } from '../helpers/host-fixtures.ts';
import { test } from 'node:test';
import assert from 'node:assert/strict';

import * as api from '../../dist/renderer/api.js';

function setup(t: TestContext) {
  api.configure('http://host.test');
  const fetches = t.mock.method(globalThis, 'fetch', async () => new Response('{"ok": true}'));
  t.after(() => {
    api.clearRoutes();
    api.configure(null);
  });
  return fetches;
}

test('a registered GET route is called with its query', async (t) => {
  const fetches = setup(t);
  api.registerRoutes({ widgets: { path: '/widgets' } });
  assert.deepEqual(await api.call('widgets', { query: { view: 2 } }), { ok: true });
  const [url, options] = present(fetches.mock.calls[0]).arguments;
  assert.equal(url, 'http://host.test/widgets?view=2');
  assert.equal(present(options).method, undefined);
});

test('a write route posts its body as JSON', async (t) => {
  const fetches = setup(t);
  api.registerRoutes({ poke: { path: '/poke', method: 'post' } });
  await api.call('poke', { body: { a: 1 } });
  const [url, options] = present(fetches.mock.calls[0]).arguments;
  assert.equal(url, 'http://host.test/poke');
  assert.equal(present(options).method, 'POST');
  assert.equal(present(options).body, '{"a":1}');
});

test('a session route is refused before it is sent when not connected', async (t) => {
  const fetches = setup(t);
  api.registerRoutes({ author: { path: '/author', method: 'POST', session: true } });
  await assert.rejects(api.call('author'), /not connected/);
  assert.equal(fetches.mock.callCount(), 0);
});

test('unknown, duplicate and malformed routes are refused', async (t) => {
  setup(t);
  await assert.rejects(api.call('nope'), /unknown route/);
  api.registerRoutes({ once: { path: '/once' } });
  assert.throws(() => api.registerRoutes({ once: { path: '/once' } }), /already/);
  assert.throws(() => api.registerRoutes({ rel: { path: 'relative' } }), /path/);
});

test('the launch token goes to /connect, and viewport writes carry the session', async (t) => {
  const fetches = t.mock.method(
    globalThis,
    'fetch',
    async (url: string) =>
      new Response(
        url.endsWith('/capabilities')
          ? '{}'
          : JSON.stringify({ ...connection({ session_id: 's1' }), paths: [], hits: [] }),
      ),
  );
  api.configure('http://host.test', 'launch-token-0123456789');
  t.after(() => {
    api.disconnect();
    api.configure(null);
  });
  await api.connect();
  const [, connectOptions] = present(fetches.mock.calls[0]).arguments;
  assert.deepEqual(jsonBody(connectOptions).token, 'launch-token-0123456789');
  await api.pick(1, { x: 0.5, y: 0.5 });
  await api.changeManagedViewport('update', { id: 'pane', visible: true, width: 640, height: 480 });
  await api.selectInViewport(['/World']);
  const urls = fetches.mock.calls.slice(1).map((call) => call.arguments[0]);
  assert.deepEqual(urls, [
    'http://host.test/pick?view=1&session=s1',
    'http://host.test/managed-viewports/update?session=s1',
    'http://host.test/selection?session=s1',
  ]);
});

test('a visualizer edit posts its body to the action route with the authoring session', async (t) => {
  const fetches = t.mock.method(
    globalThis,
    'fetch',
    async (url: string) =>
      new Response(url.endsWith('/capabilities') ? '{}' : JSON.stringify(connection({ session_id: 's3' }))),
  );
  api.configure('http://host.test');
  t.after(() => {
    api.disconnect();
    api.configure(null);
  });
  assert.throws(() => api.editVisualizer('put', { name: 'gizmo' }), /not connected/);
  assert.equal(fetches.mock.callCount(), 0);
  await api.connect();
  const body = { name: 'gizmo', object: 'handle', value: { position: [1, 2, 3] } };
  await api.editVisualizer('put', body);
  const [url, options] = present(fetches.mock.calls.at(-1)).arguments;
  assert.equal(url, 'http://host.test/visualizer/put?session=s3');
  assert.equal(present(options).method, 'POST');
  assert.deepEqual(jsonBody(options), body);
});

test('without a launch token /connect sends none', async (t) => {
  const fetches = t.mock.method(
    globalThis,
    'fetch',
    async (url: string) =>
      new Response(url.endsWith('/capabilities') ? '{}' : JSON.stringify(connection({ session_id: 's2' }))),
  );
  api.configure('http://host.test');
  t.after(() => {
    api.disconnect();
    api.configure(null);
  });
  await api.connect();
  assert.equal('token' in jsonBody(present(fetches.mock.calls[0]).arguments[1]), false);
});

test('UI reads and disconnect carry the client session', async (t) => {
  const fetches = t.mock.method(globalThis, 'fetch', async (url: string) =>
    Response.json(
      {
        '/connect': connection({ session_id: 'client-a' }),
        '/state': { viewport_sources: [] },
        '/capabilities': capabilities(),
        '/viewport': { cameras: { active: '/Spectator', free: '/Spectator', world_up: [0, 0, 1] } },
        '/simulations': simulations(),
        '/rendervars': renderVars(),
      }[new URL(url).pathname] ?? (new URL(url).pathname.endsWith(':read') ? cameraData() : {}),
    ),
  );
  api.configure('http://host.test');
  t.after(() => {
    api.disconnect();
    api.configure(null);
  });
  assert.equal((await api.connect()).capabilities.view_capacity, null);
  await api.state();
  await api.capabilities();
  await api.cameraState(0);
  await api.renderVars(0);
  api.disconnect();
  assert.deepEqual(
    fetches.mock.calls
      .slice(1)
      .map((call) => new URL(String(call.arguments[0])))
      .filter((url) => ['/state', '/capabilities', '/viewport', '/rendervars', '/disconnect'].includes(url.pathname))
      .map((url) => url.searchParams.get('session')),
    ['client-a', 'client-a', 'client-a', 'client-a', 'client-a'],
  );
});

for (const method of ['state', 'capabilities'] as const) {
  test(`${method} invalidates an expired session so polling can reconnect`, async (t) => {
    api.configure('http://host.test');
    let connected = 0;
    t.mock.method(globalThis, 'fetch', async (url: string) =>
      url.endsWith('/connect')
        ? Response.json(connection({ session_id: `session-${++connected}`, capabilities: {} }))
        : Response.json({ code: 'unknown_session', message: 'Expired' }, { status: 401 }),
    );
    t.after(() => {
      api.disconnect();
      api.configure(null);
    });
    await api.connect();
    await assert.rejects(api[method](), { code: 'unknown_session' });
    assert.equal(api.session(), null);
    await api.connect();
    assert.equal(api.session(), 'session-2');
  });
}

test('a delayed rejection for the previous session preserves the replacement', async (t) => {
  api.configure('http://host.test');
  let connected = 0;
  let rejectOld!: (response: Response) => void;
  t.mock.method(globalThis, 'fetch', async (url: string) =>
    url.endsWith('/connect')
      ? Response.json(connection({ session_id: `session-${++connected}`, capabilities: {} }))
      : new Promise((resolve) => {
          rejectOld = resolve;
        }),
  );
  t.after(() => {
    api.disconnect();
    api.configure(null);
  });
  await api.connect();
  const oldRequest = api.state();
  await api.connect();
  rejectOld(Response.json({ code: 'unknown_session' }, { status: 401 }));
  await assert.rejects(oldRequest, { code: 'unknown_session' });
  assert.equal(api.session(), 'session-2');
});

test('a renderer switch names the renderer only when the caller does', async (t) => {
  const fetches = t.mock.method(globalThis, 'fetch', async (url: string) =>
    Response.json(
      url.includes('/renderer')
        ? renderer({ current: 'OpenGL', renderer: 'lite.gl', requested: 'Lit', requested_renderer: 'full.rtx' })
        : url.endsWith('/capabilities')
          ? {}
          : connection({ session_id: 's3' }),
    ),
  );
  api.configure('http://host.test');
  t.after(() => {
    api.disconnect();
    api.configure(null);
  });
  await api.connect();
  const state = await api.setRenderer('Lit', 1, 'full.rtx');
  assert.equal(state.requested_renderer, 'full.rtx');
  await api.setRenderer('OpenGL');
  const calls = fetches.mock.calls.filter((call) => String(call.arguments[0]).includes('/renderer'));
  assert.deepEqual(
    calls.map((call) => [call.arguments[0], jsonBody(call.arguments[1])]),
    [
      ['http://host.test/renderer?view=1&session=s3', { mode: 'Lit', renderer: 'full.rtx' }],
      ['http://host.test/renderer?view=0&session=s3', { mode: 'OpenGL' }],
    ],
  );
});
