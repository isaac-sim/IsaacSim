// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// The command registry: client handlers run locally and simulation controls use
// the host control API. Both menus and the toolbar route through `dispatch`.

import { jsonBody } from '../helpers/assertions.ts';
import { connection, simulations } from '../helpers/host-fixtures.ts';
import { test } from 'node:test';
import assert from 'node:assert/strict';

import * as api from '../../dist/renderer/api.js';
import * as commands from '../../dist/renderer/commands.js';
import * as state from '../../dist/renderer/state.js';

test('a registered verb runs its handler and never reaches the host', async (t) => {
  const fetches = t.mock.method(globalThis, 'fetch', async () => new Response('{}'));
  let ran = 0;
  const unregister = commands.register('local-verb', () => {
    ran += 1;
  });
  t.after(unregister);
  assert.equal(commands.handles('local-verb'), true);
  commands.dispatch('local-verb');
  assert.equal(ran, 1);
  assert.equal(fetches.mock.callCount(), 0);
});

test('an unregistered verb is submitted, and is a no-op without a session', async () => {
  assert.equal(commands.handles('play'), false);
  assert.equal(await commands.dispatch('play'), false);
});

test('an unknown host action fails locally without an HTTP command fallback', async (t) => {
  api.configure('http://host.test');
  const fetches = t.mock.method(
    globalThis,
    'fetch',
    async (url: string) =>
      new Response(String(url).endsWith('/connect') ? JSON.stringify(connection({ session_id: 's1' })) : '{}'),
  );
  await api.connect();
  t.after(() => {
    api.disconnect();
    api.configure(null);
    state.clearError();
  });
  const before = fetches.mock.callCount();
  assert.equal(await commands.dispatch('custom'), false);
  assert.equal(fetches.mock.callCount(), before);
  assert.match(state.get('error')?.message ?? '', /Unknown simulation action/);
});

for (const verb of ['play', 'resume', 'pause', 'step', 'stop']) {
  test(`${verb} uses its simulation action and accepts an empty response`, async (t) => {
    api.configure('http://host.test');
    const requests: string[] = [];
    t.mock.method(globalThis, 'fetch', async (raw: string, options: RequestInit = {}) => {
      const url = new URL(raw);
      if (url.pathname === '/connect') return Response.json(connection({ session_id: 'owner +1' }));
      if (url.pathname === '/disconnect') return Response.json({});
      if (url.pathname === '/simulations') return Response.json(simulations('world-7'));
      requests.push(url.pathname);
      assert.equal(url.searchParams.get('session'), 'owner +1');
      assert.equal(options.method, 'POST');
      assert.deepEqual(jsonBody(options), verb === 'step' ? { count: 3 } : {});
      return new Response(null, { status: ['step', 'stop'].includes(verb) ? 202 : 204 });
    });
    t.after(() => {
      api.disconnect();
      api.configure(null);
    });
    await api.connect();
    assert.equal(verb === 'step' ? await commands.run(verb, { count: 3 }) : await commands.dispatch(verb), true);
    assert.deepEqual(requests, [`/simulations/world-7:${verb === 'play' ? 'resume' : verb}`]);
    assert.equal(state.get('error'), null);
  });
}

for (const [code, status] of [
  ['NOT_FOUND', 404],
  ['DEADLINE_EXCEEDED', 504],
  ['PERMISSION_DENIED', 403],
] as const) {
  test(`playback surfaces ${code} without retrying or falling back`, async (t) => {
    api.configure('http://host.test');
    let submissions = 0;
    t.mock.method(globalThis, 'fetch', async (raw: string) => {
      const url = new URL(raw);
      if (url.pathname === '/connect') return Response.json(connection());
      if (url.pathname === '/disconnect') return Response.json({});
      if (url.pathname === '/simulations') return Response.json(simulations());
      assert.equal(url.pathname, '/simulations/test-world:resume');
      submissions++;
      return Response.json({ code, message: 'Rejected' }, { status });
    });
    t.after(() => {
      api.disconnect();
      api.configure(null);
      state.clearError();
    });
    await api.connect();
    assert.equal(await commands.dispatch('play'), false);
    assert.equal(submissions, 1);
    assert.match(state.get('error')?.message ?? '', new RegExp(code));
  });
}

test('a verb cannot be claimed twice, and unregistering frees it', () => {
  const unregister = commands.register('twice', () => {});
  assert.throws(() => commands.register('twice', () => {}), /already/);
  unregister();
  assert.equal(commands.handles('twice'), false);
  commands.register('twice', () => {})();
});

test('a handler must be a function', () => {
  // @ts-expect-error Exercise malformed input at the runtime boundary.
  assert.throws(() => commands.register('bad', null), /function/);
});

test('menu input during startup waits for local handlers and never reaches the host', (t) => {
  const fetches = t.mock.method(globalThis, 'fetch', async () => new Response('{}'));
  const menu = commands.deferMenuCommands();
  let toggles = 0;
  menu.dispatch('startup-menu-toggle');
  assert.equal(toggles, 0);
  t.after(
    commands.register('startup-menu-toggle', () => {
      toggles++;
    }),
  );
  menu.activate();
  assert.equal(toggles, 1);
  menu.activate();
  assert.equal(toggles, 1, 'activation cannot replay startup input');
  menu.dispatch('startup-menu-toggle');
  assert.equal(toggles, 2);
  assert.equal(fetches.mock.callCount(), 0);
});

for (const firstAction of ['stop', 'stale-resume']) {
  test(`${firstAction} invalidates discovery for the next action without a state poll or replay`, async (t) => {
    api.configure('http://host.test');
    let discoveries = 0;
    const actions: string[] = [];
    t.mock.method(globalThis, 'fetch', async (raw: string) => {
      const url = new URL(raw);
      if (url.pathname === '/connect') return Response.json(connection());
      if (url.pathname === '/disconnect') return Response.json({});
      if (url.pathname === '/simulations') return Response.json(simulations(++discoveries === 1 ? 'old' : 'new'));
      actions.push(url.pathname);
      if (firstAction === 'stale-resume' && actions.length === 1)
        return Response.json({ code: 'NOT_FOUND', message: 'Replaced' }, { status: 404 });
      return new Response(null, { status: url.pathname.endsWith(':stop') ? 202 : 204 });
    });
    t.after(() => {
      api.disconnect();
      api.configure(null);
      state.clearError();
    });
    await api.connect();
    if (firstAction === 'stop') await api.submit('stop');
    else await assert.rejects(api.submit('resume'), { code: 'NOT_FOUND' });
    assert.equal(actions.length, 1, 'mutations are never replayed automatically');
    await api.submit('resume');
    assert.deepEqual(actions, [
      `/simulations/old:${firstAction === 'stop' ? 'stop' : 'resume'}`,
      '/simulations/new:resume',
    ]);
    assert.equal(discoveries, 2);
  });
}
