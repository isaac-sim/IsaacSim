// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import { capabilities, connection, simulation, simulations, view } from '../helpers/host-fixtures.ts';
import test from 'node:test';
import assert from 'node:assert/strict';
import { HostClient } from '../../dist/renderer/host-client.js';
import { ApiError } from '../../dist/renderer/errors.js';

test('independent clients never share sessions or discovery', async (t) => {
  t.mock.method(globalThis, 'fetch', async (url: string) => {
    const id = new URL(url).hostname;
    return new Response(
      JSON.stringify(
        url.endsWith('/connect')
          ? connection({ session_id: id, capabilities: { stage_writes: id === 'first.test' } })
          : simulations(id),
      ),
    );
  });
  const first = new HostClient();
  const second = new HostClient();
  first.configure('http://first.test');
  second.configure('http://second.test');
  await Promise.all([first.connect(), second.connect()]);
  assert.equal(first.session(), 'first.test');
  assert.equal(second.session(), 'second.test');
  assert.equal((await first.capabilities({ refresh: false })).stage_writes, true);
  assert.equal((await second.capabilities({ refresh: false })).stage_writes, false);
  assert.equal((await first.worldState.describe()).simulation_id, 'first.test');
  assert.equal((await second.worldState.describe()).simulation_id, 'second.test');
  first.configure(null);
  assert.equal(first.session(), null);
  assert.equal(second.session(), 'second.test');
  const { readSimulationTime } = second.worldState;
  await assert.rejects(readSimulationTime(), /Invalid simulation time/);
});

test('typed request errors preserve the host code and details', async (t) => {
  t.mock.method(
    globalThis,
    'fetch',
    async () =>
      new Response(
        JSON.stringify({
          code: 'not_found',
          message: 'No such scene',
          details: { path: '/missing' },
        }),
        { status: 404 },
      ),
  );
  const client = new HostClient();
  client.configure('http://host.test');
  await assert.rejects(client.request('/scene'), (error) => {
    assert(error instanceof ApiError);
    assert.equal(error.code, 'not_found');
    assert.deepEqual(error.details, { path: '/missing' });
    return true;
  });
});

test('a late connection cannot overwrite a replacement host session', async (t) => {
  let completeOld!: (response: Response) => void;
  t.mock.method(globalThis, 'fetch', (url: string) =>
    url.includes('old.test')
      ? new Promise((resolve) => {
          completeOld = resolve;
        })
      : Promise.resolve(Response.json(connection({ session_id: 'new', capabilities: { stage_writes: false } }))),
  );
  const client = new HostClient();
  client.configure('http://old.test');
  const pending = client.connect();
  client.configure('http://new.test');
  await client.connect();
  completeOld(Response.json(connection({ session_id: 'old', capabilities: { stage_writes: true } })));
  await assert.rejects(pending, { name: 'AbortError' });
  assert.equal(client.session(), 'new');
  assert.equal((await client.capabilities({ refresh: false })).stage_writes, false);
});

test('invalid required connection fields fail before publishing a session', async (t) => {
  const client = new HostClient();
  client.configure('http://host.test');
  t.mock.method(globalThis, 'fetch', async () =>
    Response.json({ session_id: 'bad', role: 'constructor', capabilities: {} }),
  );
  await assert.rejects(client.connect(), /capabilities.verbs: expected array/);
  assert.equal(client.session(), null);
});

test('state polling keeps working after closing a non-final viewport', async (t) => {
  let closed = false;
  t.mock.method(globalThis, 'fetch', async (url: string) =>
    Response.json(
      url.endsWith('/simulations')
        ? simulations()
        : simulation({ views: [closed ? null : view({ index: 0 }), view({ index: 7 })] }),
    ),
  );
  const client = new HostClient();
  client.configure('http://host.test');
  await client.state();
  closed = true;
  for (let poll = 0; poll < 3; poll++) {
    const payload = await client.state();
    assert.ok('views' in payload);
    assert.deepEqual(payload.views, [null, view({ index: 7 })]);
  }
  assert.equal((await client.worldState.describe()).simulation_id, 'test-world');
});

test('transport diagnostics do not expose session parameters', async (t) => {
  const client = new HostClient();
  const path = '/camera?session=private-session&view=1';
  const safeError = (error: unknown) => {
    assert.ok(error instanceof Error);
    assert.match(error.message, /camera/);
    assert.doesNotMatch(error.message, /private-session|session=|\?/);
    return true;
  };
  await assert.rejects(client.request(path), safeError);
  client.configure('http://host.test');
  t.mock.method(globalThis, 'fetch', async () => Response.json([], { status: 500 }));
  await assert.rejects(client.request(path), safeError);
});

for (const change of ['configure', 'disconnect', 'reconnect', 'unknown_session', 'refresh'] as const) {
  test(`a pending capability response cannot overwrite ${change}`, async (t) => {
    let completeOld!: (response: Response) => void;
    let writable = false;
    let refreshes = 0;
    t.mock.method(globalThis, 'fetch', async (input: string) => {
      const url = new URL(input);
      if (url.pathname === '/connect')
        return Response.json(connection({ session_id: 'same-session', capabilities: { stage_writes: writable } }));
      if (url.pathname === '/disconnect') return Response.json({});
      if (url.pathname === '/expired')
        return Response.json({ code: 'unknown_session', message: 'Session expired' }, { status: 401 });
      assert.equal(url.pathname, '/capabilities');
      if (++refreshes === 1)
        return new Promise<Response>((resolve) => {
          completeOld = resolve;
        });
      return Response.json(capabilities({ stage_writes: writable }));
    });
    const client = new HostClient();
    client.configure('http://host.test');
    await client.connect();
    assert.equal((await client.capabilities({ refresh: false })).stage_writes, false);
    const pending = client.capabilities();
    const settled =
      change === 'refresh'
        ? pending.then((value) =>
            assert.equal(value.stage_writes, false, 'Overlapping refreshes still resolve normally'),
          )
        : assert.rejects(pending, { name: 'AbortError' });
    writable = true;
    if (change === 'configure') client.configure('http://replacement.test');
    if (change === 'disconnect') client.disconnect();
    if (change === 'reconnect') await client.connect();
    if (change === 'unknown_session')
      await assert.rejects(client.request('/expired?session=same-session'), { code: 'unknown_session' });
    if (change === 'refresh') await client.capabilities();
    assert.equal((await client.capabilities({ refresh: false })).stage_writes, true);
    assert.equal(refreshes, change === 'reconnect' ? 1 : 2);
    completeOld(Response.json(capabilities({ stage_writes: false })));
    await settled;
    assert.equal((await client.capabilities({ refresh: false })).stage_writes, true);
    assert.equal(refreshes, change === 'reconnect' ? 1 : 2, 'A late response must not discard the new advertisement');
  });
}

test('cancelled capability reads never publish or bypass an already-aborted signal', async (t) => {
  let complete!: (response: Response) => void;
  let requests = 0;
  t.mock.method(globalThis, 'fetch', async (_input: string, options: RequestInit = {}) => {
    if (++requests === 1) {
      assert.ok(options.signal);
      // A response can finish as a caller cancels; do not depend on fetch rejecting it.
      return new Promise<Response>((resolve) => {
        complete = resolve;
      });
    }
    return Response.json(capabilities({ stage_writes: true }));
  });
  const client = new HostClient();
  client.configure('http://host.test');
  const controller = new AbortController();
  const pending = client.capabilities({ refresh: false, signal: controller.signal });
  const reason = new Error('Panel closed');
  controller.abort(reason);
  complete(Response.json(capabilities({ stage_writes: false })));
  await assert.rejects(pending, (error) => error === reason);
  assert.equal((await client.capabilities({ refresh: false })).stage_writes, true);
  assert.equal(requests, 2, 'The cancelled fallback must not populate retained capabilities');
  await assert.rejects(client.capabilities({ refresh: false, signal: controller.signal }), (error) => error === reason);
  assert.equal(requests, 2, 'Reusing a known value must respect cancellation without another request');
});
