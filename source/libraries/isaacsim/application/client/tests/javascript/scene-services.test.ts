// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

import test from 'node:test';
import assert from 'node:assert/strict';
import { HostClient, createSceneServices } from '@isaacsim/application/services';
import {
  attribute,
  capabilities,
  connection,
  primMetadata,
  simulation,
  simulations,
} from '../helpers/host-fixtures.ts';

function deferred<T>() {
  let resolve!: (value: T) => void;
  const promise = new Promise<T>((complete) => {
    resolve = complete;
  });
  return { promise, resolve };
}

const settle = () => new Promise<void>((resolve) => setImmediate(resolve));

function metadata(simulationId: string) {
  return primMetadata({
    simulation_id: simulationId,
    paths: ['/Cube'],
    attributes: [attribute({ name: 'mass', type_name: 'double', lanes: 1 })],
  });
}

function mass(value: number) {
  return {
    read_watermark_ns: 1,
    result_sets: [
      {
        simulation_time_ns: 1,
        attributes: ['usd-path', 'mass'],
        columns: [{ packed_string: { values: ['/Cube'] } }, { packed_double: { values: [value] } }],
      },
    ],
  };
}

test('public scene services isolate property reads and write queues across hosts with the same session ID', async (t) => {
  const values = new Map([
    ['first.test', 1],
    ['second.test', 2],
  ]);
  const firstDispatched = deferred<void>();
  const releaseFirst = deferred<void>();
  const writes: { host: string; value: number }[] = [];
  t.after(() => releaseFirst.resolve());
  t.mock.method(globalThis, 'fetch', async (input: string, options: RequestInit = {}) => {
    const url = new URL(input);
    const simulationId = `${url.hostname}-world`;
    assert.ok(values.has(url.hostname), 'Requests must stay on one of the configured hosts');
    if (url.pathname === '/connect') return Response.json(connection({ session_id: 'same-session' }));
    if (url.pathname === '/state') {
      assert.equal(url.searchParams.get('session'), 'same-session');
      return Response.json(simulation());
    }
    if (url.pathname === '/simulations') return Response.json(simulations(simulationId));
    if (url.pathname === '/prim/metadata') return Response.json(metadata(simulationId));
    assert.ok(url.pathname.startsWith(`/simulations/${simulationId}/`), 'A request must use its own host resource');
    if (url.pathname.endsWith(':read')) return Response.json(mass(values.get(url.hostname)!));
    assert.ok(url.pathname.endsWith(':write'));
    assert.equal(url.searchParams.get('session'), 'same-session');
    assert.equal(typeof options.body, 'string');
    const body = JSON.parse(options.body as string);
    const update = body.write[0].update;
    assert.deepEqual(update.keys.packed_string.values, ['/Cube']);
    assert.deepEqual(update.attributes, ['mass']);
    const value: number = update.columns[0].packed_double.values[0];
    writes.push({ host: url.hostname, value });
    if (url.hostname === 'first.test') {
      firstDispatched.resolve();
      await releaseFirst.promise;
    }
    values.set(url.hostname, value);
    return Response.json({});
  });

  const firstClient = new HostClient(),
    secondClient = new HostClient();
  firstClient.configure('http://first.test');
  secondClient.configure('http://second.test');
  t.after(() => {
    firstClient.configure(null);
    secondClient.configure(null);
  });
  const first = createSceneServices(firstClient),
    second = createSceneServices(secondClient);
  assert.equal(first.properties.isConnected(), false);
  await Promise.all([firstClient.connect(), secondClient.connect()]);
  assert.equal(first.properties.isConnected(), true);
  assert.equal(second.properties.isConnected(), true);
  const before = await Promise.all([first.properties.inspect(['/Cube']), second.properties.inspect(['/Cube'])]);
  assert.deepEqual(
    before.map((result) => result.attributes[0]?.value),
    [1, 2],
  );

  const firstWrite = first.properties.write(['/Cube'], 'mass', { kind: 'set', value: 9 }, 0);
  await firstDispatched.promise;
  const secondWrite = second.properties.write(['/Cube'], 'mass', { kind: 'set', value: 19 }, 0);
  try {
    await settle();
    assert.deepEqual(writes, [
      { host: 'first.test', value: 9 },
      { host: 'second.test', value: 19 },
    ]);
    await secondWrite;
    assert.equal(values.get('first.test'), 1, 'The first host write is still waiting');
    assert.equal((await second.properties.inspect(['/Cube'])).attributes[0]?.value, 19);
  } finally {
    releaseFirst.resolve();
    await Promise.allSettled([firstWrite, secondWrite]);
  }
  await firstWrite;
  assert.equal((await first.properties.inspect(['/Cube'])).attributes[0]?.value, 9);
  firstClient.configure(null);
  assert.equal(first.properties.isConnected(), false);
  assert.equal(second.properties.isConnected(), true);
  assert.equal((await second.properties.inspect(['/Cube'])).attributes[0]?.value, 19);
});

for (const scenario of [
  { service: 'properties', blocked: '/prim/metadata' },
  { service: 'properties', blocked: ':read' },
  { service: 'stage', blocked: '/state' },
  { service: 'stage', blocked: '/capabilities' },
  { service: 'stage', blocked: ':read' },
] as const) {
  test(`${scenario.service} cancellation reaches the pending ${scenario.blocked} request`, async (t) => {
    const started = deferred<AbortSignal>();
    const paths: string[] = [];
    t.mock.method(globalThis, 'fetch', async (input: string, options: RequestInit = {}) => {
      const path = new URL(input).pathname;
      paths.push(path);
      if (path.endsWith(scenario.blocked)) {
        const signal = options.signal;
        assert.ok(signal, 'Service reads must pass cancellation to the transport');
        started.resolve(signal);
        return new Promise<Response>((_resolve, reject) => {
          if (signal.aborted) reject(signal.reason);
          else signal.addEventListener('abort', () => reject(signal.reason), { once: true });
        });
      }
      if (path === '/state') return Response.json(simulation());
      if (path === '/capabilities') return Response.json(capabilities());
      if (path === '/simulations') return Response.json(simulations('cancel-world'));
      if (path === '/prim/metadata') return Response.json(metadata('cancel-world'));
      assert.fail(`Unexpected request: ${path}`);
    });
    const client = new HostClient();
    client.configure('http://cancel.test');
    const services = createSceneServices(client);
    const controller = new AbortController();
    t.after(() => {
      controller.abort();
      client.configure(null);
    });
    const pending =
      scenario.service === 'properties'
        ? services.properties.inspect(['/Cube'], { signal: controller.signal })
        : services.stage.readHierarchy(null, 2, { signal: controller.signal });
    const requestSignal = await started.promise;
    const reason = new Error('Panel closed');
    const requestCount = paths.length;
    controller.abort(reason);
    await assert.rejects(pending, (error) => error === reason);
    assert.equal(requestSignal.aborted, true);
    await settle();
    assert.equal(paths.length, requestCount, 'A cancelled read must not continue or retry');
  });
}

test('hierarchy visibility follows each host write policy before connection and after reconfiguration', async (t) => {
  const capabilityHosts: string[] = [];
  t.mock.method(globalThis, 'fetch', async (input: string) => {
    const url = new URL(input);
    if (url.pathname === '/state') return Response.json(simulation());
    if (url.pathname === '/capabilities') {
      assert.equal(url.searchParams.has('session'), false);
      capabilityHosts.push(url.hostname);
      return Response.json(capabilities({ stage_writes: url.hostname === 'writable.test' }));
    }
    if (url.pathname === '/simulations') return Response.json(simulations('same-world'));
    assert.ok(url.pathname.endsWith(':read'));
    return Response.json({
      read_watermark_ns: 1,
      result_sets: [
        {
          simulation_time_ns: 1,
          attributes: ['usd-path', 'usd-children', 'usd-prim-type', 'visibility'],
          columns: [
            { packed_string: { values: ['/Cube'] } },
            { packed_string_array: { values: [[]] } },
            { packed_string: { values: ['Cube'] } },
            { packed_string: { values: ['invisible'] } },
          ],
        },
      ],
    });
  });
  const client = new HostClient();
  const { stage } = createSceneServices(client);
  t.after(() => client.configure(null));
  for (const [hostname, writable] of [
    ['readonly.test', false],
    ['writable.test', true],
    ['readonly.test', false],
  ] as const) {
    client.configure(`http://${hostname}`);
    const { root } = await stage.readHierarchy('/Cube', 0);
    assert.ok(root);
    assert.equal(root.can_hide, writable);
    assert.equal(root.visible, false);
    assert.equal(root.has_visibility, true);
    assert.equal(root.type_name, 'Cube');
    assert.equal((await stage.readHierarchy('/Cube', 0)).root?.can_hide, writable);
  }
  assert.deepEqual(
    capabilityHosts,
    ['readonly.test', 'writable.test', 'readonly.test'],
    'Reuse each fallback until reconfigured',
  );
});

test('connected hierarchy and lazy reads reuse advertised policy until an explicit capabilities refresh', async (t) => {
  let writable = false;
  let refreshes = 0;
  let generation = 0;
  const hierarchy: Record<string, string[]> = { '/': ['/World'], '/World': ['/World/Cube'], '/World/Cube': [] };
  t.mock.method(globalThis, 'fetch', async (input: string, options: RequestInit = {}) => {
    const url = new URL(input);
    if (url.pathname === '/connect') return Response.json(connection({ capabilities: { stage_writes: writable } }));
    if (url.pathname === '/capabilities') {
      refreshes++;
      assert.equal(url.searchParams.get('session'), 'test');
      return Response.json(capabilities({ stage_writes: writable }));
    }
    if (url.pathname === '/state') return Response.json(simulation({ generation }));
    if (url.pathname === '/simulations') return Response.json(simulations('tree-world'));
    assert.ok(url.pathname.endsWith(':read'));
    const paths: string[] = JSON.parse(options.body as string).read.filter.predicates[0].values.packed_string.values;
    return Response.json({
      read_watermark_ns: 1,
      result_sets: [
        {
          simulation_time_ns: 1,
          attributes: ['usd-path', 'usd-children', 'usd-prim-type', 'visibility'],
          columns: [
            { packed_string: { values: paths } },
            { packed_string_array: { values: paths.map((path) => hierarchy[path]) } },
            { packed_string: { values: paths.map((path) => (path === '/World/Cube' ? 'Cube' : 'Xform')) } },
            { packed_token: { values: paths.map(() => 'inherited') } },
          ],
        },
      ],
    });
  });
  const client = new HostClient();
  client.configure('http://host.test');
  t.after(() => client.configure(null));
  await client.connect();
  const { stage } = createSceneServices(client);
  const tree = await stage.readHierarchy(null, 1);
  assert.equal(tree.root?.children?.[0]?.can_hide, false);
  const expanded = await stage.readHierarchy('/World', 1);
  assert.equal(expanded.root?.children?.[0]?.path, '/World/Cube');
  assert.equal(expanded.root?.children?.[0]?.can_hide, false);
  generation++;
  assert.equal((await stage.readHierarchy('/World/Cube', 0)).root?.can_hide, false);
  assert.equal(refreshes, 0, 'Connect supplies policy for root, lazy, and reset hierarchy reads');
  for (const policy of [true, false]) {
    writable = policy;
    assert.equal((await client.capabilities()).stage_writes, policy);
    assert.equal((await stage.readHierarchy('/World/Cube', 0)).root?.can_hide, policy);
  }
  assert.equal(refreshes, 2, 'Only explicit capabilities refreshes need an HTTP request');
});

test('a value the read leaves out on every prim stays editable, typed by the metadata kind', async (t) => {
  const writes: unknown[] = [];
  let metadataSimulation = 'velocity-world';
  const velocity = attribute({
    name: 'physics:velocity',
    type_name: 'vector3f',
    lanes: 3,
    kind: 'packed_float3',
  });
  t.mock.method(globalThis, 'fetch', async (input: string, options: RequestInit = {}) => {
    const url = new URL(input);
    if (url.pathname === '/connect') return Response.json(connection({ session_id: 'editor' }));
    if (url.pathname === '/state') return Response.json(simulation());
    if (url.pathname === '/simulations') return Response.json(simulations('velocity-world'));
    if (url.pathname === '/prim/metadata') {
      const paths = url.searchParams.getAll('path');
      return Response.json(
        primMetadata({
          simulation_id: metadataSimulation,
          paths,
          attributes: [velocity, attribute({ name: 'partial', lanes: 1 })],
        }),
      );
    }
    if (url.pathname.endsWith(':read')) {
      // The timed read leaves the velocity out everywhere, and `partial` on /B only.
      return Response.json({
        read_watermark_ns: 1,
        result_sets: [
          {
            simulation_time_ns: 1,
            attributes: ['usd-path', 'partial'],
            columns: [{ packed_string: { values: ['/A'] } }, { packed_float: { values: [1] } }],
          },
        ],
      });
    }
    assert.ok(url.pathname.endsWith(':write'));
    writes.push({ body: JSON.parse(options.body as string), component: url.searchParams.get('component') });
    return Response.json({});
  });
  const client = new HostClient();
  client.configure('http://velocity.test');
  t.after(() => client.configure(null));
  const services = createSceneServices(client);
  await client.connect();

  const inspected = await services.properties.inspect(['/A', '/B']);
  const rows = Object.fromEntries(inspected.attributes.map((row) => [row.name, row]));
  assert.deepEqual(
    [rows['physics:velocity']!.readable, rows['physics:velocity']!.omitted, rows['physics:velocity']!.value],
    [true, true, null],
  );
  assert.equal(rows.partial!.readable, false);
  assert.equal(rows.partial!.omitted, undefined);

  await services.properties.write(['/A', '/B'], 'physics:velocity', { kind: 'set_component', component: 1, value: 7 });
  await services.properties.write(['/A'], 'physics:velocity', { kind: 'set', value: [4, 5, 6] });
  assert.deepEqual(writes, [
    {
      component: '1',
      body: {
        write: [
          {
            update: {
              keys: { packed_string: { values: ['/A', '/B'] } },
              attributes: ['physics:velocity'],
              columns: [
                {
                  packed_float3: {
                    values: [
                      [0, 7, 0],
                      [0, 7, 0],
                    ],
                  },
                },
              ],
            },
          },
        ],
      },
    },
    {
      component: null,
      body: {
        write: [
          {
            update: {
              keys: { packed_string: { values: ['/A'] } },
              attributes: ['physics:velocity'],
              columns: [{ packed_float3: { values: [[4, 5, 6]] } }],
            },
          },
        ],
      },
    },
  ]);
  // Metadata of another scene does not type the edit.
  metadataSimulation = 'replaced-world';
  await assert.rejects(services.properties.write(['/A'], 'physics:velocity', { kind: 'set', value: [1, 2, 3] }), {
    code: 'NOT_FOUND',
  });
  assert.equal(writes.length, 2);
});
