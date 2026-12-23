// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import type { SimulationResource } from '../../dist/renderer/contracts.js';
import { record } from '../../dist/renderer/protocol.js';
import { readBody, present } from '../helpers/assertions.ts';
import type { TestContext } from 'node:test';
import { connection, simulation, simulations } from '../helpers/host-fixtures.ts';
import test from 'node:test';
import assert from 'node:assert/strict';
import { worldState, configure, connect, state } from '../../dist/renderer/api.js';
import { stringifyDataJson } from '../../dist/renderer/worldstate.js';

function host(t: TestContext, handler: (url: string, options: RequestInit) => unknown) {
  configure('http://data.test');
  t.after(() => configure(null));
  const calls: { url: string; options: RequestInit }[] = [];
  t.mock.method(globalThis, 'fetch', async (url: string, options: RequestInit = {}) => {
    calls.push({ url, options });
    const body = await handler(url, options);
    return body instanceof Response ? body : new Response(stringifyDataJson(body));
  });
  return calls;
}

const descriptor: SimulationResource = {
  simulation_id: 'first',
};
const empty = { result_sets: [] };
const failure = (code: string) =>
  new Response(JSON.stringify({ code, message: code, details: { reason: 'test' } }), { status: 404 });

test('panel reads preserve exact values, shapes, absent attributes, and publication times', async (t) => {
  const calls = host(t, (url: string) => {
    if (url.endsWith('/simulations')) return simulations(descriptor.simulation_id);
    return {
      read_watermark_ns: 9223372036854775807n,
      result_sets: [
        {
          simulation_time_ns: 9223372036854775800n,
          attributes: ['usd-path', 'count', 'matrix'],
          columns: [
            { packed_string: { values: ['/Render'] } },
            { packed_uint64: { values: [18446744073709551615n] } },
            {
              packed_double2_array: {
                values: [
                  [
                    [1, 2],
                    [3, 4],
                  ],
                ],
              },
            },
          ],
        },
        {
          simulation_time_ns: 3,
          attributes: ['usd-path', 'gain'],
          columns: [{ packed_string: { values: ['/Render'] } }, { packed_half: { values: [0x3c00] } }],
        },
      ],
    };
  });
  const result = await worldState.read(['/Render', '/Missing'], ['count', 'matrix', 'gain']);
  assert.equal(result.simulationId, 'first');
  assert.equal(result.time, 9223372036854775807n);
  assert.equal(present(result.rows['/Render']).count, 18446744073709551615n);
  assert.deepEqual(present(result.rows['/Render']).matrix, [
    [1, 2],
    [3, 4],
  ]);
  assert.equal(present(result.rows['/Render']).gain, 1);
  assert.equal(result.rows['/Missing'], undefined);
  assert.equal(present(result.publicationTimes['/Render']).count, 9223372036854775800n);
  assert.equal(present(result.publicationTimes['/Render']).gain, 3);
  assert.equal(readBody(present(calls.at(-1)).options).simulation_time_range, undefined);
  assert.equal(calls.length, 2);
});

test('discovery returns an independent descriptor and observes state updates', async (t) => {
  let current = descriptor;
  let generation = 1;
  host(t, (url) => (url.endsWith('/state') ? simulation({ generation }) : simulations(current.simulation_id)));
  await state();
  const first = await worldState.describe();
  first.simulation_id = 'modified';
  assert.equal((await worldState.describe()).simulation_id, 'first');
  current = { simulation_id: 'second' };
  generation = 2;
  await state();
  assert.equal((await worldState.describe()).simulation_id, 'second');
  configure('http://new-host.test');
  current = { ...descriptor, simulation_id: 'third' };
  assert.equal((await worldState.describe()).simulation_id, 'third');
});

test('an explicit snapshot uses its exact timestamp and resource without a watermark request', async (t) => {
  const calls = host(t, (url: string) => {
    if (url.endsWith('/simulations')) return simulations(descriptor.simulation_id);
    if (url.endsWith(':read-simulation-time')) return { simulation_time_ns: 9007199254740993n };
    return empty;
  });
  const snapshot = await worldState.readSimulationTime();
  const result = await worldState.read(['/A'], ['size'], snapshot);
  assert.equal(result.time, snapshot.time);
  assert.equal(result.simulationId, snapshot.simulationId);
  assert.equal(calls.filter((call) => call.url.endsWith(':read-simulation-time')).length, 1);
});

for (const code of ['NOT_FOUND', 'OUT_OF_RANGE']) {
  test(`latest reads retry once on ${code}`, async (t) => {
    let discoveries = 0,
      watermarks = 0,
      reads = 0;
    host(t, (url: string, options) => {
      if (url.endsWith('/simulations')) return simulations(++discoveries === 1 ? 'first' : 'second');
      if (url.endsWith(':read-simulation-time')) return { simulation_time_ns: ++watermarks };
      if (++reads === 1) return failure(code);
      assert.equal(readBody(options).simulation_time_range, undefined);
      return { ...empty, read_watermark_ns: 2 };
    });
    const result = await worldState.read(['/A'], ['size']);
    assert.equal(reads, 2);
    assert.equal(watermarks, 0);
    assert.equal(result.simulationId, code === 'NOT_FOUND' ? 'second' : 'first');
    assert.equal(result.time, 2);
  });
}

test('a latest read without read_watermark_ns is an invalid response and makes no other request', async (t) => {
  const calls = host(t, (url) => (url.endsWith('/simulations') ? simulations('first') : empty));
  await assert.rejects(worldState.read(['/A'], ['size']), /latest read requires read_watermark_ns/);
  assert.deepEqual(
    calls.map(({ url }) => new URL(url).pathname),
    ['/simulations', '/simulations/first/world-state:read'],
  );
});

test('a rejected latest-read projection preserves the validation error without another request', async (t) => {
  const message = "select name 'xform*' is a pattern; name attributes exactly";
  const calls = host(t, (url) => {
    if (url.endsWith('/simulations')) return simulations('first');
    return Response.json({ code: 'INVALID_ARGUMENT', message }, { status: 400 });
  });
  await assert.rejects(worldState.read(['/A'], ['xform*']), { code: 'INVALID_ARGUMENT', message });
  assert.deepEqual(
    calls.map(({ url }) => new URL(url).pathname),
    ['/simulations', '/simulations/first/world-state:read'],
  );
});

for (const options of [{ time: 0 }, { simulationId: 'first' }, {}]) {
  test(`failed reads bound retries for ${JSON.stringify(options)}`, async (t) => {
    let reads = 0;
    host(t, (url: string) => {
      if (url.endsWith('/simulations')) return simulations(descriptor.simulation_id);
      reads++;
      return failure('NOT_FOUND');
    });
    await assert.rejects(
      worldState.read(['/A'], ['size'], options),
      (error) =>
        error instanceof Error &&
        'code' in error &&
        error.code === 'NOT_FOUND' &&
        'details' in error &&
        record(error.details, 'details').reason === 'test',
    );
    assert.equal(reads, Object.keys(options).length ? 1 : 2);
  });
}

test('an explicit time is not retried after retention expiry', async (t) => {
  const calls = host(t, (url: string) =>
    url.endsWith('/simulations') ? simulations(descriptor.simulation_id) : failure('OUT_OF_RANGE'),
  );
  await assert.rejects(worldState.read(['/A'], ['size'], { time: 12n, simulationId: 'first' }), {
    code: 'OUT_OF_RANGE',
  });
  assert.equal(calls.length, 2);
});

test('a pinned resource refuses a replacement before issuing a read', async (t) => {
  const calls = host(t, () => simulations('replacement'));
  await assert.rejects(worldState.read(['/A'], ['size'], { simulationId: 'first' }), { code: 'NOT_FOUND' });
  assert.equal(calls.length, 2);
});

test('a canceled panel read sends no request and invalid timestamps are rejected locally', async (t) => {
  const calls = host(t, () => {
    throw new Error('unexpected request');
  });
  const controller = new AbortController();
  controller.abort();
  await assert.rejects(worldState.read(['/A'], ['size'], { signal: controller.signal }), { name: 'AbortError' });
  for (const time of [NaN, Infinity, -1, 1.5, Number.MAX_SAFE_INTEGER + 1, '12']) {
    // @ts-expect-error Exercise malformed input at the runtime boundary.
    await assert.rejects(worldState.read(['/A'], ['size'], { time }), TypeError);
  }
  assert.equal(calls.length, 0);
});

test('cancellation during a latest read preserves the timeout signal', async (t) => {
  const controller = new AbortController();
  let started!: () => void;
  const waiting = new Promise<void>((resolve) => {
    started = resolve;
  });
  const calls = host(t, (url: string, options: RequestInit = {}) => {
    if (url.endsWith('/simulations')) return simulations(descriptor.simulation_id);
    started();
    assert.notEqual(options.signal, controller.signal, 'caller lifetime is combined with the request timeout');
    return new Promise((resolve, reject) => {
      present(options.signal).addEventListener('abort', () => reject(present(options.signal).reason), { once: true });
    });
  });
  const reading = worldState.read(['/A'], ['size'], { signal: controller.signal });
  const rejected = assert.rejects(reading, { name: 'AbortError' });
  await waiting;
  controller.abort();
  await rejected;
  assert.equal(calls.length, 2, 'no read or retry after cancellation');
});

test('snapshot discovery reports missing data support without inventing a resource', async (t) => {
  const calls = host(t, () => ({ simulations: [], total: 0, limit: 10, offset: 0 }));
  await assert.rejects(worldState.describe(), { code: 'UNAVAILABLE' });
  assert.equal(calls.length, 1);
});

test('a failed watermark invalidates the resource for the next call without retrying', async (t) => {
  let discoveries = 0;
  const calls = host(t, (url: string) => {
    if (url.endsWith('/simulations')) return simulations(++discoveries === 1 ? 'first' : 'second');
    if (url.includes('/first/')) return failure('NOT_FOUND');
    return { simulation_time_ns: 20 };
  });
  await assert.rejects(worldState.readSimulationTime(), { code: 'NOT_FOUND' });
  assert.equal(calls.length, 2);
  assert.deepEqual(await worldState.readSimulationTime(), { simulationId: 'second', time: 20 });
});

for (const replaced of [false, true]) {
  test(`a rejected camera write ${replaced ? 'invalidates a replaced resource' : 'retains an available resource'}`, async (t) => {
    let discoveries = 0;
    const code = replaced ? 'NOT_FOUND' : 'PRECONDITION_FAILED';
    const details = replaced ? {} : { reason: 'viewport_unavailable' };
    const calls = host(t, (url: string) => {
      const path = new URL(url).pathname;
      if (path === '/connect') return connection();
      if (path === '/simulations') return simulations(++discoveries === 1 ? 'first' : 'second');
      if (path.endsWith(':write')) {
        assert.equal(path, '/simulations/first/world-state:write');
        assert.equal(new URL(url).searchParams.get('camera_view'), '0');
        return new Response(JSON.stringify({ code, message: code, details }), { status: replaced ? 404 : 412 });
      }
      return { ...empty, read_watermark_ns: 20 };
    });
    await connect();
    const { simulation_id: simulationId } = await worldState.describe();
    await assert.rejects(
      worldState.write(
        [
          {
            keys: { packed_string: { values: ['/Camera'] } },
            attributes: ['omni:xform'],
            columns: [{ packed_matrix4d: { values: [[1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]] } }],
          },
        ],
        { simulationId, camera: { view: 0 } },
      ),
      (error) =>
        error instanceof Error &&
        'code' in error &&
        error.code === code &&
        'details' in error &&
        record(error.details, 'details').reason === (replaced ? undefined : 'viewport_unavailable'),
    );
    assert.equal(discoveries, 1, 'the failed write does not rediscover or replay itself');
    const next = await worldState.read(['/A'], ['size']);
    assert.equal(next.simulationId, replaced ? 'second' : 'first');
    assert.equal(discoveries, replaced ? 2 : 1);
    assert.equal(calls.filter(({ url }) => new URL(url).pathname.endsWith(':write')).length, 1);
  });
}

test('invalid selections fail before discovery and other host errors never retry', async (t) => {
  const calls = host(t, (url: string) => {
    if (url.endsWith('/simulations')) return simulations(descriptor.simulation_id);
    return failure('NOT_SUPPORTED');
  });
  for (const paths of [[], ['relative'], [null]]) {
    // @ts-expect-error Exercise malformed input at the runtime boundary.
    await assert.rejects(worldState.read(paths, ['size']), TypeError);
  }
  await assert.rejects(worldState.read(['/A'], ['']), TypeError);
  assert.equal(calls.length, 0);
  await assert.rejects(worldState.read(['/A'], ['size']), { code: 'NOT_SUPPORTED' });
  assert.equal(calls.length, 2);
});

for (const refreshMatches of [true, false]) {
  test(`pinned reads refresh stale discovery once (match=${refreshMatches})`, async (t) => {
    let current = descriptor;
    const calls = host(t, (url: string) => (url.endsWith('/simulations') ? simulations(current.simulation_id) : empty));
    await worldState.describe();
    current = { ...descriptor, simulation_id: refreshMatches ? 'second' : 'third' };
    const reading = worldState.read(['/A'], ['size'], { simulationId: 'second', time: 42n });
    if (refreshMatches) assert.equal((await reading).simulationId, 'second');
    else await assert.rejects(reading, /scene changed/);
    assert.equal(calls.filter((call) => call.url.endsWith('/simulations')).length, 2);
    assert.equal(calls.filter((call) => call.url.endsWith(':read')).length, refreshMatches ? 1 : 0);
    assert.equal((await worldState.describe()).simulation_id, current.simulation_id);
  });
}

for (const reset of ['configure', 'disconnect']) {
  test(`a late discovery response cannot repopulate discovery after ${reset}`, async (t) => {
    const { disconnect } = await import('../../dist/renderer/api.js');
    let release!: (value: unknown) => void;
    host(
      t,
      () =>
        new Promise((resolve) => {
          release = resolve;
        }),
    );
    const pending = worldState.describe();
    const rejected = assert.rejects(pending, { name: 'AbortError' });
    if (reset === 'configure')
      configure('http://data.test'); // Same URL is still a new connection.
    else disconnect();
    release(simulations(descriptor.simulation_id));
    await rejected;
    const fresh = worldState.describe();
    release(simulations('second'));
    assert.equal((await fresh).simulation_id, 'second');
  });
}

test('parallel discovery is shared but cancellation remains per caller', async (t) => {
  let release!: (value: unknown) => void;
  const calls = host(
    t,
    () =>
      new Promise((resolve) => {
        release = resolve;
      }),
  );
  const controller = new AbortController();
  const first = worldState.describe({ signal: controller.signal });
  const second = worldState.describe();
  controller.abort();
  await assert.rejects(first, { name: 'AbortError' });
  release(simulations(descriptor.simulation_id));
  assert.equal((await second).simulation_id, 'first');
  assert.equal(calls.length, 1);
});

test('missing path columns produce an actionable response error', async (t) => {
  host(t, (url: string) =>
    url.endsWith('/simulations')
      ? simulations(descriptor.simulation_id)
      : { result_sets: [{ attributes: ['size'], columns: [{ packed_double: { values: [1] } }] }] },
  );
  await assert.rejects(worldState.read(['/A'], ['size'], { time: 1 }), /missing usd-path string column/);
});

test('discovery uses only simulations and retries after an empty collection', async (t) => {
  let ready = false;
  const calls = host(t, (url) => {
    assert.equal(new URL(url).pathname, '/simulations');
    return ready ? simulations('ready') : { simulations: [], total: 0, limit: 10, offset: 0 };
  });
  await assert.rejects(worldState.describe(), { code: 'UNAVAILABLE' });
  ready = true;
  assert.equal((await worldState.describe()).simulation_id, 'ready');
  assert.equal(calls.length, 2);
});

for (const payload of [
  { simulations: [{ simulation_id: '' }], total: 1, limit: 10, offset: 0 },
  { simulations: [{ simulation_id: 'a' }, { simulation_id: 'b' }], total: 2, limit: 10, offset: 0 },
  { simulations: [{}], total: 1, limit: 10, offset: 0 },
]) {
  test(`discovery refuses malformed or ambiguous resources: ${JSON.stringify(payload)}`, async (t) => {
    host(t, () => payload);
    await assert.rejects(worldState.describe());
  });
}

test('a state generation change discards discovery still in flight', async (t) => {
  let generation = 1;
  let release!: (value: unknown) => void;
  host(t, (url) =>
    url.endsWith('/state')
      ? simulation({ generation })
      : new Promise((resolve) => {
          release = resolve;
        }),
  );
  await state();
  const pending = worldState.describe();
  const rejected = assert.rejects(pending, { name: 'AbortError' });
  generation = 2;
  await state();
  release(simulations('old'));
  await rejected;
  const fresh = worldState.describe();
  release(simulations('new'));
  assert.equal((await fresh).simulation_id, 'new');
});
