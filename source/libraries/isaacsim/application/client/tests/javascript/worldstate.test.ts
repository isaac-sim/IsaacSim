// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import { readBody, requestText, present } from '../helpers/assertions.ts';
import { record } from '../../dist/renderer/protocol.js';
import {
  simulations,
  simulation,
  capabilities,
  connection,
  primMetadata,
  attribute,
} from '../helpers/host-fixtures.ts';

import { test } from 'node:test';
import assert from 'node:assert/strict';
import * as api from '../../dist/renderer/api.js';
import { parseDataJson, stringifyDataJson, resultRows } from '../../dist/renderer/worldstate.js';

test('data JSON preserves int64 and uint64 without changing numeric strings', () => {
  const wire =
    '{"time":9223372036854775807,"value":18446744073709551615,"text":"9223372036854775807","nested":[-9223372036854775808,1.5,true,null]}';
  const result = record(parseDataJson(wire), 'decoded data');
  assert.equal(present(result).time, 9223372036854775807n);
  assert.equal(present(result).value, 18446744073709551615n);
  assert.equal(present(result).text, '9223372036854775807');
  assert.equal(stringifyDataJson(result), wire);
  assert.throws(() => stringifyDataJson({ time: 9223372036854775807 }), /BigInt/);
  for (const bad of ['[1,]', '{"x":1,}', '01', '1 trailing', '"unterminated', '{"x" 1}']) {
    assert.throws(() => parseDataJson(bad), SyntaxError);
  }
});

test('result sets join attributes by path across publication times and decode half bits', () => {
  const rows = resultRows({
    result_sets: [
      {
        simulation_time_ns: 5,
        attributes: ['usd-path', 'position'],
        columns: [
          { packed_string: { values: ['/A', '/B'] } },
          {
            packed_float3: {
              values: [
                [1, 2, 3],
                [4, 5, 6],
              ],
            },
          },
        ],
      },
      {
        simulation_time_ns: 3,
        attributes: ['usd-path', 'gain'],
        columns: [{ packed_string: { values: ['/B'] } }, { packed_half: { values: [0x3c00] } }],
      },
    ],
  });
  assert.deepEqual(present(rows['/A']).position, [1, 2, 3]);
  assert.equal(present(rows['/A']).gain, undefined);
  assert.equal(present(rows['/B']).gain, 1);
});

test('property values use the standard projection while metadata remains viewer-specific', async (t) => {
  api.configure('http://host.test');
  t.after(() => api.configure(null));
  const calls: [string, RequestInit][] = [];
  t.mock.method(globalThis, 'fetch', async (url: string, options: RequestInit = {}) => {
    calls.push([url, options]);
    let body;
    if (url.includes('/prim/metadata'))
      body = primMetadata({ paths: ['/A'], attributes: [attribute({ name: 'gain' })] });
    else if (url.endsWith('/simulations')) body = simulations('one');
    else if (url.endsWith('/state')) body = simulation();
    else if (url.endsWith(':read'))
      body = {
        read_watermark_ns: 10,
        result_sets: [
          {
            simulation_time_ns: 3,
            attributes: ['usd-path', 'gain'],
            columns: [{ packed_string: { values: ['/A'] } }, { packed_float: { values: [2.5] } }],
          },
        ],
      };
    else throw new Error(`Unexpected route ${url}`);
    return new Response(JSON.stringify(body));
  });
  const prim = await api.properties.inspect(['/A']);
  assert.equal(present(prim.attributes[0]).value, 2.5);
  assert.equal(present(prim.attributes[0]).ambiguous, false);
  const read = calls.find(([url]) => url.endsWith(':read'));
  assert.equal(present(read)[1].method, 'POST');
  assert.deepEqual(readBody(present(read)[1]).select, ['usd-path', 'gain']);
  assert(!calls.some(([url]) => url.includes('/prim?')));
});

for (const paths of [['/A'], ['/A', '/B']]) {
  test(`property inspection ${paths.length === 1 ? 'retains arrays for one prim' : 'retains array names without reading their values'}`, async (t) => {
    api.configure('http://host.test');
    t.after(() => api.configure(null));
    const projected: string[][] = [];
    t.mock.method(globalThis, 'fetch', async (url: string, options: RequestInit = {}) => {
      if (url.includes('/prim/metadata'))
        return Response.json(
          primMetadata({
            paths,
            attributes: [
              attribute({ name: 'gain' }),
              attribute({ name: 'velocity', type_name: 'vector3f', lanes: 3 }),
              attribute({ name: 'points', type_name: 'point3f[]', lanes: 3, is_array: true }),
              attribute({ name: 'labels', type_name: 'token[]', value_type: 'string', is_array: true }),
            ],
          }),
        );
      if (url.endsWith('/simulations')) return Response.json(simulations('one'));
      if (url.endsWith('/state')) return Response.json(simulation());
      if (url.endsWith(':read')) {
        const names = readBody(options).select;
        projected.push(names);
        const columns: Record<string, unknown> = {
          'usd-path': { packed_string: { values: paths } },
          gain: { packed_float: { values: paths.map((_, i) => 2.5 + i) } },
          velocity: { packed_float3: { values: paths.map((_, i) => [1, 2 + i, 3]) } },
          points: {
            packed_float3_array: {
              values: paths.map(() => [
                [1, 2, 3],
                [4, 5, 6],
              ]),
            },
          },
          labels: { packed_string_array: { values: paths.map(() => ['first', 'second']) } },
        };
        return Response.json({
          read_watermark_ns: 10,
          result_sets: [{ simulation_time_ns: 10, attributes: names, columns: names.map((name) => columns[name]) }],
        });
      }
      throw new Error(`Unexpected route ${url}`);
    });
    const prim = await api.properties.inspect(paths);
    const names = paths.length === 1 ? ['gain', 'velocity', 'points', 'labels'] : ['gain', 'velocity'];
    assert.deepEqual(
      prim.attributes.map((row) => row.name),
      ['gain', 'velocity', 'points', 'labels'],
    );
    assert.deepEqual(projected, [['usd-path', ...names]], 'excluded arrays must not be downloaded');
    const velocity = present(prim.attributes.find((row) => row.name === 'velocity'));
    assert.deepEqual(velocity.mixed_lanes, [false, paths.length > 1, false]);
    assert.equal(present(prim.attributes.find((row) => row.name === 'gain')).ambiguous, paths.length > 1);
    if (paths.length === 1) {
      assert.deepEqual(present(prim.attributes.find((row) => row.name === 'points')).value, [1, 2, 3, 4, 5, 6]);
      assert.deepEqual(present(prim.attributes.find((row) => row.name === 'labels')).value, ['first', 'second']);
    } else {
      for (const row of prim.attributes.filter((row) => row.is_array)) {
        assert.equal(row.value, null);
        assert.equal(row.readable, false);
        assert.equal(row.ambiguous, false);
        assert.deepEqual(row.mixed_lanes, []);
      }
    }
  });
}

test('wide hierarchy reads batch each discovered level and preserve lazy descendants', async (t) => {
  api.configure('http://host.test');
  t.after(() => api.configure(null));
  const parents = Array.from({ length: 100 }, (_, index) => `/World/Group${String(index).padStart(3, '0')}`);
  const hierarchy = new Map<string, string[]>([
    ['/', ['/World', '/Render', '/__internal']],
    ['/World', [...parents].reverse()],
    ...parents.map((path): [string, string[]] => [path, [`${path}/B`, `${path}/A`, `${path}/__internal`]]),
    ...parents.flatMap((path): [string, string[]][] => [
      [`${path}/A`, [`${path}/A/Deeper`]],
      [`${path}/B`, []],
    ]),
  ]);
  const reads: string[][] = [];
  let watermarks = 0;
  t.mock.method(globalThis, 'fetch', async (url: string, options: RequestInit = {}) => {
    let body;
    if (url.endsWith('/simulations')) body = simulations('one');
    else if (url.endsWith('/state')) body = simulation({ data_api: { hidden_roots: ['/Render'] } });
    else if (url.endsWith('/capabilities')) body = capabilities();
    else if (url.endsWith(':read-simulation-time')) {
      watermarks++;
      body = { simulation_time_ns: 10 };
    } else if (url.endsWith(':read')) {
      const read = readBody(options);
      const paths = present(read.filter.predicates[0]).values.packed_string.values;
      reads.push(paths);
      assert.deepEqual(read.select, ['usd-path', 'usd-children', 'usd-prim-type', 'visibility']);
      const found = paths.filter((path) => hierarchy.has(path));
      body = {
        read_watermark_ns: 10,
        result_sets: [
          {
            simulation_time_ns: 10,
            attributes: ['usd-path', 'usd-children', 'usd-prim-type'],
            columns: [
              { packed_string: { values: found } },
              { packed_string_array: { values: found.map((path) => hierarchy.get(path)) } },
              { packed_string: { values: found.map(() => 'Xform') } },
            ],
          },
        ],
      };
    } else throw new Error(`Unexpected route ${url}`);
    return new Response(JSON.stringify(body));
  });

  const tree = await api.stage.readHierarchy('/World', 2);
  assert.equal(reads.length, 3, 'request count should depend on depth, not branch count');
  assert.equal(watermarks, 0);
  assert.deepEqual(reads[0], ['/World']);
  assert.deepEqual(reads[1], parents);
  assert.deepEqual(
    reads[2],
    parents.flatMap((path) => [`${path}/A`, `${path}/B`]),
  );
  assert.deepEqual(
    present(present(tree.root).children).map((node) => node.path),
    parents,
  );
  for (const node of present(present(tree.root).children)) {
    assert.deepEqual(
      present(node.children).map((child) => child.path),
      [`${node.path}/A`, `${node.path}/B`],
    );
    assert.equal(present(present(node.children)[0]).children, null, 'descendants beyond the depth limit remain lazy');
    assert.equal(present(present(node.children)[0]).has_children, true);
    assert.deepEqual(present(present(node.children)[1]).children, []);
  }

  const shallow = await api.stage.readHierarchy('/World', 0);
  assert.equal(reads.length, 4);
  assert.equal(present(shallow.root).children, null);
  const wholeStage = await api.stage.readHierarchy(null, 1);
  assert.deepEqual(
    present(present(wholeStage.root).children).map((node) => node.path),
    ['/World'],
  );
  assert.equal(present(present(present(wholeStage.root).children)[0]).children, null);
  assert.equal((await api.stage.readHierarchy('/Missing')).root, null);
});

for (const [kind, label] of [
  ['ASCII', 'Group'.repeat(10)],
  ['Unicode', '部件'.repeat(15)],
]) {
  test(`broad hierarchy stays below the host body limit with ${kind} paths`, async (t) => {
    api.configure('http://host.test');
    t.after(() => api.configure(null));
    const parents = Array.from({ length: 200 }, (_, index) => `/World/${label}${String(index).padStart(3, '0')}`);
    const hierarchy = new Map<string, string[]>([['/World', parents]]);
    for (const parent of parents) {
      const children = Array.from({ length: 100 }, (_, index) => `${parent}/Child${String(index).padStart(3, '0')}`);
      hierarchy.set(parent, children);
      for (const child of children) hierarchy.set(child, [`${child}/Deeper`]);
    }
    const requested: string[] = [];
    let leafBatches = 0;
    t.mock.method(globalThis, 'fetch', async (url: string, options: RequestInit = {}) => {
      let body;
      if (url.endsWith('/simulations')) body = simulations('one');
      else if (url.endsWith('/state')) body = simulation();
      else if (url.endsWith('/capabilities')) body = capabilities();
      else if (url.endsWith(':read')) {
        if (Buffer.byteLength(requestText(options), 'utf8') > 1 << 20) {
          return new Response(JSON.stringify({ error: 'body_too_large' }), { status: 413 });
        }
        const paths = present(readBody(options).filter.predicates[0]).values.packed_string.values;
        requested.push(...paths);
        if (paths.some((path) => path.includes('/Child'))) leafBatches++;
        body = {
          read_watermark_ns: 10,
          result_sets: [
            {
              simulation_time_ns: 10,
              attributes: ['usd-path', 'usd-children', 'usd-prim-type'],
              columns: [
                { packed_string: { values: paths } },
                { packed_string_array: { values: paths.map((path) => hierarchy.get(path)) } },
                { packed_string: { values: paths.map(() => 'Xform') } },
              ],
            },
          ],
        };
      } else throw new Error(`Unexpected route ${url}`);
      return new Response(stringifyDataJson(body));
    });

    const tree = await api.stage.readHierarchy('/World', 2);
    assert(leafBatches > 1, 'the broad level must be split across requests');
    const expected = ['/World', ...parents, ...parents.flatMap((path) => hierarchy.get(path))];
    assert.deepEqual(requested, expected, 'every discovered prim is read once, in order');
    assert.deepEqual(
      present(present(tree.root).children).map((node) => node.path),
      parents,
    );
    for (const parent of present(present(tree.root).children)) {
      assert.deepEqual(
        present(parent.children).map((node) => node.path),
        hierarchy.get(parent.path),
      );
      for (const child of present(parent.children)) {
        assert.equal(child.children, null, 'deeper descendants remain lazy');
        assert.equal(child.has_children, true);
      }
    }
  });
}

test('connected data reads discover the shared simulation without session state and refresh after disconnect', async (t) => {
  api.configure('http://host.test');
  t.after(() => {
    api.disconnect();
    api.configure(null);
  });
  const calls: [string, RequestInit][] = [];
  let connectionNumber = 0;
  t.mock.method(globalThis, 'fetch', async (url: string, options: RequestInit = {}) => {
    calls.push([url, options]);
    const route = new URL(url);
    if (route.pathname === '/connect') {
      return Response.json(connection({ session_id: `client-${++connectionNumber}`, capabilities: {} }));
    }
    if (route.pathname === '/disconnect') return Response.json({});
    if (route.pathname === '/simulations') {
      assert.equal(route.searchParams.has('session'), false);
      return Response.json(simulations(`world-${connectionNumber}`));
    }
    assert.equal(route.pathname, `/simulations/world-${connectionNumber}/world-state:read`);
    assert.equal(route.searchParams.has('session'), false);
    const body = readBody(options);
    assert.equal(body.simulation_time_range?.simulation_time_ns, 9223372036854775807n);
    return Response.json({ result_sets: [] });
  });
  await api.connect();
  await api.worldState.read(['/World/Cube'], ['size'], { time: 9223372036854775807n });
  api.disconnect();
  const [, disconnectOptions] = present(calls.find(([url]) => url.includes('/disconnect?session=client-1')));
  assert.equal(disconnectOptions.method, 'POST');
  assert.equal(disconnectOptions.keepalive, true);
  await api.connect();
  await api.worldState.read(['/World/Cube'], ['size'], { time: 9223372036854775807n });
  assert.equal(calls.filter(([url]) => new URL(url).pathname === '/simulations').length, 2);
});
