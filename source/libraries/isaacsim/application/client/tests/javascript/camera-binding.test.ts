// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

import assert from 'node:assert/strict';
import { test, type TestContext } from 'node:test';
import * as api from '../../dist/renderer/api.js';
import type { DataValue } from '../../dist/renderer/contracts.js';
import type { WorldStatePackedColumn, WorldStateRows } from '../../dist/renderer/worldstate.js';
import { readBody } from '../helpers/assertions.ts';
import { connection } from '../helpers/host-fixtures.ts';

const FREE = '/Free';
const FIRST = '/First';
const SECOND = '/Second';
const matrix = (x = 10, y = 20, z = 30) => [1, 0, 0, 0, 0, 0, 1, 0, 0, -1, 0, 0, x, y, z, 1];
const packedTypes: Record<string, string> = {
  'usd-path': 'packed_string',
  'usd-prim-type': 'packed_token',
  'usd-metadata:upAxis': 'packed_token',
  'usd-metadata:metersPerUnit': 'packed_double',
  'omni:xform': 'packed_matrix4d',
  'omni:resetXformStack': 'packed_bool',
  focusDistance: 'packed_float',
};

interface Update {
  keys: { packed_string: { values: string[] } };
  attributes: string[];
  columns: Record<string, WorldStatePackedColumn>[];
}

async function setup(t: TestContext, active = FREE) {
  const state = { active, free: FREE, simulationId: 'world-1' };
  const rows: WorldStateRows = {
    '/': { 'usd-metadata:upAxis': 'Z', 'usd-metadata:metersPerUnit': 0.01 },
    [FREE]: { 'usd-prim-type': 'Camera', 'omni:xform': matrix(), focusDistance: 1500 },
    [FIRST]: { 'usd-prim-type': 'Camera', 'omni:xform': matrix(), focusDistance: 3 },
    [SECOND]: { 'usd-prim-type': 'Camera', 'omni:xform': matrix(40, 50, 60), focusDistance: 4 },
  };
  const writes: Update[] = [];
  const bindings: (string | null)[] = [];
  t.mock.method(globalThis, 'fetch', async (url: string, options: RequestInit = {}) => {
    const path = new URL(url).pathname;
    if (path === '/connect') return Response.json(connection());
    if (path === '/disconnect') return Response.json({});
    if (path === '/simulations')
      return Response.json({ simulations: [{ simulation_id: state.simulationId }], total: 1, limit: 10, offset: 0 });
    if (path.endsWith(':stop')) {
      state.simulationId = 'world-2';
      return new Response(null, { status: 204 });
    }
    if (path === '/viewport') {
      if (options.method === 'POST') {
        const body = JSON.parse(String(options.body)) as { camera: string | null };
        bindings.push(body.camera);
        state.active = body.camera ?? state.free;
      }
      return Response.json({ cameras: { active: state.active, free: state.free, world_up: [0, 0, 1] } });
    }
    if (path.endsWith(':read')) {
      const read = readBody(options);
      const paths = read.filter.predicates[0]!.values.packed_string.values;
      return Response.json({
        read_watermark_ns: 1,
        result_sets: paths.flatMap((prim) => {
          const row = rows[prim];
          if (!row) return [];
          const attributes = read.select.filter((name) => name === 'usd-path' || Object.hasOwn(row, name));
          return [
            {
              simulation_time_ns: 1,
              attributes,
              columns: attributes.map((name) => ({
                [packedTypes[name]!]: { values: [name === 'usd-path' ? prim : row[name]] },
              })),
            },
          ];
        }),
      });
    }
    if (path.endsWith(':write')) {
      const body = JSON.parse(String(options.body)) as { write: { update: Update }[] };
      for (const { update } of body.write) {
        writes.push(update);
        update.keys.packed_string.values.forEach((prim, index) => {
          update.attributes.forEach((name, column) => {
            const values = Object.values(update.columns[column]!)[0]!.values;
            rows[prim]![name] = values[index] as DataValue;
          });
        });
      }
      return Response.json({});
    }
    throw new Error(`Unexpected request: ${path}`);
  });
  api.configure('http://camera-bind.test');
  t.after(() => {
    api.disconnect();
    api.configure(null);
  });
  await api.connect();
  return { state, rows, writes, bindings };
}

function near(actual: readonly number[], expected: readonly number[]) {
  assert.equal(actual.length, expected.length);
  actual.forEach((value, index) =>
    assert.ok(Math.abs(value - expected[index]!) < 1e-6, `${value} != ${expected[index]}`),
  );
}

test('binding keeps centimeter-stage orbit scale and defaults to a locked camera', async (t) => {
  const { rows, writes, bindings } = await setup(t);
  const bound = await api.camera({ bind: FIRST });
  assert.equal(bound.distance, 1500);
  assert.equal(bound.locked, true);
  assert.equal(bound.lockable, true);
  near(bound.eye, [10, 20, 30]);
  near(bound.target, [10, 1520, 30]);
  assert.equal(writes.length, 0, 'binding does not move the scene camera');

  await api.camera({ lock: false });
  const panned = await api.camera({ pan: [0.1, 0.2] });
  // The fixture looks along +Y, with right=+X and up=+Z. Fractions scale by the 1500-unit radius.
  near(panned.eye, [-140, 20, 330]);
  near(panned.target, [-140, 1520, 330]);
  const dollied = await api.camera({ dolly: 0.5 });
  assert.equal(dollied.distance, 750);
  near(dollied.eye, [-140, 770, 330]);
  near(dollied.target, [-140, 1520, 330]);
  near((rows[FIRST]!['omni:xform'] as number[]).slice(12, 15), dollied.eye);
  assert.equal(rows[FIRST]!.focusDistance, 3, 'navigation preserves the authored lens focus distance');
  assert.deepEqual(
    writes.map((update) => update.attributes),
    [['omni:xform'], ['omni:xform']],
  );

  const switched = await api.camera({ bind: SECOND });
  assert.equal(switched.distance, 750, 'switching scene cameras keeps the current orbit radius');
  assert.equal(switched.locked, true, 'a new binding starts locked');
  near(switched.target, [40, 800, 60]);
  const free = await api.camera({ bind: null });
  assert.equal(free.distance, 1500, 'unbinding restores the saved free-camera radius');
  assert.equal(free.active, '');
  assert.equal(free.locked, false);
  assert.equal(free.lockable, false);
  near(free.eye, [10, 20, 30]);
  assert.deepEqual(bindings, [FIRST, SECOND, null]);
});

for (const focus of [600, undefined, 0]) {
  test(`cold bound discovery uses the free camera or stage units when its focus is ${focus}`, async (t) => {
    const { rows } = await setup(t, FIRST);
    if (focus === undefined) delete rows[FREE]!.focusDistance;
    else rows[FREE]!.focusDistance = focus;
    const camera = await api.cameraState();
    assert.equal(camera.distance, focus !== undefined && focus > 0 ? focus : 1500);
    assert.equal(camera.locked, true);
    assert.equal(camera.active, FIRST);
    assert.equal(rows[FIRST]!.focusDistance, 3);
  });
}

test('a replaced simulation cannot inherit the previous scene-camera orbit radius', async (t) => {
  const { rows } = await setup(t);
  await api.camera({ bind: FIRST });
  await api.camera({ lock: false });
  assert.equal((await api.camera({ dolly: 0.5 })).distance, 750);
  await api.submit('stop');
  rows[FREE]!.focusDistance = 800;
  assert.equal((await api.cameraState()).distance, 800);
  assert.equal((await api.camera({ bind: SECOND })).distance, 800);
});

test('a replacement free-camera identity cannot inherit another viewport radius', async (t) => {
  const { state, rows } = await setup(t);
  await api.camera({ bind: FIRST });
  state.free = '/Replacement';
  rows[state.free] = { 'usd-prim-type': 'Camera', 'omni:xform': matrix(), focusDistance: 300 };
  assert.equal((await api.cameraState()).distance, 300);
});
