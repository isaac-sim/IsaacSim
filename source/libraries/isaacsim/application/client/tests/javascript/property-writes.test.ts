// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import assert from 'node:assert/strict';
import test from 'node:test';
import { propertyUpdates } from '../../dist/renderer/property-writes.js';
import type { WorldStateReadResult } from '../../dist/renderer/worldstate-client.js';
import type { DataValue } from '../../dist/renderer/contracts.js';

function snapshot(type: string, value: DataValue): WorldStateReadResult {
  return {
    simulationId: 'scene',
    time: 0,
    publicationTimes: {},
    rows: { '/A': { property: value } },
    columnTypes: { '/A': { property: type } },
  };
}

const cases: [string, DataValue, DataValue, DataValue][] = [
  ['packed_bool', false, true, true],
  ['packed_token', 'old', 'new', 'new'],
  ['packed_asset', 'old.usd', 'new.usd', 'new.usd'],
  ['packed_uint64', 0n, '18446744073709551615', 18446744073709551615n],
  ['packed_int64', 0n, '-9223372036854775808', -9223372036854775808n],
  ['packed_half', 0, 1.5, 0x3e00],
  ['packed_half', 0, 65504, 0x7bff],
  ['packed_quath', [0, 0, 0, 1], [0, 0, 0, 1], [0, 0, 0, 0x3c00]],
  ['packed_half_array', [0], [2 ** -24, -0], [1, 0x8000]],
  ['packed_float2_array', [[1, 2]], [[3, 4]], [[3, 4]]],
];
for (const [type, current, value, expected] of cases) {
  test(`property writes preserve ${type}: ${String(value)}`, () => {
    const updates = propertyUpdates(snapshot(type, current), ['/A'], 'property', { kind: 'set', value });
    assert.deepEqual(updates[0]?.columns, [{ [type]: { values: [expected] } }]);
  });
}

test('component preparation preserves each prim and leaves the read snapshot unchanged', () => {
  const read = snapshot('packed_float3', [1, 2, 3]);
  read.rows['/B'] = { property: [4, 5, 6] };
  read.columnTypes!['/B'] = { property: 'packed_float3' };
  const before = structuredClone(read);
  const updates = propertyUpdates(read, ['/A', '/B'], 'property', { kind: 'set_component', component: 0, value: 10 });
  assert.deepEqual(updates[0]?.columns, [
    {
      packed_float3: {
        values: [
          [10, 2, 3],
          [10, 5, 6],
        ],
      },
    },
  ]);
  assert.deepEqual(read, before);
});

test('missing values and mismatched component shapes fail before submitting a write', () => {
  const read = snapshot('packed_double3', [1, 2, 3]);
  assert.throws(() => propertyUpdates(read, ['/Absent'], 'property', { kind: 'set', value: 1 }), /no value/);
  assert.throws(
    () => propertyUpdates(read, ['/A'], 'property', { kind: 'set_component', component: 3, value: 1 }),
    /Invalid property component/,
  );
  assert.throws(
    () => propertyUpdates(snapshot('packed_half', 0), ['/A'], 'property', { kind: 'set', value: Infinity }),
    /finite half range/,
  );
});

test('component half edits do not encode discarded lanes', () => {
  const result = propertyUpdates(snapshot('packed_half3', [1, Infinity, NaN]), ['/A'], 'property', {
    kind: 'set_component',
    component: 0,
    value: 2,
  });
  assert.deepEqual(result[0]?.columns, [{ packed_half3: { values: [[0x4000, 0, 0]] } }]);
});

test('duplicate paths are normalized and matrix components are rejected locally', () => {
  const result = propertyUpdates(snapshot('packed_double', 1), ['/A', '/A'], 'property', { kind: 'set', value: 2 });
  assert.deepEqual(result[0]?.keys, { packed_string: { values: ['/A'] } });
  assert.throws(
    () =>
      propertyUpdates(snapshot('packed_matrix4d', Array(16).fill(0)), ['/A'], 'property', {
        kind: 'set_component',
        component: 0,
        value: 2,
      }),
    /Invalid property component/,
  );
});

test('component edits follow the value shape, not the kind name', () => {
  const edit = (type: string, current: DataValue, component: number, value: DataValue) =>
    propertyUpdates(snapshot(type, current), ['/A'], 'property', { kind: 'set_component', component, value })[0]
      ?.columns;
  assert.deepEqual(edit('packed_float_array', [1, 2, 3], 1, 9), [{ packed_float_array: { values: [[1, 9, 3]] } }]);
  assert.deepEqual(edit('packed_float_array', [5], 0, 9), [{ packed_float_array: { values: [[9]] } }]);
  assert.deepEqual(edit('packed_int64_array', [2n ** 53n + 1n, 7n], 1, '9007199254740995'), [
    { packed_int64_array: { values: [[2n ** 53n + 1n, 2n ** 53n + 3n]] } },
  ]);
  assert.deepEqual(edit('packed_token', 'a', 0, 'b'), [{ packed_token: { values: ['b'] } }]);
  assert.deepEqual(edit('packed_bool', true, 0, false), [{ packed_bool: { values: [false] } }]);
  assert.deepEqual(edit('packed_bool_array', [true, true], 1, false), [
    { packed_bool_array: { values: [[true, false]] } },
  ]);
  for (const [type, current, component] of [
    ['packed_float3_array', [[1, 2, 3]], 0],
    ['packed_token_array', ['x', 'y'], 0],
    ['packed_float_array', [1, 2, 3], 3],
    ['packed_bool', true, 1],
    ['packed_matrix4d', Array(16).fill(0), 0],
  ] as [string, DataValue, number][])
    assert.throws(() => edit(type, current, component, 1), /Invalid property component/, type);
});

test('unsafe integer Numbers must not be silently rounded into BigInt', () => {
  assert.throws(
    () =>
      propertyUpdates(snapshot('packed_int64', 0n), ['/A'], 'property', {
        kind: 'set',
        value: Number('9007199254740993'),
      }),
    /decimal text or BigInt/,
  );
});

test('a value the read left out takes the metadata kind, with zero placeholders around an edited component', () => {
  const read = snapshot('packed_float3', [1, 2, 3]);
  const omitted = { kind: 'packed_float3', lanes: 3, is_array: false };
  assert.deepEqual(
    propertyUpdates(read, ['/A', '/Gone'], 'property', { kind: 'set_component', component: 2, value: 9 }, omitted)[0]
      ?.columns,
    [
      {
        packed_float3: {
          values: [
            [1, 2, 9],
            [0, 0, 9],
          ],
        },
      },
    ],
  );
  const scalar = { kind: 'packed_double', lanes: 1, is_array: false };
  assert.deepEqual(
    propertyUpdates(read, ['/Gone'], 'property', { kind: 'set_component', component: 0, value: 4 }, scalar)[0]?.columns,
    [{ packed_double: { values: [4] } }],
  );
  assert.throws(
    () => propertyUpdates(read, ['/Gone'], 'property', { kind: 'set_component', component: 1, value: 4 }, scalar),
    /Invalid property component/,
  );
  for (const unusable of [
    { ...omitted, kind: null },
    { ...omitted, is_array: true },
  ])
    assert.throws(
      () => propertyUpdates(read, ['/Gone'], 'property', { kind: 'set', value: [1, 2, 3] }, unusable),
      /no value/,
    );
});
