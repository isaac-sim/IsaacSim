// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import { test } from 'node:test';
import assert from 'node:assert/strict';
import { navigateCamera, readCameraPose, writeCameraPose } from '../../dist/renderer/camera-navigation.js';
import { WorldStateClient, type WorldStateReadResult } from '../../dist/renderer/worldstate-client.js';
import { camera, cameraData } from '../helpers/host-fixtures.ts';

const initial = () =>
  camera({ free: '/Spectator', world_up: [0, 0, 1], distance: 15, azimuth_deg: 45, elevation_deg: 30 });
const near = (actual: readonly number[], expected: readonly number[]) =>
  actual.forEach((value, index) =>
    assert.ok(Math.abs(value - expected[index]!) < 1e-6, `${value} != ${expected[index]}`),
  );

test('look preserves the eye and pan translates eye and target together for Y-up and Z-up', () => {
  for (const world_up of [
    [0, 0, 1],
    [0, 1, 0],
  ] as [number, number, number][]) {
    const start = navigateCamera({ ...initial(), world_up }, {});
    near(navigateCamera(start, { look: [30, -20] }).eye, start.eye);
    const panned = navigateCamera(start, { pan: [0.1, 0.2] });
    near(
      panned.eye.map((v, i) => v - start.eye[i]!),
      panned.target.map((v, i) => v - start.target[i]!),
    );
    assert.equal(navigateCamera(start, { dolly: 2 }).distance, 30);
  }
});

test('navigation clamps poles and distance and rejects invalid numbers', () => {
  assert.equal(navigateCamera(initial(), { orbit: [0, 999] }).elevation_deg, 89);
  assert.equal(navigateCamera(initial(), { dolly: 1e10 }).distance, 10000);
  assert.throws(() => navigateCamera(initial(), { dolly: 0 }), /positive/);
  assert.throws(() => navigateCamera(initial(), { fly: [NaN, 0, 0] }), /finite/);
});

test('spectator movement publishes a standard matrix update with the observer session', async () => {
  const requests: { path: string; body: unknown }[] = [];
  const data = new WorldStateClient({
    describeResource: async () => ({ simulation_id: 'world-1' }),
    invalidateResource: () => {},
    authoringSession: () => 'observer',
    request: async (path, options) => {
      requests.push({ path, body: JSON.parse(String(options.body)) });
      return {};
    },
  });
  const result = await writeCameraPose(data, initial(), { orbit: [10, 5], dolly: 2 }, 'world-1');
  assert.equal(result.distance, 30);
  assert.deepEqual(
    requests.map((r) => r.path),
    ['/simulations/world-1/world-state:write?session=observer'],
  );
  const body = requests[0]!.body as {
    write: { update: { attributes: string[]; columns: Record<string, { values: unknown[] }>[] } }[];
  };
  assert.deepEqual(body.write[0]!.update.attributes, ['omni:xform', 'focusDistance', 'omni:resetXformStack']);
  assert.equal(body.write[0]!.update.columns[0]!.packed_matrix4d!.values.length, 1);
});

test('a stale simulation is rejected before publishing a camera pose', async () => {
  const data = new WorldStateClient({
    describeResource: async () => ({ simulation_id: 'world-2' }),
    invalidateResource: () => {},
    request: async () => {
      throw new Error('must not send');
    },
  });
  await assert.rejects(writeCameraPose(data, initial(), { orbit: [1, 0] }, 'world-1'), /scene changed/);
});

test('continuous navigation needs one write per update and late refreshes preserve newer poses', async (t) => {
  const api = await import('../../dist/renderer/api.js');
  const { connection } = await import('../helpers/host-fixtures.ts');
  const calls: { path: string; method: string | undefined }[] = [];
  let holdReads = false;
  let releaseRead!: () => void;
  let enteredRead!: () => void;
  const readEntered = new Promise<void>((resolve) => {
    enteredRead = resolve;
  });
  const readReleased = new Promise<void>((resolve) => {
    releaseRead = resolve;
  });
  t.mock.method(globalThis, 'fetch', async (url: string, options?: RequestInit) => {
    const path = new URL(url).pathname;
    calls.push({ path, method: options?.method });
    if (path === '/connect') return Response.json(connection({ role: 'observer' }));
    if (path === '/simulations')
      return Response.json({ simulations: [{ simulation_id: 'world-1' }], total: 1, limit: 10, offset: 0 });
    if (path === '/viewport')
      return Response.json({ cameras: { active: '/Spectator', free: '/Spectator', world_up: [0, 0, 1] } });
    if (path.endsWith(':read')) {
      if (holdReads) {
        enteredRead();
        await readReleased;
      }
      return Response.json(cameraData());
    }
    return Response.json({});
  });
  api.configure('http://host.test');
  t.after(() => {
    api.disconnect();
    api.configure(null);
  });
  await api.connect();
  await api.camera({ orbit: [2, 3] });
  assert.ok(calls.some(({ path }) => path === '/simulations/world-1/world-state:write'));
  assert.ok(calls.filter(({ path }) => path === '/camera').every(({ method }) => method !== 'POST'));
  calls.length = 0;
  const next = await api.camera({ orbit: [2, 3] });
  assert.equal(next.azimuth_deg, 94);
  assert.deepEqual(calls, [{ path: '/simulations/world-1/world-state:write', method: 'POST' }]);
  holdReads = true;
  const refreshing = api.cameraState();
  await readEntered;
  assert.equal((await api.camera({ orbit: [2, 3] })).azimuth_deg, 96);
  releaseRead();
  assert.equal((await refreshing).azimuth_deg, 96, 'a late data read must not rewind navigation');
  calls.length = 0;
  assert.equal((await api.camera({ orbit: [2, 3] })).azimuth_deg, 98);
  assert.deepEqual(calls, [{ path: '/simulations/world-1/world-state:write', method: 'POST' }]);
});

test('framing publishes world coordinates without reading the spectator parent', async () => {
  const data = new WorldStateClient({
    describeResource: async () => ({ simulation_id: 'world' }),
    invalidateResource: () => {},
    request: async () => ({}),
  });
  const rows = {
    '/Rig': { 'usd-prim-type': 'Xform', 'omni:xform': [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 10, 0, 0, 1] },
    '/Rig/Scope': { 'usd-prim-type': 'Scope' },
    '/Cube': { 'usd-prim-type': 'Cube', size: 2, 'omni:xform': [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 3, 4, 5, 1] },
  };
  data.read = async (paths) => {
    assert.deepEqual(paths, ['/Cube']);
    return { simulationId: 'world', time: 0, rows, publicationTimes: {} };
  };
  let written: number[] = [];
  data.write = async (updates) => {
    written = updates[0]!.columns[0]!.packed_matrix4d!.values[0] as number[];
    assert.deepEqual(updates[0]!.columns[2], { packed_bool: { values: [true] } });
  };
  const result = await writeCameraPose(
    data,
    { ...initial(), free: '/Rig/Scope/Camera' },
    { frame: ['/Cube'] },
    'world',
  );
  near(result.target, [3, 4, 5]);
  near(written.slice(12, 15), result.eye);
});

for (const reset of [false, true]) {
  test(`scene navigation shares gesture math and preserves reset=${reset}`, async () => {
    const data = new WorldStateClient({
      describeResource: async () => ({ simulation_id: 'world' }),
      invalidateResource: () => {},
      request: async () => ({}),
    });
    data.read = async () => ({
      simulationId: 'world',
      time: 1,
      publicationTimes: {},
      rows: {
        '/Rig': { 'usd-prim-type': 'Xform', 'omni:xform': [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 10, 20, 30, 1] },
        '/Rig/Camera': {
          'usd-prim-type': 'Camera',
          'omni:resetXformStack': reset,
          'omni:fabric:worldMatrix': [1, 0, 0, 0, 0, 0, 1, 0, 0, -1, 0, 0, 1, 2, 3, 1],
        },
      },
    });
    const state = { ...initial(), active: '/Rig/Camera', locked: false, distance: 5 };
    const operations = {
      orbit: [2, 3] as [number, number],
      look: [1, -1] as [number, number],
      pan: [0.1, 0.1] as [number, number],
      dolly: 1.1,
      fly: [1, 2, 3] as [number, number, number],
    };
    const expected = navigateCamera({ ...state, target: [1, 7, 3], azimuth_deg: 90, elevation_deg: 0 }, operations);
    let writes = 0;
    data.write = async (updates, options) => {
      writes++;
      assert.equal(updates.length, 1);
      assert.deepEqual(updates[0]!.attributes, ['omni:xform']);
      assert.deepEqual(updates[0]!.keys, { packed_string: { values: ['/Rig/Camera'] } });
      const local = updates[0]!.columns[0]!.packed_matrix4d!.values[0] as number[];
      near(
        local.slice(12, 15),
        expected.eye.map((value, i) => value - (reset ? 0 : [10, 20, 30][i]!)),
      );
      assert.deepEqual(options, { simulationId: 'world', camera: { view: 3 } });
    };
    const next = await writeCameraPose(data, state, operations, 'world', 3);
    near(next.eye, expected.eye);
    near(next.target, expected.target);
    assert.equal(writes, 1);
  });
}

for (const parentType of ['', undefined]) {
  test(`scene navigation inherits a rotated ancestor through a typeless parent (${String(parentType)})`, async () => {
    const path = '/Rig/Group/Camera';
    const parent = '/Rig/Group';
    const data = new WorldStateClient({
      describeResource: async () => ({ simulation_id: 'world' }),
      invalidateResource: () => {},
      request: async () => ({}),
    });
    const rows: WorldStateReadResult['rows'] = {
      '/': { 'usd-metadata:upAxis': 'Z', 'usd-metadata:metersPerUnit': 1 },
      '/Free': { 'usd-prim-type': 'Camera', focusDistance: 5 },
      '/Rig': {
        'usd-prim-type': 'Xform',
        'omni:xform': [0, 1, 0, 0, -1, 0, 0, 0, 0, 0, 1, 0, 10, 20, 30, 1],
      },
      [parent]: parentType === undefined ? {} : { 'usd-prim-type': parentType },
      [path]: {
        'usd-prim-type': 'Camera',
        'omni:xform': [1, 0, 0, 0, 0, 0, 1, 0, 0, -1, 0, 0, 1, 2, 3, 1],
      },
    };
    data.read = async (paths) => {
      if (paths[0] !== '/') {
        assert.ok(paths.includes(path));
        assert.ok(paths.includes(parent));
        assert.ok(paths.includes('/Rig'), 'camera discovery and navigation read the complete ancestor chain');
      }
      return { simulationId: 'world', time: 1, rows, publicationTimes: {} };
    };
    let writes = 0;
    data.write = async (updates, options) => {
      writes++;
      assert.deepEqual(updates[0]!.keys, { packed_string: { values: [path] } });
      assert.deepEqual(updates[0]!.attributes, ['omni:xform']);
      const local = updates[0]!.columns[0]!.packed_matrix4d!.values[0] as number[];
      // The parent contributes identity; the grandparent rotation turns world -Y pan into local -X.
      near(local, [1, 0, 0, 0, 0, 0, 1, 0, 0, -1, 0, 0, 0, 2, 5, 1]);
      assert.deepEqual(options, { simulationId: 'world', camera: { view: 2 } });
    };
    const current = await readCameraPose(
      data,
      { cameras: { active: path, free: '/Free', world_up: [0, 0, 1] } },
      'world',
    );
    near(current.eye, [8, 21, 33]);
    near(current.target, [3, 21, 33]);
    const next = await writeCameraPose(data, { ...current, locked: false }, { pan: [0.2, 0.4] }, 'world', 2);
    near(next.eye, [8, 20, 35]);
    near(next.target, [3, 20, 35]);
    assert.equal(writes, 1);

    delete rows[parent];
    await assert.rejects(
      writeCameraPose(data, { ...current, locked: false }, { pan: [0.2, 0.4] }, 'world', 2),
      /parent transform is missing/,
    );
    assert.equal(writes, 1, 'an absent parent row still rejects the write');
  });
}

test('locked scene navigation refuses before any data access', async () => {
  const data = new WorldStateClient({
    describeResource: async () => {
      throw new Error('must not discover');
    },
    invalidateResource: () => {},
    request: async () => {
      throw new Error('must not send');
    },
  });
  await assert.rejects(
    writeCameraPose(data, { ...initial(), active: '/Camera', locked: true }, { orbit: [1, 2] }, 'world'),
    { code: 'navigation_locked' },
  );
});

test('camera authorization context is sent with the standard write body', async () => {
  const data = new WorldStateClient({
    describeResource: async () => ({ simulation_id: 'world' }),
    invalidateResource: () => {},
    authoringSession: () => 'owner',
    request: async (path, options) => {
      assert.equal(path, '/simulations/world/world-state:write?session=owner&camera_view=2');
      assert.deepEqual(Object.keys(JSON.parse(String(options.body))), ['write']);
      return {};
    },
  });
  await data.write(
    [
      {
        keys: { packed_string: { values: ['/Camera'] } },
        attributes: ['omni:xform'],
        columns: [{ packed_matrix4d: { values: [[1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]] } }],
      },
    ],
    { camera: { view: 2 } },
  );
});

for (const attribute of ['size', 'radius', 'extent']) {
  test(`framing uses ${attribute} in the shared client calculation`, async () => {
    const data = new WorldStateClient({
      describeResource: async () => ({ simulation_id: 'world' }),
      invalidateResource: () => {},
      request: async () => ({}),
    });
    const values = {
      size: 2,
      radius: Math.sqrt(3),
      extent: [
        [-1, -1, -1],
        [1, 1, 1],
      ],
    };
    data.read = async () => ({
      simulationId: 'world',
      time: 1,
      publicationTimes: {},
      rows: { '/Cube': { 'usd-prim-type': 'Cube', [attribute]: values[attribute as keyof typeof values] } },
    });
    data.write = async () => {};
    const next = await writeCameraPose(data, initial(), { frame: ['/Cube'] }, 'world');
    assert.ok(Math.abs(next.distance - (Math.sqrt(3) / Math.sin(0.75 / 2)) * 1.25) < 1e-6);
  });
}

test('bound gestures use data writes and navigation locks stay on the client', async (t) => {
  const api = await import('../../dist/renderer/api.js');
  const { connection } = await import('../helpers/host-fixtures.ts');
  let state = { ...initial(), active: '/Camera', locked: true };
  const posted: unknown[] = [];
  const writes: string[][] = [];
  t.mock.method(globalThis, 'fetch', async (url: string, options?: RequestInit) => {
    const path = new URL(url).pathname;
    if (path === '/connect') return Response.json(connection());
    if (path === '/simulations')
      return Response.json({ simulations: [{ simulation_id: 'world' }], total: 1, limit: 10, offset: 0 });
    if (path === '/viewport') {
      if (options?.method === 'POST') {
        const body = JSON.parse(String(options.body));
        posted.push(body);
        if (body.camera === null) state = { ...initial(), active: '', locked: false };
      }
      return Response.json({ cameras: { active: state.active || state.free, free: state.free, world_up: [0, 0, 1] } });
    }
    if (path.endsWith(':read')) return Response.json(cameraData(state.active || state.free));
    if (path.endsWith(':write')) writes.push(JSON.parse(String(options?.body)).write[0].update.attributes);
    return Response.json({});
  });
  api.configure('http://host.test');
  t.after(() => {
    api.disconnect();
    api.configure(null);
  });
  await api.connect();
  await assert.rejects(api.camera({ orbit: [2, 3] }), { code: 'navigation_locked' });
  const callsBeforeUnlock = t.mock.method(globalThis, 'fetch');
  await api.camera({ lock: false });
  assert.equal(callsBeforeUnlock.mock.callCount(), 0, 'unlock does not contact the host');
  assert.equal((await api.cameraState()).locked, false, 'refresh preserves the local lock');
  assert.equal((await api.cameraState(1)).locked, true, 'another viewport has its own lock');
  await api.camera({ orbit: [2, 3] });
  await api.camera({ frame: ['/Camera'] });
  assert.deepEqual(posted, []);
  assert.deepEqual(writes, [['omni:xform'], ['omni:xform']]);
  await api.camera({ standard_view: 'top' });
  assert.deepEqual(posted, [{ camera: null }]);
  assert.deepEqual(writes[2], ['omni:xform', 'focusDistance', 'omni:resetXformStack']);
});

test("camera discovery orbits around the host's up axis, without requiring stage up-axis metadata", async () => {
  const data = new WorldStateClient({
    describeResource: async () => ({ simulation_id: 'world' }),
    invalidateResource: () => {},
    request: async () => ({}),
  });
  // The root row disagrees with the host or is absent; the host's restored poses use its own axis.
  for (const root of [{ 'usd-metadata:upAxis': 'Z' }, undefined]) {
    data.read = async () => ({
      simulationId: 'world',
      time: 1,
      rows: {
        ...(root ? { '/': root } : {}),
        '/Free': {
          'usd-prim-type': 'Camera',
          'omni:xform': [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 10, 1],
          focusDistance: 10,
        },
      },
      publicationTimes: {},
    });
    const current = await readCameraPose(
      data,
      { cameras: { active: '/Free', free: '/Free', world_up: [0, 2, 0] } },
      'world',
    );
    assert.deepEqual(current.world_up, [0, 1, 0]);
    near(current.eye, [0, 0, 10]);
    near(current.target, [0, 0, 0]);
  }
  await assert.rejects(
    readCameraPose(data, { cameras: { active: '/Free', free: '/Free', world_up: [0, 0, 0] } }, 'world'),
    /invalid camera up axis/,
  );
});
