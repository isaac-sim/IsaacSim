// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

import assert from 'node:assert/strict';
import { test, type TestContext } from 'node:test';
import * as api from '../../dist/renderer/api.js';
import { cameraData, connection } from '../helpers/host-fixtures.ts';

function deferred() {
  let resolve!: () => void;
  const promise = new Promise<void>((done) => {
    resolve = done;
  });
  return { promise, resolve };
}

async function setup(t: TestContext, bound = false) {
  const state = { active: bound ? '/Scene' : '/Spectator', simulationId: 'world-1', failAfterWrite: false };
  const calls: string[] = [];
  const poses = new Map<string, number[]>();
  let held: { entered: ReturnType<typeof deferred>; release: ReturnType<typeof deferred> } | undefined;
  let heldRead: { entered: ReturnType<typeof deferred>; release: ReturnType<typeof deferred> } | undefined;
  t.mock.method(globalThis, 'fetch', async (url: string, options: RequestInit = {}) => {
    const path = new URL(url).pathname;
    calls.push(path);
    if (path === '/connect') return Response.json(connection());
    if (path === '/disconnect') return Response.json({});
    if (path === '/simulations')
      return Response.json({ simulations: [{ simulation_id: state.simulationId }], total: 1, limit: 10, offset: 0 });
    if (path.endsWith(':stop')) {
      state.simulationId = 'world-2';
      state.active = '/Spectator';
      return new Response(null, { status: 204 });
    }
    if (path === '/viewport') {
      if (options.method === 'POST')
        state.active = (JSON.parse(String(options.body)) as { camera: string | null }).camera ?? '/Spectator';
      return Response.json({ cameras: { active: state.active, free: '/Spectator', world_up: [0, 0, 1] } });
    }
    if (path.endsWith(':read')) {
      const result = cameraData(state.active);
      const pose = poses.get(state.active);
      if (pose) result.result_sets[1]!.columns[2]!.packed_matrix4d!.values = [pose];
      if (heldRead) {
        // The response carries the pose published when the read arrived, however late it is delivered.
        const wait = heldRead;
        heldRead = undefined;
        wait.entered.resolve();
        await wait.release.promise;
      }
      return Response.json(result);
    }
    if (path.endsWith(':write')) {
      if (held) {
        const wait = held;
        held = undefined;
        wait.entered.resolve();
        await wait.release.promise;
      }
      const body = JSON.parse(String(options.body)) as {
        write: {
          update: {
            keys: { packed_string: { values: string[] } };
            columns: { packed_matrix4d?: { values: number[][] } }[];
          };
        }[];
      };
      const update = body.write[0]!.update;
      poses.set(update.keys.packed_string.values[0]!, update.columns[0]!.packed_matrix4d!.values[0]!);
      return state.failAfterWrite
        ? Response.json({ code: 'UNAVAILABLE', message: 'Publication outcome unavailable' }, { status: 503 })
        : Response.json({});
    }
    throw new Error(`Unexpected request: ${path}`);
  });
  api.configure('http://camera-cache.test');
  t.after(() => {
    api.disconnect();
    api.configure(null);
  });
  await api.connect();
  return {
    calls,
    state,
    holdWrite() {
      held = { entered: deferred(), release: deferred() };
      return held;
    },
    setPose(path: string, pose: number[]) {
      poses.set(path, pose);
    },
    holdRead() {
      heldRead = { entered: deferred(), release: deferred() };
      return heldRead;
    },
  };
}

function near(actual: readonly number[], expected: readonly number[]) {
  actual.forEach((value, index) =>
    assert.ok(Math.abs(value - expected[index]!) < 1e-6, `${value} != ${expected[index]}`),
  );
}

test('a refresh during a pending write joins publication and the next gesture keeps its pose', async (t) => {
  const host = await setup(t);
  await api.cameraState();
  const held = host.holdWrite();
  const writing = api.camera({ pan: [0.1, 0] });
  await held.entered.promise;
  host.calls.length = 0;
  const refreshing = api.cameraState();
  await new Promise((resolve) => setImmediate(resolve));
  const callsDuringWrite = [...host.calls];
  held.release.resolve();
  const [written, refreshed] = await Promise.all([writing, refreshing]);
  assert.deepEqual(callsDuringWrite, [], 'refresh cannot read a pose older than the pending publication');
  near(written.eye, [-0.5, 2, 3]);
  near(refreshed.eye, written.eye);
  const next = await api.camera({ pan: [0.1, 0] });
  near(next.eye, [-2, 2, 3]);
  assert.deepEqual(host.calls, ['/simulations/world-1/world-state:write']);
});

test('repeated locked gestures keep cached state and a joining refresh does not inherit the refusal', async (t) => {
  const host = await setup(t, true);
  assert.equal((await api.cameraState()).locked, true);
  host.calls.length = 0;
  for (let attempt = 0; attempt < 3; attempt++) {
    const refused = assert.rejects(api.camera({ orbit: [2, 3] }), { code: 'navigation_locked' });
    assert.equal((await api.cameraState()).locked, true);
    await refused;
  }
  assert.equal(host.calls.length, 0);
  assert.equal((await api.camera({ lock: false })).locked, false);
  assert.equal(host.calls.length, 0);
  near((await api.camera({ pan: [0.1, 0] })).eye, [-0.5, 2, 3]);
  assert.ok(host.calls.includes('/simulations/world-1/world-state:write'));
  assert.ok(!host.calls.includes('/viewport'), 'unlocking preserves the discovered pose');
});

test('local gesture validation preserves published state without rediscovery', async (t) => {
  const host = await setup(t);
  await api.cameraState();
  host.calls.length = 0;
  await assert.rejects(api.camera({ dolly: 0 }), /positive/);
  await assert.rejects(api.camera({ pan: [NaN, 0] }), /finite/);
  await assert.rejects(api.camera({ frame: [] }), /Nothing is selected/);
  assert.equal(host.calls.length, 0);
  near((await api.camera({ pan: [0.1, 0] })).eye, [-0.5, 2, 3]);
  assert.deepEqual(host.calls, ['/simulations/world-1/world-state:write']);
});

test('an uncertain remote failure invalidates state before the next gesture', async (t) => {
  const host = await setup(t);
  await api.cameraState();
  host.state.failAfterWrite = true;
  await assert.rejects(api.camera({ pan: [0.1, 0] }), { code: 'UNAVAILABLE' });
  host.state.failAfterWrite = false;
  host.calls.length = 0;
  near((await api.camera({ pan: [0.1, 0] })).eye, [-2, 2, 3]);
  assert.ok(host.calls.includes('/viewport'));
  assert.ok(host.calls.includes('/simulations/world-1/world-state:read'));
});

test('an invalidated simulation is rediscovered before trusting a cached navigation lock', async (t) => {
  const host = await setup(t, true);
  assert.equal((await api.cameraState()).locked, true);
  await api.submit('stop');
  host.calls.length = 0;
  const free = await api.camera({ pan: [0.1, 0] });
  assert.equal(free.active, '');
  assert.equal(free.locked, false);
  near(free.eye, [-0.5, 2, 3]);
  assert.ok(host.calls.includes('/simulations'));
  assert.ok(host.calls.includes('/simulations/world-2/world-state:write'));
});

test('a refresh that overlaps an uncertain write failure does not restore its older pose', async (t) => {
  const host = await setup(t);
  await api.cameraState();
  const read = host.holdRead();
  const refreshing = api.cameraState();
  await read.entered.promise;
  host.state.failAfterWrite = true;
  await assert.rejects(api.camera({ pan: [0.1, 0] }), { code: 'UNAVAILABLE' });
  host.state.failAfterWrite = false;
  read.release.resolve();
  near((await refreshing).eye, [1, 2, 3]);
  host.calls.length = 0;
  near((await api.camera({ pan: [0.1, 0] })).eye, [-2, 2, 3]);
  assert.ok(host.calls.includes('/viewport'), 'the failed write still forces rediscovery');
});

test('a refresh that overlaps a successful write keeps the written pose', async (t) => {
  const host = await setup(t);
  await api.cameraState();
  const read = host.holdRead();
  const refreshing = api.cameraState();
  await read.entered.promise;
  const written = await api.camera({ pan: [0.1, 0] });
  read.release.resolve();
  await refreshing;
  host.calls.length = 0;
  near((await api.camera({ pan: [0.1, 0] })).eye, [-2, 2, 3]);
  near(written.eye, [-0.5, 2, 3]);
  assert.deepEqual(host.calls, ['/simulations/world-1/world-state:write']);
});

test('a refresh joining navigation across a world replacement reads the new world', async (t) => {
  const host = await setup(t);
  await api.cameraState();
  const held = host.holdWrite();
  const writing = api.camera({ pan: [0.1, 0] });
  await held.entered.promise;
  const refreshing = api.cameraState();
  await api.submit('stop');
  host.calls.length = 0;
  held.release.resolve();
  await writing;
  await refreshing;
  assert.ok(host.calls.includes('/simulations/world-2/world-state:read'), 'the cached world-1 pose is not reused');
});

test('a refresh read released while a write is in flight neither caches nor replaces the written pose', async (t) => {
  const host = await setup(t);
  await api.cameraState();
  const read = host.holdRead();
  const refreshing = api.cameraState();
  await read.entered.promise;
  const held = host.holdWrite();
  const writing = api.camera({ pan: [0.1, 0] });
  await held.entered.promise;
  read.release.resolve();
  near((await refreshing).eye, [1, 2, 3]);
  held.release.resolve();
  near((await writing).eye, [-0.5, 2, 3]);
  host.calls.length = 0;
  near((await api.camera({ pan: [0.1, 0] })).eye, [-2, 2, 3]);
  assert.deepEqual(host.calls, ['/simulations/world-1/world-state:write']);
});

test('an older overlapping refresh that finishes last does not overwrite a newer cached read', async (t) => {
  const host = await setup(t);
  await api.cameraState();
  const read = host.holdRead();
  const older = api.cameraState();
  await read.entered.promise;
  // Another client moves the camera; a newer refresh caches that pose before the older one completes.
  host.setPose('/Spectator', [1, 0, 0, 0, 0, 0, 1, 0, 0, -1, 0, 0, 5, 2, 3, 1]);
  near((await api.cameraState()).eye, [5, 2, 3]);
  read.release.resolve();
  near((await older).eye, [5, 2, 3]);
  host.calls.length = 0;
  near((await api.camera({ pan: [0.1, 0] })).eye, [3.5, 2, 3]);
  assert.deepEqual(host.calls, ['/simulations/world-1/world-state:write']);
});
