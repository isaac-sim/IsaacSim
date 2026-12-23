// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import { present, jsonBody } from '../helpers/assertions.ts';
import type { TestContext } from 'node:test';
import { connection, simulation, simulations } from '../helpers/host-fixtures.ts';

import test from 'node:test';
import assert from 'node:assert/strict';
import * as api from '../../dist/renderer/api.js';
import { ApiError } from '../../dist/renderer/errors.js';

async function connect(t: TestContext, handler: (url: URL, options: RequestInit) => unknown) {
  api.configure('http://host.test');
  t.mock.method(globalThis, 'fetch', async (url: string, options: RequestInit = {}) => {
    const path = new URL(url).pathname;
    if (path === '/simulations') return Response.json(simulations());
    if (path.endsWith(':read')) {
      const body = jsonBody(options).read as {
        select: string[];
        filter: { predicates: { values: { packed_string: { values: string[] } } }[] };
      };
      const paths = body.filter.predicates[0]!.values.packed_string.values;
      const name = body.select.find((name) => name !== 'usd-path')!;
      const vector = name === 'velocity';
      return Response.json({
        read_watermark_ns: 1,
        result_sets: [
          {
            simulation_time_ns: 1,
            attributes: ['usd-path', name],
            columns: [
              { packed_string: { values: paths } },
              {
                [name === 'visibility' ? 'packed_token' : vector ? 'packed_double3' : 'packed_double']: {
                  values: paths.map((_, i) => (name === 'visibility' ? 'inherited' : vector ? [1, 2 + i, 3 + i] : 1)),
                },
              },
            ],
          },
        ],
      });
    }
    const payload =
      path === '/capabilities'
        ? {}
        : path === '/connect'
          ? connection({ session_id: 'owner' })
          : path === '/state'
            ? simulation({ generation: 7 })
            : path === '/disconnect'
              ? {}
              : await handler(new URL(url), options);
    return payload instanceof Response ? payload : new Response(JSON.stringify(payload));
  });
  t.after(async () => {
    await api.disconnect();
    api.configure(null);
  });
  await api.connect();
}

for (const value of ['invisible', 'inherited']) {
  test(`visibility ${value} uses the shared typed property write path`, async (t) => {
    let posts = 0;
    await connect(t, (url, options) => {
      assert.equal(url.pathname, '/simulations/test-world/world-state:write');
      assert.equal(url.searchParams.get('session'), 'owner');
      assert.equal(options.method, 'POST');
      assert.deepEqual(jsonBody(options), {
        write: [
          {
            update: {
              keys: { packed_string: { values: ['/A'] } },
              attributes: ['visibility'],
              columns: [{ packed_token: { values: [value] } }],
            },
          },
        ],
      });
      posts++;
      return {};
    });
    assert.equal((await api.writeProperty('/A', 'visibility', value)).applied, true);
    assert.equal(posts, 1);
  });
}

test('scalar properties use typed writes and propagate rejection without retrying', async (t) => {
  let posts = 0;
  await connect(t, (url, options) => {
    assert.equal(url.pathname, '/simulations/test-world/world-state:write');
    assert.deepEqual(jsonBody(options).write, [
      {
        update: {
          keys: { packed_string: { values: ['/A'] } },
          attributes: ['size'],
          columns: [{ packed_double: { values: [2] } }],
        },
      },
    ]);
    posts++;
    throw new ApiError('Target is missing', 'NOT_FOUND');
  });
  await assert.rejects(api.writeProperty('/A', 'size', 2), { code: 'NOT_FOUND' });
  assert.equal(posts, 1);
});

test('shared property edits send typed values and activation-time component metadata', async (t) => {
  let posts = 0;
  await connect(t, (url, options) => {
    assert.equal(url.pathname, '/simulations/test-world/world-state:write');
    assert.equal(url.searchParams.get('session'), 'owner');
    assert.equal(url.searchParams.get('component'), '0');
    assert.ok(url.searchParams.get('command_id'));
    assert.deepEqual(jsonBody(options), {
      write: [
        {
          update: {
            keys: { packed_string: { values: ['/A', '/B'] } },
            attributes: ['velocity'],
            columns: [
              {
                packed_double3: {
                  values: [
                    [10, 2, 3],
                    [10, 3, 4],
                  ],
                },
              },
            ],
          },
        },
      ],
    });
    posts++;
    return {};
  });
  await api.writeProperties(['/A', '/B'], 'velocity', { kind: 'set_component', component: 0, value: 10 }, 7);
  assert.equal(posts, 1);
});

for (const code of ['NOT_FOUND', 'INVALID_ARGUMENT', 'PRECONDITION_FAILED']) {
  test(`a rejected shared edit does not poll or resubmit: ${code}`, async (t) => {
    const requests: string[] = [];
    await connect(t, (url) => {
      requests.push(url.pathname);
      throw new ApiError('Property edit refused', code);
    });
    await assert.rejects(api.writeProperties(['/A', '/B'], 'mass', { kind: 'set', value: 10 }, 7), { code });
    assert.deepEqual(requests, ['/simulations/test-world/world-state:write']);
  });
}

test('an uncertain shared edit queries the external receipt without resubmitting', async (t) => {
  let posts = 0,
    polls = 0;
  let identifier: string | null = null;
  await connect(t, (url, options) => {
    if (options.method === 'POST') {
      posts++;
      identifier = url.searchParams.get('command_id');
      return Response.json(
        { code: 'TIMEOUT', message: 'Write publication was not confirmed; it may still apply', details: {} },
        { status: 408 },
      );
    }
    polls++;
    assert.equal(url.pathname, '/prim/command');
    assert.equal(url.searchParams.get('id'), identifier);
    assert.equal(url.searchParams.get('generation'), '7');
    assert.equal(url.searchParams.get('source'), 'external');
    return { state: 'applied', activation_time_ns: '42' };
  });
  const result = await api.writeProperties(['/A', '/B'], 'mass', { kind: 'set', value: 10 }, 7);
  assert.deepEqual(result, { applied: true, paths: ['/A', '/B'], name: 'mass', outcome: 'success' });
  assert.equal(posts, 1);
  assert.equal(polls, 1);
});

for (const route of ['/manipulation', '/authoring']) {
  test(`${route} submits once and retains the command owner while polling`, async (t) => {
    let command: Record<string, unknown> | undefined,
      posts = 0,
      polls = 0;
    await connect(t, (url: URL, options: RequestInit) => {
      assert.equal(url.searchParams.get('session'), 'owner');
      if (options.method === 'POST') {
        posts++;
        command = jsonBody(options);
        assert.equal(command.at_ns, null);
        api.disconnect(); // A connection change must not change the submitted command's owner.
        return { accepted: true, command_id: jsonBody(options).command_id, at_ns: null };
      }
      polls++;
      assert.equal(url.pathname, `${route}/command`);
      assert.equal(url.searchParams.get('id'), present(command).command_id);
      if (route === '/manipulation') {
        assert.equal(url.searchParams.get('generation'), '7');
        assert.equal(url.searchParams.get('authoring'), 'true');
      }
      return polls === 1
        ? { state: 'pending' }
        : { state: 'applied', position: [0, 0, 0], orientation: [0, 0, 0, 1], activation_time_ns: '42' };
    });
    const result =
      route === '/manipulation'
        ? await api.manipulate({
            action: 'begin',
            generation: 7,
            authoring: true,
            gesture: 'drag',
            sequence: 0,
            paths: ['/Cube'],
            space: 'Local',
          })
        : await api.saveScene(7, '/tmp/edited.usda');
    assert.ok('activation_time_ns' in result);
    assert.equal(result.activation_time_ns, '42');
    assert.equal(posts, 1);
    assert.equal(polls, 2);
    if (route === '/authoring') assert.equal(present(command).action, 'save');
  });
}

for (const state of ['failed', 'unknown']) {
  test(`editing stops polling on a ${state} receipt`, async (t) => {
    let polls = 0;
    await connect(t, (_url: URL, options: RequestInit = {}) => {
      if (options.method === 'POST') return { accepted: true, command_id: jsonBody(options).command_id, at_ns: null };
      polls++;
      return { state, ...(state === 'failed' ? { error: 'Save rejected' } : {}) };
    });
    await assert.rejects(
      api.saveScene(7, '/tmp/edited.usda'),
      state === 'failed' ? /Save rejected/ : /receipt is unavailable/,
    );
    assert.equal(polls, 1);
  });
}

test('an editing timeout exposes the receipt needed to recover without resubmitting', async (t) => {
  let now = 0;
  let command: Record<string, unknown> | undefined;
  t.mock.method(Date, 'now', () => now);
  await connect(t, (_url: URL, options: RequestInit = {}) => {
    if (options.method === 'POST') {
      command = jsonBody(options);
      return { accepted: true, command_id: jsonBody(options).command_id, at_ns: null };
    }
    now = 10001;
    return { state: 'pending' };
  });
  await assert.rejects(api.saveScene(7, '/tmp/edited.usda'), (error) => {
    assert.ok(error instanceof Error && 'command_id' in error && 'receiptPath' in error);
    assert.ok(typeof error.receiptPath === 'string');
    assert.match(error.message, /timed out/);
    assert.equal(error.command_id, present(command).command_id);
    assert.equal(new URL(error.receiptPath, present(api.base())).searchParams.get('id'), present(command).command_id);
    return true;
  });
});

test('a completed manipulation returns its inline receipt without polling', async (t) => {
  let posts = 0;
  await connect(t, (url: URL, options: RequestInit) => {
    assert.equal(url.pathname, '/manipulation');
    assert.equal(options.method, 'POST');
    posts++;
    return { state: 'applied', position: [1, 2, 3], orientation: [0, 0, 0, 1], activation_time_ns: '42' };
  });
  const result = await api.manipulate({
    action: 'begin',
    generation: 7,
    authoring: true,
    gesture: 'drag',
    sequence: 0,
    paths: ['/Cube'],
    space: 'Local',
  });
  assert.deepEqual(result.position, [1, 2, 3]);
  assert.equal(posts, 1);
});

test('a live manipulation receipt decodes when physics applies the pose', async (t) => {
  await connect(t, () => ({
    state: 'applied',
    position: [1, 2, 3],
    orientation: [0, 0, 0, 1],
    activation_time_ns: '42',
    scheduled: 'on_resume',
  }));
  const result = await api.manipulate({
    action: 'begin',
    generation: 7,
    authoring: false,
    gesture: 'drag',
    sequence: 0,
    paths: ['/Cube'],
    space: 'Local',
  });
  assert.equal(result.scheduled, 'on_resume');
});

test('an inline command failure is surfaced without polling or resubmission', async (t) => {
  await connect(t, (_url: URL, options: RequestInit = {}) => {
    assert.equal(options.method, 'POST');
    return { state: 'failed', error: 'The scene changed' };
  });
  await assert.rejects(
    api.manipulate({
      action: 'begin',
      paths: ['/Cube'],
      space: 'Local',
      generation: 7,
      authoring: true,
      gesture: 'drag',
      sequence: 0,
    }),
    /The scene changed/,
  );
});

test('decoder errors expose the endpoint and field, never the session query', async (t) => {
  await connect(t, () => ({}));
  await assert.rejects(api.cameraState(7), (error) => {
    assert.ok(error instanceof TypeError);
    assert.match(error.message, /\/viewport.cameras/);
    assert.doesNotMatch(error.message, /session|owner|\?/);
    return true;
  });
});

test('serialization failures never submit or query command receipts', async (t) => {
  const requests: string[] = [];
  await connect(t, (url) => {
    requests.push(url.pathname);
    return {};
  });
  await assert.rejects(api.writeProperties(['/A'], 'mass', { kind: 'set', value: 2 ** 54 }, 7), /Use BigInt/);
  assert.deepEqual(requests, []);
});

for (const failure of ['network', 'malformed response']) {
  test(`${failure} after dispatch recovers a single submission`, async (t) => {
    let posts = 0;
    await connect(t, (url, options) => {
      if (options.method === 'POST') {
        posts++;
        if (failure === 'network') throw new TypeError('network connection lost');
        return new Response('{incomplete');
      }
      assert.equal(url.pathname, '/prim/command');
      return { state: 'applied', activation_time_ns: '12' };
    });
    assert.deepEqual(await api.writeProperties(['/A'], 'mass', { kind: 'set', value: 2 }, 7), {
      applied: true,
      paths: ['/A'],
      name: 'mass',
      outcome: 'success',
    });
    assert.equal(posts, 1);
  });
}

test('overlapping edits submit in invocation order even when the first read stalls', async (t) => {
  const submitted: number[] = [];
  await connect(t, (url, options) => {
    assert.equal(url.pathname, '/simulations/test-world/world-state:write');
    const body = jsonBody(options).write as { update: { columns: { packed_double: { values: number[] } }[] } }[];
    submitted.push(body[0]!.update.columns[0]!.packed_double.values[0]!);
    return {};
  });
  const fetch = globalThis.fetch;
  let release!: () => void,
    started!: () => void,
    reads = 0;
  const gate = new Promise<void>((resolve) => {
    release = resolve;
  });
  const firstRead = new Promise<void>((resolve) => {
    started = resolve;
  });
  t.mock.method(globalThis, 'fetch', async (url: string, options?: RequestInit) => {
    if (new URL(url).pathname.endsWith(':read')) {
      reads++;
      if (reads === 1) {
        started();
        await gate;
      }
    }
    return fetch(url, options);
  });
  const first = api.writeProperties(['/A', '/A'], 'mass', { kind: 'set', value: 1 }, 7);
  await firstRead;
  const second = api.writeProperties(['/A'], 'mass', { kind: 'set', value: 2 }, 7);
  await new Promise<void>((resolve) => setImmediate(resolve));
  assert.equal(reads, 1);
  release();
  await Promise.all([first, second]);
  assert.deepEqual(submitted, [1, 2]);
});

test('shared edits reject a stale generation before preparing or submitting a write', async (t) => {
  const requests: string[] = [];
  await connect(t, (url) => {
    requests.push(url.pathname);
    return {};
  });
  await assert.rejects(api.writeProperties(['/A'], 'mass', { kind: 'set', value: 2 }, 6), { code: 'NOT_FOUND' });
  assert.deepEqual(requests, []);
});

test('property edits reject a resource replaced while checking its generation', async (t) => {
  const requests: string[] = [];
  await connect(t, (url) => {
    requests.push(url.pathname);
    return {};
  });
  const fetch = globalThis.fetch;
  let discoveries = 0;
  t.mock.method(globalThis, 'fetch', async (url: string, options?: RequestInit) => {
    if (new URL(url).pathname === '/simulations')
      return Response.json(simulations(++discoveries === 1 ? 'original' : 'replacement'));
    return fetch(url, options);
  });
  await assert.rejects(api.writeProperties(['/A'], 'mass', { kind: 'set', value: 2 }, 7), { code: 'NOT_FOUND' });
  assert.equal(discoveries, 2);
  assert.deepEqual(requests, []);
});
