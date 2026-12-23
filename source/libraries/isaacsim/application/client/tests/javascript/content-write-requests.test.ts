// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// What the content browser's writes actually put on the wire.
//
// This file exists because of a bug that no other kind of test here would have caught.
// The host's copy route grew an optional `name`, the pane passed one, and `api.copyEntry`
// took two parameters -- so the third argument was dropped between them. Nothing failed
// loudly: the request was well formed, the host did exactly what it was asked, and
// "duplicate this file" came back as "that name is already taken" while the caller could
// see it passing a name. It took driving the running app to notice.
//
// A signature mismatch between two modules is invisible to lint (the call is valid), to
// the pane's own tests (they stop at the plan), and to the host's (the request never
// carried the field). Asserting the request body is what closes that gap.
//
// The Content-Type assertion is load-bearing for a different reason: the host now refuses
// any POST that is not `application/json`, because a CORS-simple content type would let a
// page on another origin reach these routes without a preflight. If this client ever
// stops sending it, every write stops working.

import { present, jsonBody } from '../helpers/assertions.ts';
import { connection } from '../helpers/host-fixtures.ts';
import { test } from 'node:test';
import assert from 'node:assert/strict';

import * as api from '../../dist/renderer/api.js';

//: The session the fake /connect hands back. Writes are authoring routes now, so they
//: carry `?session=` and refuse to send anything at all without one -- `capture` has to
//: connect first or every assertion below reads an empty array.
const SESSION = 'test-session';

/** Capture one request instead of making it. */
async function capture(run: () => Promise<unknown>) {
  const original = globalThis.fetch;
  const calls: { url: string; options: RequestInit; body: Record<string, unknown> | null }[] = [];
  globalThis.fetch = async (input, options = {}) => {
    const url = String(input);
    calls.push({ url, options, body: options?.body ? jsonBody(options) : null });
    const reply = url.endsWith('/connect') ? JSON.stringify(connection({ session_id: SESSION })) : '{"path":"x"}';
    return new Response(reply);
  };
  try {
    api.configure('http://127.0.0.1:8214');
    await api.connect();
    calls.length = 0; // drop /capabilities and /connect; the writes are the subject
    await run();
  } finally {
    globalThis.fetch = original;
  }
  return calls;
}

test('a named copy carries the name', async () => {
  // The regression this file exists for.
  const [call] = await capture(() => api.copyEntry('D:\\a\\f.usd', 'D:\\a', 'f (copy).usd'));
  assert.equal(present(present(call).body).name, 'f (copy).usd');
  assert.deepEqual(present(call).body, { source: 'D:\\a\\f.usd', destination: 'D:\\a', name: 'f (copy).usd' });
});

test('an unnamed copy omits the key rather than sending null', async () => {
  // The host tells "no name given" apart from a name it has to validate; a null would be
  // rejected as a bad argument rather than defaulting to the source's own name.
  const [call] = await capture(() => api.copyEntry('D:\\a\\f.usd', 'D:\\b'));
  assert.deepEqual(present(call).body, { source: 'D:\\a\\f.usd', destination: 'D:\\b' });
  assert.ok(!('name' in present(present(call).body)), 'name must be absent, not null');
});

test('each write goes to its own route with the keys that route requires', async () => {
  const cases: [() => Promise<unknown>, string, Record<string, string>][] = [
    [() => api.createFolder('D:\\a', 'made'), '/content/mkdir', { parent: 'D:\\a', name: 'made' }],
    [() => api.renameEntry('D:\\a\\f.usd', 'g.usd'), '/content/rename', { path: 'D:\\a\\f.usd', name: 'g.usd' }],
    [() => api.deleteEntry('D:\\a\\f.usd'), '/content/delete', { path: 'D:\\a\\f.usd' }],
    [() => api.moveEntry('D:\\a\\f.usd', 'D:\\b'), '/content/move', { source: 'D:\\a\\f.usd', destination: 'D:\\b' }],
  ];
  for (const [run, route, body] of cases) {
    const [call] = await capture(run);
    const { pathname, searchParams } = new URL(present(call).url);
    assert.equal(pathname, route);
    assert.deepEqual(present(call).body, body);
    // The session is not decoration here: without it the host answers 401, because
    // these routes require authoring rights and a role is carried by the session.
    assert.equal(searchParams.get('session'), SESSION);
  }
});

test('every write is a POST, and JSON, which is what the host requires', async () => {
  // Not decoration: `application/json` is not a CORS-simple type, so it forces a
  // preflight, which is what makes the host's origin allowlist enforceable.
  const runs = [
    () => api.createFolder('D:\\a', 'made'),
    () => api.renameEntry('D:\\a\\f.usd', 'g.usd'),
    () => api.deleteEntry('D:\\a\\f.usd'),
    () => api.copyEntry('D:\\a\\f.usd', 'D:\\b'),
    () => api.moveEntry('D:\\a\\f.usd', 'D:\\b'),
  ];
  for (const run of runs) {
    const [call] = await capture(run);
    assert.equal(present(call).options.method, 'POST');
    assert.equal(new Headers(present(call).options.headers).get('Content-Type'), 'application/json');
  }
});
