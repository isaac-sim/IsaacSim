// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// Every request carries a deadline.
//
// Without one, a host that accepts the connection and then never answers -- suspended, or
// a firewall dropping packets rather than refusing them -- leaves `fetch` neither
// resolving nor rejecting. The poll loop awaits each reply before scheduling the next, so
// it never completes an iteration, nothing counts a failure, and the client sits looking
// healthy for as long as the browser's own TCP timeouts allow. Under Electron the
// supervisor would at least notice the process die; a browser supervises nothing, which
// is what makes this worth pinning here.
//
// The value matters as much as its presence: it has to clear the host's own longest wait
// (`MAX_POLL_SECONDS = 30` in service/transport.py), or the client would cut off replies
// that were coming.

import { present } from '../helpers/assertions.ts';
import { test } from 'node:test';
import assert from 'node:assert/strict';

import * as api from '../../dist/renderer/api.js';

/** Capture what `request()` hands to fetch, without making one. */
function withFetch(handler?: typeof fetch) {
  const original = globalThis.fetch;
  const calls: { url: Parameters<typeof fetch>[0]; options: RequestInit }[] = [];
  globalThis.fetch = async (url, options = {}) => {
    calls.push({ url, options });
    return handler ? handler(url, options) : Response.json({ viewport_sources: [] });
  };
  return {
    calls,
    restore: () => {
      globalThis.fetch = original;
    },
  };
}

test('a request carries an abort signal', async () => {
  const { calls, restore } = withFetch();
  try {
    api.configure('http://127.0.0.1:8214');
    await api.state();
    assert.equal(calls.length, 1);
    assert.ok(present(calls[0]).options.signal, 'no signal was passed to fetch');
    assert.equal(typeof present(present(calls[0]).options.signal).aborted, 'boolean');
  } finally {
    restore();
  }
});

test('the deadline clears the host own longest wait', () => {
  // service/transport.py caps a long poll at MAX_POLL_SECONDS = 30. A shorter deadline
  // here would abandon replies that were on their way, which is worse than waiting.
  assert.ok(api.REQUEST_TIMEOUT_MS > 30_000, `${api.REQUEST_TIMEOUT_MS}ms would cut the host's own 30s long poll`);
});

test('the deadline is finite', () => {
  // The whole point. `Infinity` or 0 would reinstate the hang this prevents.
  assert.ok(Number.isFinite(api.REQUEST_TIMEOUT_MS) && api.REQUEST_TIMEOUT_MS > 0);
});

test('a caller signal cancels requests without removing the deadline', () => {
  const { calls, restore } = withFetch();
  try {
    api.configure('http://127.0.0.1:8214');
    const controller = new AbortController();
    api.request('/state', { signal: controller.signal });
    const combined = present(calls[0]).options.signal;
    assert.notEqual(combined, controller.signal);
    controller.abort();
    assert.equal(present(combined).aborted, true);
    assert.equal(present(combined).reason, controller.signal.reason);
  } finally {
    restore();
  }
});
