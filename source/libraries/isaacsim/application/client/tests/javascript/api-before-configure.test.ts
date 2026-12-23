// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// A request before the client knows its host must fail by name.
//
// `configure` runs after an IPC round trip to the main process. The panes mount before it
// resolves -- viewports.js opens the first pane while mounting, and that pane's recovery path asks
// for /state -- so the race is reachable on an ordinary start, not just a slow one.
//
// With a null base, `${baseUrl}${path}` produced the RELATIVE url "null/state". A relative
// url resolves against the page's origin, so nothing rejected it as malformed: in a
// browser it is a 404 against the page's own host, and under Electron it becomes
// `app://renderer/null/state`, which the renderer's file protocol cannot serve. Chromium
// then prints a bare `net::ERR_FILE_NOT_FOUND` with no url, no route and no stack into
// this app -- an error that names nothing about its cause, at startup, where it reads as
// the client failing to load at all.
//
// Its own file because `configure` is module state: a sibling test that configures a host
// first would make this vacuous, and node:test gives each file a fresh process.

import { test } from 'node:test';
import assert from 'node:assert/strict';

import * as api from '../../dist/renderer/api.js';

/** Fail loudly if anything reaches the network: nothing here should. */
function noFetch() {
  const original = globalThis.fetch;
  globalThis.fetch = async (url) => {
    throw new Error(`fetch must not be called before configure, got ${url}`);
  };
  return () => {
    globalThis.fetch = original;
  };
}

test('an unconfigured client refuses to build a url out of the word "null"', async () => {
  const restore = noFetch();
  try {
    await assert.rejects(api.state(), (error) => {
      assert.ok(error instanceof Error);
      assert.match(error.message, /host/i, 'the message must say what is missing');
      assert.match(error.message, /\/state/, 'and which route was asked for');
      assert.doesNotMatch(error.message, /ERR_FILE_NOT_FOUND/);
      return true;
    });
  } finally {
    restore();
  }
});

test('the refusal happens before fetch, not after', async () => {
  // `noFetch` throws a DIFFERENT message, so a guard that ran too late would surface it.
  const restore = noFetch();
  try {
    await assert.rejects(
      api.state(),
      (error) => error instanceof Error && !/fetch must not be called/.test(error.message),
    );
  } finally {
    restore();
  }
});

test('once configured, requests go through', async () => {
  // The guard must not outlive the condition it guards against.
  const original = globalThis.fetch;
  const seen: Parameters<typeof fetch>[0][] = [];
  globalThis.fetch = async (url) => {
    seen.push(url);
    return Response.json({ viewport_sources: [] });
  };
  try {
    api.configure('http://127.0.0.1:8214');
    await api.state();
    assert.deepEqual(seen, ['http://127.0.0.1:8214/state']);
  } finally {
    globalThis.fetch = original;
  }
});
