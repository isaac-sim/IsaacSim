// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// The browser fallback for `window.simHost`.
//
// Two properties, and the first one matters more than it looks. Under Electron the real
// contextBridge is already there, and overwriting it would replace a live supervision
// channel with a stub that reports `ready` forever -- the app would stop noticing that
// its host had died. So "do not install when one exists" is a safety rule, not a nicety.
//
// The second is the bug this file exists for. Measured in headless Chromium with the
// shim absent:
//
//     Uncaught TypeError: Cannot read properties of undefined (reading 'onMenuCommand')
//
// which lands AFTER the panes mount, so the window renders perfectly and simply never
// connects. These pin the shape app.js depends on, since a browser has no other way to
// find out it is wrong until the page is open.

import { test } from 'node:test';
import assert from 'node:assert/strict';
import { createRequire } from 'node:module';

import { installHostBridge } from '../../dist/renderer/host-bridge.js';

const require = createRequire(import.meta.url);
const { HOST_BRIDGE_METHODS } = require('../../dist/electron/preload-contract.cjs');

/** Stand in for the browser globals the shim reads. Removed again after each test. */
function withWindow(location, existing = undefined) {
  global.window = { location, ...(existing ? { simHost: existing } : {}) };
  return () => {
    delete global.window;
  };
}

const ORIGIN = { origin: 'http://10.0.0.5:8214', search: '' };

test('a browser with no bridge gets one', () => {
  const restore = withWindow(ORIGIN);
  try {
    assert.equal(installHostBridge(), true);
    assert.equal(typeof window.simHost.url, 'function');
  } finally {
    restore();
  }
});

test('an existing bridge is never replaced', () => {
  // Electron's preload has already published the real one. Replacing it would swap a
  // live supervision channel for a stub that always says 'ready'.
  const real = { url: async () => 'http://127.0.0.1:9999' };
  const restore = withWindow(ORIGIN, real);
  try {
    assert.equal(installHostBridge(), false);
    assert.equal(window.simHost, real);
  } finally {
    restore();
  }
});

test('the host defaults to the origin that served the page', async () => {
  // A browser is talking to whoever served it. Hard-coding 127.0.0.1 would break every
  // deployment that is not the developer's own machine.
  const restore = withWindow(ORIGIN);
  try {
    installHostBridge();
    assert.equal(await window.simHost.url(), 'http://10.0.0.5:8214');
  } finally {
    restore();
  }
});

test('?host= points the page at a host that did not serve it', async () => {
  // The split deployment: page from a static server, simulation elsewhere.
  const restore = withWindow({ origin: 'http://pages.example', search: '?host=http://10.1.2.3:8214' });
  try {
    installHostBridge();
    assert.equal(await window.simHost.url(), 'http://10.1.2.3:8214');
  } finally {
    restore();
  }
});

test('status reports ready so the client will actually poll', async () => {
  // Nothing supervises a browser deployment, so there is no process state to report.
  // Claiming 'ready' hands the question to the ordinary request path, which does know.
  const restore = withWindow(ORIGIN);
  try {
    installHostBridge();
    assert.equal(await window.simHost.status(), 'ready');
  } finally {
    restore();
  }
});

test('both subscriptions return an unsubscribe function', () => {
  // app.js is entitled to call what preload.cjs documents it returns. A shim that
  // returned undefined would throw on teardown instead of at the call site.
  const restore = withWindow(ORIGIN);
  try {
    installHostBridge();
    assert.equal(typeof window.simHost.onStatus(() => {}), 'function');
    assert.equal(typeof window.simHost.onMenuCommand(() => {}), 'function');
  } finally {
    restore();
  }
});

test('a trailing slash on ?host= is stripped', async () => {
  // api.js builds `${baseUrl}${path}`, so a trailing slash produces `//state` -- and the
  // host compares paths exactly, so EVERY route would 404. location.origin never carries
  // one; a hand-typed override easily does, which is exactly where this comes from.
  const restore = withWindow({ origin: 'http://pages.example', search: '?host=http://h:8214/' });
  try {
    installHostBridge();
    assert.equal(await window.simHost.url(), 'http://h:8214');
  } finally {
    restore();
  }
});

test('an empty ?host= falls back to the origin', async () => {
  const restore = withWindow({ origin: 'http://10.0.0.5:8214', search: '?host=' });
  try {
    installHostBridge();
    assert.equal(await window.simHost.url(), 'http://10.0.0.5:8214');
  } finally {
    restore();
  }
});

test('the browser shim offers exactly the reviewed preload bridge', () => {
  const restore = withWindow(ORIGIN);
  try {
    installHostBridge();
    assert.deepEqual(Object.keys(window.simHost).sort(), [...HOST_BRIDGE_METHODS].sort());
  } finally {
    restore();
  }
});

test('the browser bridge reads the launch token from the page URL', async () => {
  const restore = withWindow({ origin: 'http://127.0.0.1:8214', search: '?entry=index.js&token=abc123' });
  try {
    installHostBridge();
    assert.equal(await window.simHost.token(), 'abc123');
  } finally {
    restore();
  }
});

test('a long run of slashes in the host override is trimmed', async () => {
  const restore = withWindow({ origin: 'http://pages.example', search: '?host=http://h:8214/' + '/'.repeat(100000) });
  try {
    installHostBridge();
    assert.equal(await window.simHost.url(), 'http://h:8214');
  } finally {
    restore();
  }
});

test('slashes within the host override survive suffix trimming', async () => {
  const host = 'http://h:8214/' + '/'.repeat(100000) + 'api';
  const restore = withWindow({ origin: 'http://pages.example', search: '?host=' + host });
  try {
    installHostBridge();
    assert.equal(await window.simHost.url(), host);
  } finally {
    restore();
  }
});
