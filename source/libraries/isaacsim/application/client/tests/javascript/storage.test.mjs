// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// Persistence is the one place where a stored value from a PREVIOUS version of the app
// reaches today's code, so every test here is about a payload that should not be trusted.
// The failure being prevented is a blank window: a layout that fails to parse must yield
// the default, never propagate a null or a partial object into the renderer.

import test from 'node:test';
import assert from 'node:assert/strict';

import * as storage from '../../dist/renderer/storage.js';

test('absent storage yields the fallback, not undefined', () => {
  const fallback = { '--side-w': 320 };
  assert.equal(storage.parse(null, fallback), fallback);
  assert.equal(storage.parse(undefined, fallback), fallback);
  assert.equal(storage.parse('', fallback), fallback);
});

test('malformed JSON yields the fallback rather than throwing', () => {
  const fallback = {};
  // A write interrupted by a crash leaves exactly this.
  assert.equal(storage.parse('{"--side-w": 3', fallback), fallback);
  assert.equal(storage.parse('not json at all', fallback), fallback);
});

test('a stored null is treated as absent', () => {
  // JSON.parse('null') SUCCEEDS. Without an explicit check this returns null to a caller
  // that is about to read a property off it.
  const fallback = { ok: true };
  assert.equal(storage.parse('null', fallback), fallback);
});

test('a stored array is not accepted as a record', () => {
  // typeof [] === 'object', so a bare typeof check lets an array through and it then
  // reads as an object with numeric keys -- every lookup silently undefined.
  const fallback = { ok: true };
  assert.equal(storage.parse('[1,2,3]', fallback), fallback);
});

test('a stored scalar is not accepted as a record', () => {
  const fallback = { ok: true };
  assert.equal(storage.parse('42', fallback), fallback);
  assert.equal(storage.parse('"320px"', fallback), fallback);
});

test('a well-formed record is returned as itself', () => {
  const parsed = storage.parse('{"--side-w":420,"--content-h":180}', {});
  assert.deepEqual(parsed, { '--side-w': 420, '--content-h': 180 });
});

test('the two concerns use different keys', () => {
  // One key for everything would mean a malformed dock tree also costs the user their
  // splitter sizes, which are independently useful and much cheaper to get right.
  assert.notEqual(storage.SIZES_KEY, storage.DOCK_KEY);
});

test('read and write degrade silently when localStorage is unavailable', () => {
  // Node has no localStorage, which is exactly the shape of a browser that has it
  // disabled by policy. Neither call may throw, and read must yield the fallback.
  const fallback = { '--side-w': 320 };
  assert.equal(storage.read(storage.SIZES_KEY, fallback), fallback);
  assert.equal(storage.write(storage.SIZES_KEY, { '--side-w': 400 }), false);
});

test('read survives a localStorage whose getItem throws', () => {
  // Sandboxed frames and disabled-storage policies throw on ACCESS, not on a missing
  // property, so the probe has to be a real read inside a guard.
  const original = Object.getOwnPropertyDescriptor(globalThis, 'localStorage');
  Object.defineProperty(globalThis, 'localStorage', {
    configurable: true,
    get() { throw new Error('access denied'); },
  });
  try {
    const fallback = { safe: true };
    assert.equal(storage.read(storage.SIZES_KEY, fallback), fallback);
    assert.equal(storage.write(storage.SIZES_KEY, {}), false);
  } finally {
    if (original) Object.defineProperty(globalThis, 'localStorage', original);
    else delete globalThis.localStorage;
  }
});

test('a write that exceeds quota is reported, not thrown', () => {
  const store = new Map();
  const original = Object.getOwnPropertyDescriptor(globalThis, 'localStorage');
  Object.defineProperty(globalThis, 'localStorage', {
    configurable: true,
    value: {
      getItem: (key) => (store.has(key) ? store.get(key) : null),
      setItem: () => { throw new Error('quota exceeded'); },
    },
  });
  try {
    assert.equal(storage.write(storage.SIZES_KEY, { '--side-w': 400 }), false);
  } finally {
    if (original) Object.defineProperty(globalThis, 'localStorage', original);
    else delete globalThis.localStorage;
  }
});

test('a round trip through a working store returns the same record', () => {
  const store = new Map();
  const original = Object.getOwnPropertyDescriptor(globalThis, 'localStorage');
  Object.defineProperty(globalThis, 'localStorage', {
    configurable: true,
    value: {
      getItem: (key) => (store.has(key) ? store.get(key) : null),
      setItem: (key, value) => store.set(key, String(value)),
    },
  });
  try {
    assert.equal(storage.write(storage.SIZES_KEY, { '--side-w': 400 }), true);
    assert.deepEqual(storage.read(storage.SIZES_KEY, {}), { '--side-w': 400 });
  } finally {
    if (original) Object.defineProperty(globalThis, 'localStorage', original);
    else delete globalThis.localStorage;
  }
});

test('each app keeps its layout under its own namespace', (t) => {
  t.after(() => storage.setNamespace('app'));
  storage.setNamespace('first-app');
  assert.equal(storage.DOCK_KEY, 'first-app.layout.dock');
  assert.equal(storage.SIZES_KEY, 'first-app.layout.sizes');
  storage.setNamespace('second');
  assert.equal(storage.DOCK_KEY, 'second.layout.dock');
  assert.throws(() => storage.setNamespace('has space'), /namespace/);
  assert.throws(() => storage.setNamespace(''), /namespace/);
});
