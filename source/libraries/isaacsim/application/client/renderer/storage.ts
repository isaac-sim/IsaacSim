// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// Persisted UI preferences.
//
// Only local UI preferences live here. Nothing about the scene, the
// session or the host: those belong to the host and arrive over `/state`. A preference is
// something the host has no opinion about, which is exactly the set that has to survive a
// restart locally.
//
// Every read is defensive. The stored value is user-writable (devtools, a synced profile,
// a half-finished write during a crash) and arrives from a previous VERSION of this app as
// often as from this one. A layout that fails to parse must degrade to the default rather
// than take the window down, so `parse` never throws and never returns a partial object.

//: One key per concern rather than one key for everything, so a malformed dock tree cannot
//: also cost the user their splitter sizes. Live bindings: `setNamespace` re-points them,
//: because every app built on the framework is served from the same origin and must not
//: read another app's layout.
export let SIZES_KEY = 'app.layout.sizes';
export let DOCK_KEY = 'app.layout.dock';
export let MENUBAR_KEY = 'app.menubar';

/**
 * Prefix every key with the app's id. Call before anything reads or writes.
 *
 * @param namespace A short, stable app id, e.g. 'sim-viewer'.
 */
export function setNamespace(namespace: string) {
  if (typeof namespace !== 'string' || !/^[\w.-]+$/.test(namespace)) {
    throw new TypeError(`storage namespace must be a simple id: ${namespace}`);
  }
  SIZES_KEY = `${namespace}.layout.sizes`;
  DOCK_KEY = `${namespace}.layout.dock`;
  MENUBAR_KEY = `${namespace}.menubar`;
}

/**
 * Parse stored JSON, yielding `fallback` for anything unusable.
 *
 * Pure and exported for its own sake: it is the whole of the corruption contract, and the
 * only part of persistence that can be tested without a browser.
 *
 * `null` is treated as absent rather than as a value, because `JSON.parse('null')`
 * succeeds and would otherwise propagate a null layout into code expecting an object.
 *
 * @param raw the stored string, or null when the key is absent
 * @param fallback returned for absent, malformed, or non-object payloads
 */
export function parse<T>(raw: string | null, fallback: T): Record<string, unknown> | T {
  if (typeof raw !== 'string' || raw === '') return fallback;
  let value: unknown;
  try {
    value = JSON.parse(raw);
  } catch {
    return fallback;
  }
  //: Arrays are objects too, and every caller here wants a record. An array would pass a
  //: bare `typeof === 'object'` test and then read as an object with numeric keys.
  if (value === null || typeof value !== 'object' || Array.isArray(value)) return fallback;
  return value as Record<string, unknown>;
}

/**
 * Whether `window.localStorage` can actually be reached.
 *
 * Not merely whether it exists. Accessing it THROWS rather than returning undefined when
 * storage is disabled by policy, and reading a key can throw in a sandboxed frame, so the
 * only reliable probe is a real access inside a guard.
 */
function storage() {
  try {
    const store = globalThis.localStorage;
    if (!store) return null;
    //: Touch it. The getter above can succeed where an actual read does not.
    store.getItem(SIZES_KEY);
    return store;
  } catch {
    return null;
  }
}

/** Read and parse one key, yielding `fallback` when storage is unavailable or unusable. */
export function read<T>(key: string, fallback: T): Record<string, unknown> | T {
  const store = storage();
  if (!store) return fallback;
  try {
    return parse(store.getItem(key), fallback);
  } catch {
    return fallback;
  }
}

/**
 * Write one key, silently doing nothing when storage is unavailable.
 *
 * Silence is deliberate. A failed preference write is not worth an error chip: the user
 * loses a remembered size, not work, and the quota and policy failures that cause it are
 * not actionable from inside the page.
 */
export function write(key: string, value: unknown) {
  const store = storage();
  if (!store) return false;
  try {
    store.setItem(key, JSON.stringify(value));
    return true;
  } catch {
    return false;
  }
}
