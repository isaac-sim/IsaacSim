// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// The app has two menus and one handler.
//
// The desktop menu is built from main-manifest.cjs; the browser menu comes from
// renderer/manifest.js and exists because a browser has no equivalent. Both take their
// items from renderer/menus.js; the two lists are asserted to offer the same commands, and
// every command is asserted to be one the client actually handles.
//
// What is deliberately NOT compared is the menu STRUCTURE the framework adds: the native
// menu carries roles a page cannot offer (quit, reload, devtools, zoom, fullscreen) and
// accelerators only the OS can register.

import test from 'node:test';
import assert from 'node:assert/strict';
import { createRequire } from 'node:module';

import manifest from '../dist/renderer/manifest.js';
import { present, itemsFor, BUILTIN_COMMANDS, menuTemplate, normalizeManifest } from './framework.ts';
import type { MenuDefinition } from './framework.ts';

const require = createRequire(import.meta.url);
const { appManifest } = require('../dist/main-manifest.cjs') as typeof import('../dist/main-manifest.cjs');

const verbsOf = (menus: readonly MenuDefinition[]) =>
  new Set(menus.flatMap((menu) => menu.items.map((item) => item.verb)));
const inPageVerbs = () => verbsOf(manifest.menus);

/** The verbs the desktop menu actually sends, read from the template the framework builds. */
function desktopVerbs() {
  const sent = new Set<string>();
  const template = menuTemplate(normalizeManifest(appManifest({})), {
    send: (verb) => () => {
      if (verb !== 'menu-bar-toggle') sent.add(verb);
    },
    openHostApi: () => {},
  });
  for (const menu of template) {
    assert.ok(Array.isArray(menu.submenu));
    for (const item of menu.submenu)
      if (item.click && item.label !== 'Host API') Reflect.apply(item.click, undefined, []);
  }
  return sent;
}

//: Drives the production mapping, not a copy of it -- mount() calls the same itemsFor.
const buildItems = (label: string, availability: Parameters<typeof itemsFor>[1]) =>
  itemsFor(present(manifest.menus.find((menu) => menu.label === label)), availability, () => {});

test('every command the in-page menu offers is on the desktop menu too', () => {
  for (const verb of inPageVerbs()) {
    assert.ok(desktopVerbs().has(verb), `'${verb}' is missing from main-manifest.cjs`);
  }
});

test('every command the desktop menu sends is on the in-page menu too', () => {
  for (const verb of desktopVerbs()) {
    assert.ok(inPageVerbs().has(verb), `'${verb}' is missing from renderer/manifest.js`);
  }
});

test('the two menus share labels as well as verbs', () => {
  const labels = (menus: readonly MenuDefinition[]) =>
    menus.map((menu) => [menu.label, menu.items.map((i) => i.label)]);
  assert.deepEqual(labels(manifest.menus), labels(present(appManifest({}).menus)));
});

test('every menu command is one the client handles, with its pane enabled', () => {
  // A verb neither the framework nor the app claims falls through to the host as a
  // run-state command -- so a typo becomes a rejected request rather than a visible
  // failure, and only at the moment someone clicks the item.
  const runStates = new Set(['play', 'pause', 'step', 'stop']);
  for (const verb of inPageVerbs()) {
    const pane = Object.entries(BUILTIN_COMMANDS).find(([key]) => key === verb)?.[1];
    if (Object.hasOwn(BUILTIN_COMMANDS, verb)) {
      if (pane) assert.ok(manifest.panels.includes(pane), `'${verb}' needs the ${pane} pane enabled`);
    } else {
      assert.ok(runStates.has(verb), `'${verb}' is neither a client command nor a run-state verb`);
    }
  }
});

test('the menus are not empty, so a broken parse fails loudly', () => {
  assert.equal(inPageVerbs().size, 4);
  assert.equal(desktopVerbs().size, 4);
});

test('Save As availability is shared by browser and desktop menus', () => {
  const availability = (verb: string) => (verb === 'save-as' ? { canOpen: false } : null);
  const browser = buildItems('File', availability);
  const native = present(
    menuTemplate(normalizeManifest(appManifest({})), {
      send: () => () => {},
      openHostApi: () => {},
      availability,
    }).find((menu) => menu.label === 'File'),
  ).submenu;
  assert.ok(Array.isArray(native));
  for (const items of [browser, native]) {
    assert.equal(present(items[1]).label, 'Save As…');
    assert.equal(present(items[1]).enabled, false);
  }
});

// -------------------------------------------------------------- availability

test('a menu item with no availability opinion stays runnable', () => {
  const built = buildItems('File', () => null);
  assert.equal(present(built[0]).label, 'Open Scene…');
  assert.equal(present(built[0]).enabled, undefined);
  assert.equal(typeof present(built[0]).run, 'function');
});

test('an unavailable item is disabled and says why in its label', () => {
  const built = buildItems('Viewport', (verb) =>
    verb === 'viewport' ? { canOpen: false, short: 'Waiting for host' } : null,
  );
  assert.equal(present(built[0]).enabled, false);
  assert.match(present(built[0]).label, /New Viewport/);
  assert.match(present(built[0]).label, /Waiting for host/);
  assert.equal(present(built[0]).run, undefined, 'a disabled item must not carry an action');
});

test('availability is consulted per open, not captured once', () => {
  let unavailable = false;
  const availability = (verb: string) =>
    verb === 'viewport' ? { canOpen: !unavailable, short: 'Waiting for host' } : null;
  assert.equal(present(buildItems('Viewport', availability)[0]).enabled, undefined);
  unavailable = true;
  assert.equal(present(buildItems('Viewport', availability)[0]).enabled, false);
});

test('external source viewports remain available without a simulation renderer', () => {
  const built = buildItems('Viewport', (verb) =>
    verb === 'viewport' ? { canOpen: false, short: 'No viewport renderer on this host' } : null,
  );
  assert.equal(present(built[0]).enabled, false);
  assert.equal(present(built[1]).label, 'Viewport from source…');
  assert.equal(typeof present(built[1]).run, 'function');
});
