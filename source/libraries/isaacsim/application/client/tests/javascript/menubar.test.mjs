// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import assert from 'node:assert/strict';
import test from 'node:test';
import { createDesktopMenuBar } from '../../dist/renderer/panes/menubar.js';
import { closeMenu, openContextMenu } from '../../dist/renderer/context-menu.js';
import * as storage from '../../dist/renderer/storage.js';
import * as state from '../../dist/renderer/state.js';

// The production menu builds and listens on these nodes; no browser or DISPLAY is needed.
class Node {
  children = [];
  listeners = new Map();
  attributes = new Map();
  style = {};
  hidden = false;
  disabled = false;
  parent = null;
  constructor(tagName, document) { this.tagName = tagName; this.document = document; }
  appendChild(child) { this.children.push(child); child.parent = this; }
  remove() {
    if (this.parent) this.parent.children = this.parent.children.filter(child => child !== this);
    this.parent = null;
  }
  contains(node) { return this === node || this.children.some(child => child.contains(node)); }
  get isConnected() { return this.document.body.contains(this); }
  setAttribute(name, value) { this.attributes.set(name, value); }
  getAttribute(name) { return this.attributes.get(name); }
  getBoundingClientRect() { return { left: 10, bottom: 30, width: 120, height: 100 }; }
  querySelectorAll(selector) {
    const descendants = this.children.flatMap(child => [child, ...child.querySelectorAll('*')]);
    if (selector === '*') return descendants;
    if (selector === 'button') return descendants.filter(child => child.tagName === 'button');
    if (selector === 'button:not([disabled])') return descendants.filter(child => child.tagName === 'button' && !child.disabled);
    if (selector === '.context-menu') return descendants.filter(child => child.className === 'context-menu');
    throw new Error(`Unexpected selector: ${selector}`);
  }
  querySelector(selector) { return this.querySelectorAll(selector)[0] ?? null; }
  focus() { this.document.activeElement = this; }
  addEventListener(type, listener) {
    if (!this.listeners.has(type)) this.listeners.set(type, new Set());
    this.listeners.get(type).add(listener);
  }
  removeEventListener(type, listener) { this.listeners.get(type)?.delete(listener); }
  emit(type, fields = {}) {
    const event = { target: this, preventDefault() { this.prevented = true; }, stopPropagation() { this.stopped = true; }, ...fields };
    for (const listener of [...(this.listeners.get(type) ?? [])]) listener(event);
    return event;
  }
}

const menus = [{ label: 'File', items: [
  { type: 'normal', id: '0:0', label: 'Open', enabled: true, shortcutLabel: 'Ctrl+O' },
  { type: 'normal', id: '0:1', label: 'Save', enabled: false },
] }, { label: 'View', items: [{ type: 'normal', id: '1:0', label: 'Zoom In', enabled: true }] }];
const flush = async () => { for (let i = 0; i < 8; i++) await Promise.resolve(); };

function setup(t, { stored = new Map(), bridge = {} } = {}) {
  const previous = Object.fromEntries(['document', 'window', 'localStorage'].map(key => [key, Object.getOwnPropertyDescriptor(globalThis, key)]));
  const document = new Node('document');
  document.document = document;
  document.body = new Node('body', document);
  document.createElement = tag => new Node(tag, document);
  const bar = document.createElement('nav');
  bar.hidden = true;
  document.body.appendChild(bar);
  document.getElementById = id => id === 'menubar' ? bar : null;
  document.elementFromPoint = () => bar;
  const window = new Node('window', document);
  Object.assign(window, { innerWidth: 800, innerHeight: 600 });
  for (const [key, value] of Object.entries({ document, window, localStorage: {
    getItem: key => stored.get(key) ?? null,
    setItem: (key, value) => stored.set(key, value),
  } })) Object.defineProperty(globalThis, key, { configurable: true, value, writable: true });
  storage.setNamespace('menubar-test');
  state.set('error', null);
  const commands = [];
  const host = { menus: async () => menus, runMenuCommand: async id => { commands.push(id); }, ...bridge };
  const controller = createDesktopMenuBar(host);
  t.after(() => {
    closeMenu();
    for (const [key, descriptor] of Object.entries(previous)) {
      if (descriptor) Object.defineProperty(globalThis, key, descriptor);
      else delete globalThis[key];
    }
    storage.setNamespace('app');
    state.set('error', null);
  });
  return { document, bar, stored, host, controller, commands,
    popup: () => document.body.querySelector('.context-menu'),
    key: key => document.emit('keydown', { key, target: document.activeElement }),
  };
}

test('Escape cancels a slow menu reply before any dropdown can open', async t => {
  let resolve;
  const pending = new Promise(done => { resolve = done; });
  const f = setup(t, { bridge: { menus: () => pending } });
  f.controller.mount(menus);
  f.bar.children[0].emit('click');
  await flush();
  const escape = f.key('Escape');
  assert.equal(escape.stopped, true);
  assert.equal(f.document.activeElement, f.bar.children[0]);
  resolve(menus);
  await flush();
  assert.equal(f.popup(), null);
  assert.equal(f.bar.children[0].getAttribute('aria-expanded'), 'false');
});

test('dropdowns use current availability and report failed commands', async t => {
  const f = setup(t, { bridge: { runMenuCommand: async () => { throw new Error('Command failed'); } } });
  f.controller.mount(menus);
  const file = f.bar.children[0];
  file.emit('click');
  await flush();
  const items = f.popup().querySelectorAll('button');
  assert.equal(items[0].textContent, 'Open (Ctrl+O)');
  assert.equal(items[1].disabled, true);
  assert.equal(file.getAttribute('aria-expanded'), 'true');
  items[0].emit('click');
  await flush();
  assert.deepEqual(state.get('error'), { source: 'menu', message: 'menu: Command failed' });
  assert.equal(file.getAttribute('aria-expanded'), 'false');
  assert.equal(f.popup(), null);
});

test('hidden preference is applied before mount and focus restores keyboard access', t => {
  const stored = new Map([['menubar-test.menubar', JSON.stringify({ hidden: true })]]);
  const f = setup(t, { stored });
  assert.equal(f.bar.hidden, true);
  f.controller.mount(menus);
  assert.equal(f.bar.hidden, true);
  assert.notEqual(storage.MENUBAR_KEY, storage.DOCK_KEY);
  f.controller.focus();
  assert.equal(f.bar.hidden, false);
  assert.equal(f.document.activeElement, f.bar.children[0]);
  assert.deepEqual(JSON.parse(stored.get(storage.MENUBAR_KEY)), { hidden: false });
  f.controller.toggle();
  assert.equal(f.bar.hidden, true);
  assert.deepEqual(JSON.parse(stored.get(storage.MENUBAR_KEY)), { hidden: true });
});

test('a startup toggle request survives until the menus mount', t => {
  const f = setup(t);
  f.controller.toggle();
  f.controller.mount(menus);
  assert.equal(f.bar.hidden, true);
});

test('a startup focus request survives until the menus mount', t => {
  const f = setup(t);
  f.controller.focus();
  f.controller.mount(menus);
  assert.equal(f.bar.hidden, false);
  assert.equal(f.document.activeElement, f.bar.children[0]);
});

test('arrow navigation and Escape keep focus and expanded state in sync', async t => {
  const f = setup(t);
  f.controller.mount(menus);
  f.controller.focus();
  f.key('ArrowDown');
  await flush();
  assert.equal(f.bar.children[0].getAttribute('aria-expanded'), 'true');
  f.key('ArrowRight');
  await flush();
  assert.equal(f.bar.children[0].getAttribute('aria-expanded'), 'false');
  assert.equal(f.bar.children[1].getAttribute('aria-expanded'), 'true');
  assert.equal(f.document.activeElement.textContent, 'Zoom In');
  f.key('Escape');
  assert.equal(f.popup(), null);
  assert.equal(f.document.activeElement, f.bar.children[1]);
  assert.equal(f.bar.children[1].getAttribute('aria-expanded'), 'false');
  f.key('Home');
  assert.equal(f.document.activeElement, f.bar.children[0]);
});

test('hiding the bar cancels a pending dropdown even if it is immediately restored', async t => {
  let resolve;
  const pending = new Promise(done => { resolve = done; });
  const f = setup(t, { bridge: { menus: () => pending } });
  f.controller.mount(menus);
  f.bar.children[0].emit('click');
  await flush();
  f.controller.toggle();
  f.controller.toggle();
  resolve(menus);
  await flush();
  assert.equal(f.bar.hidden, false);
  assert.equal(f.popup(), null);
});

test('Escape for another pane context menu retains its own dismissal handler', t => {
  const f = setup(t);
  f.controller.mount(menus);
  const popup = openContextMenu({ x: 20, y: 20, items: [{ label: 'Pane command' }] });
  const escape = f.key('Escape');
  assert.equal(escape.stopped, true);
  assert.equal(f.document.body.contains(popup), false);
  assert.equal(f.bar.children[0].getAttribute('aria-expanded'), 'false');
});
