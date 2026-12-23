// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

import assert from 'node:assert/strict';
import { test } from 'node:test';
import { closeMenu } from '../../dist/renderer/context-menu.js';
import { mount } from '../../dist/renderer/panes/statusbar.js';
import * as state from '../../dist/renderer/state.js';

class Element {
  children = [];
  attributes = {};
  style = {};
  listeners = new Map();
  constructor(tag = '') { this.tag = tag; }
  appendChild(child) { child.parent = this; this.children.push(child); }
  remove() { this.parent.children = this.parent.children.filter((child) => child !== this); }
  contains(child) { return child === this || this.children.some((node) => node.contains(child)); }
  setAttribute(name, value) { this.attributes[name] = value; }
  removeAttribute(name) { delete this.attributes[name]; }
  toggleAttribute(name, enabled) { if (enabled) this.setAttribute(name, ''); else this.removeAttribute(name); }
  getBoundingClientRect() { return { left: 300, top: 572, width: 120, height: 90 }; }
  querySelectorAll() { return this.children.flatMap((child) => child.children).filter((child) => child.tag === 'button'); }
  querySelector() { return this.querySelectorAll()[0]; }
  focus() {}
  addEventListener(type, listener) { this.listeners.set(type, listener); }
  removeEventListener(type) { this.listeners.delete(type); }
  emit(type, event) { this.listeners.get(type)?.(event); }
}

test('the transport chip of a view with a WebRTC offer opens its presentation menu above the status bar', (t) => {
  const previous = { document: globalThis.document, window: globalThis.window };
  const document = Object.assign(new Element(), { body: new Element(), createElement: (tag) => new Element(tag),
    elementFromPoint: () => null });
  Object.assign(globalThis, { document, window: Object.assign(new Element(), { innerWidth: 800, innerHeight: 600 }) });
  t.mock.method(globalThis, 'setInterval', () => 0);
  t.after(() => {
    closeMenu();
    state.set('presentationChoices', {});
    state.set('viewportTransports', {});
    Object.assign(globalThis, previous);
  });
  const nodes = new Map();
  mount({ getElementById: (id) => nodes.get(id) ?? nodes.set(id, new Element()).get(id) });
  const chip = nodes.get('transport-chip');
  state.set('viewportTransports', { 0: { method: 'framed-images', encoding: 'jpeg', imageCodec: 'jpeg' } });
  assert.equal(chip.attributes.disabled, undefined);
  assert.equal(chip.attributes['aria-disabled'], 'true');
  chip.emit('click');
  assert.deepEqual([chip.attributes['aria-haspopup'], document.body.children.length], [undefined, 0], 'no offer, no menu');
  state.setViewportTransport(0, { method: 'shared_gpu', encoding: 'rgba' });
  state.setViewportTransport(0, { method: 'shared_gpu', encoding: 'rgba', webrtcOffered: true });
  assert.equal(chip.attributes['aria-disabled'], 'false');
  assert.equal(chip.attributes['aria-haspopup'], 'menu', 'an offer enables the menu before an image arrives');
  chip.emit('click');
  assert.deepEqual(document.body.children[0].querySelectorAll().map((item) => item.textContent), ['Auto', 'WebRTC', 'Images']);
  closeMenu();
  state.setViewportTransport(0, { method: 'shared_gpu', encoding: 'rgba', webrtcOffered: true, imageCodec: 'jpeg' });
  assert.equal(chip.attributes['aria-haspopup'], 'menu');
  chip.emit('click');
  const [menu] = document.body.children;
  assert.equal(menu.attributes['aria-label'], 'Viewport presentation preference');
  assert.equal(menu.style.top, '482px', 'the menu flips above the chip');
  const items = menu.querySelectorAll();
  assert.deepEqual(items.map((item) => [item.textContent, item.attributes.role, item.attributes['aria-checked']]),
    [['Auto', 'menuitemradio', 'true'], ['WebRTC', 'menuitemradio', 'false'], ['JPEG', 'menuitemradio', 'false']]);
  items[2].emit('click');
  assert.deepEqual(state.get('presentationChoices'), { 0: { method: 'images', request: 1 } });
  assert.equal(document.body.children.length, 0);
  state.setPresentationChoice(0, 'webrtc');
  state.setViewportTransport(0, { method: 'framed-images', encoding: 'png', webrtcOffered: true, imageCodec: 'png' });
  chip.emit('click');
  const retry = document.body.children[0].querySelectorAll()[1];
  assert.equal(retry.attributes['aria-checked'], 'true', 'the radio keeps WebRTC preference during image fallback');
  retry.emit('click');
  assert.deepEqual(state.get('presentationChoices'), { 0: { method: 'webrtc', request: 3 } }, 'reselecting requests a retry');
});
