// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import test from 'node:test';
import assert from 'node:assert/strict';
import { createPanelRegistry } from '../../dist/renderer/panel-registry.js';

function documentFixture() {
  const createElement = () => ({
    setAttribute() {}, dataset: {}, children: [], isConnected: false,
    append(child) { this.children.push(child); child.isConnected = this.isConnected; },
    remove() { this.isConnected = false; },
  });
  const body = createElement(); body.isConnected = true;
  return { createElement, body };
}

test('retained singleton panels park, remount once, and release subscriptions on disposal', () => {
  const document = documentFixture();
  let mounts = 0, aborts = 0, cleanups = 0, visible;
  const registry = createPanelRegistry([{
    id: 'properties', title: 'Properties', singleton: true, retain: true,
    mount(element, services) {
      mounts++;
      visible = services.isVisible;
      services.signal.addEventListener('abort', () => aborts++);
      return () => cleanups++;
    },
  }], { document });
  assert.equal(registry.has('properties@another'), false);
  const element = registry.mount('properties');
  registry.setVisible(['properties']);
  assert.equal(visible(), true);
  registry.setVisible([]);
  registry.reconcile([]);
  assert.equal(visible(), false);
  assert.equal(aborts, 0);
  assert.equal(registry.mount('properties'), element);
  assert.equal(mounts, 1);
  registry.dispose();
  registry.dispose();
  assert.equal(aborts, 1);
  assert.equal(cleanups, 1);
});

test('managed viewport providers share lookup, visibility, closing, and shutdown', () => {
  const registry = createPanelRegistry([], { document: documentFixture() });
  const element = {};
  const visibility = [];
  let closed = 0;
  registry.registerManaged('viewport:0', {
    element: () => element, title: () => 'Camera', closable: () => true,
    setVisible: value => visibility.push(value), close: () => closed++,
  });
  assert.equal(registry.mount('viewport:0'), element);
  assert.equal(registry.title('viewport:0'), 'Camera');
  assert.equal(registry.closable('viewport:0'), true);
  registry.setVisible(['viewport:0']);
  assert.deepEqual(visibility, [], 'newly active viewport is not activated twice');
  registry.setVisible([]);
  registry.reconcile([]);
  assert.deepEqual(visibility, [false]);
  assert.equal(closed, 0, 'leaving a workspace hides rather than destroys a viewport');
  registry.requestClose('viewport:0');
  registry.unregisterManaged('viewport:0');
  registry.dispose();
  assert.equal(closed, 1);
});

 test('failed mounts leave a closable error panel and abort subscriptions', () => {
  let aborted = false;
  const registry = createPanelRegistry([{ id: 'broken', title: 'Broken', mount(element, { signal }) {
    signal.addEventListener('abort', () => { aborted = true; });
    throw new Error('plugin failure');
  } }], { document: documentFixture() });
  assert.match(registry.mount('broken').textContent, /plugin failure/);
  assert.equal(aborted, true);
  assert.equal(registry.closable('broken'), true);
  registry.close('broken');
  assert.equal(registry.element('broken'), null);
});

for (const placement of ['left', 'right', 'top', 'bottom']) {
  test(`${placement} panels share lifecycle and survive workspace switches`, () => {
    const document = documentFixture();
    const region = document.createElement('div');
    let visible, signal, cleanups = 0;
    const registry = createPanelRegistry([{
      id: 'tools', title: 'Tools', placement,
      mount(element, services) {
        visible = services.isVisible;
        signal = services.signal;
        return () => cleanups++;
      },
    }], { document });
    registry.mountRegions({ querySelector(selector) {
      assert.equal(selector, `[data-panel-region="${placement}"]`);
      return region;
    } });
    assert.equal(region.hidden, false);
    assert.equal(region.children[0], registry.element('tools'));
    assert.deepEqual(registry.dockIds, []);
    assert.equal(registry.dockable('tools'), false);
    assert.equal(registry.has('tools@duplicate'), false);
    registry.setVisible([]);
    registry.reconcile([]);
    assert.equal(visible(), true);
    assert.equal(signal.aborted, false);
    registry.dispose();
    assert.equal(signal.aborted, true);
    assert.equal(cleanups, 1);
  });
}
