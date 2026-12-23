// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

import test from 'node:test';
import assert from 'node:assert/strict';
import * as state from '../../dist/renderer/state.js';
import * as selection from '../../dist/renderer/selection.js';
import { mountTransformTools } from '../../dist/renderer/panes/transform-tools.js';
import { createTransformControls } from '../../dist/renderer/panes/viewport-transform.js';
import { toggleTransformSpace } from '../../dist/renderer/panes/transform-space.js';
import { closeMenu } from '../../dist/renderer/context-menu.js';

const settle = () => new Promise(resolve => setImmediate(resolve));
const near = (actual, expected) => actual.forEach((value, i) => assert.ok(Math.abs(value - expected[i]) < 1e-6, `${actual} != ${expected}`));

class Element {
  children = [];
  dataset = {};
  attributes = {};
  style = {};
  listeners = new Map();
  constructor(tag = 'div') { this.tag = tag; }
  append(...children) { children.forEach(child => { child.parent = this; this.children.push(child); }); }
  appendChild(child) { this.append(child); }
  prepend(child) { child.parent = this; this.children.unshift(child); }
  replaceChildren(...children) { this.children = children; }
  setAttribute(name, value) { this.attributes[name] = value; }
  addEventListener(name, fn) { this.listeners.set(name, fn); }
  removeEventListener(name) { this.listeners.delete(name); }
  setPointerCapture() {}
  focus() {}
  remove() { if (this.parent) this.parent.children = this.parent.children.filter(child => child !== this); }
  querySelectorAll() { return this.children.flatMap(child => [ ...(child.tag === 'button' ? [child] : []), ...child.querySelectorAll() ]); }
  querySelector() { return this.querySelectorAll()[0]; }
  closest(selector) {
    if (selector === '[data-axis]') return this.dataset.axis === undefined ? null : this;
    if (selector === '.viewport-pane, .transform-tools') return this;
    return null;
  }
  getBoundingClientRect() { return { left: 0, top: 0, width: 640, height: 480 }; }
  fire(name, fields = {}) {
    this.listeners.get(name)?.({ target: this, button: 0, pointerId: 1,
      preventDefault() {}, stopPropagation() {}, stopImmediatePropagation() {}, ...fields });
  }
}

function documentFor(t) {
  const previous = globalThis.document, previousWindow = globalThis.window;
  const doc = new Element();
  doc.cleanup = [];
  doc.createElement = tag => new Element(tag);
  doc.createElementNS = (_, tag) => new Element(tag);
  doc.body = new Element();
  doc.elementFromPoint = () => doc.body;
  globalThis.document = doc;
  globalThis.window = Object.assign(new Element(), { innerWidth: 800, innerHeight: 600 });
  state.set('transformTool', 'Selection');
  state.set('transformSpaces', { Move: 'Local', Rotate: 'Local' });
  state.set('navigating', null);
  t.after(() => {
    doc.cleanup.forEach(fn => fn()); closeMenu();
    globalThis.document = previous; globalThis.window = previousWindow;
  });
  return doc;
}

test('toolbar toggles separate Move/Rotate spaces and protects Scale, typing and navigation', t => {
  const doc = documentFor(t);
  const container = new Element();
  container.ownerDocument = doc;
  doc.cleanup.push(mountTransformTools(container));
  const panel = container.children[0];
  state.set('sim', { run_state: 'stopped' });
  const [select, move, rotate, scale] = panel.children;
  const badge = button => button.children[0].children[1].textContent;
  assert.equal(panel.children.length, 4);
  assert.equal(badge(move), 'L');
  assert.equal(badge(rotate), 'L');
  assert.equal(move.attributes['aria-haspopup'], 'menu');
  assert.equal(rotate.attributes['aria-haspopup'], 'menu');
  assert.equal(scale.attributes['aria-haspopup'], undefined);
  move.fire('click');
  assert.equal(move.dataset.transformSpace, 'Local');
  doc.fire('keydown', { key: 'w' });
  assert.equal(badge(move), 'W');
  rotate.fire('click');
  assert.equal(badge(rotate), 'L');
  doc.fire('keydown', { key: 'e' });
  assert.equal(badge(rotate), 'W');
  move.fire('click');
  assert.equal(badge(move), 'W');
  move.fire('click');
  assert.deepEqual(state.get('transformSpaces'), { Move: 'Local', Rotate: 'World' });
  doc.fire('keydown', { key: 'w', repeat: true });
  doc.fire('keydown', { key: 'w', ctrlKey: true });
  doc.fire('keydown', { key: 'w', target: { closest: () => ({}) } });
  state.set('navigating', 'flight');
  doc.fire('keydown', { key: 'w' });
  state.set('navigating', null);
  assert.equal(badge(move), 'L');
  scale.fire('click');
  doc.fire('keydown', { key: 'r' });
  assert.deepEqual(state.get('transformSpaces'), { Move: 'Local', Rotate: 'World' });
  select.fire('click');
  assert.equal(state.get('transformTool'), 'Selection');
});

test('space flyouts select an explicit mode and a held release does not toggle it', async t => {
  const doc = documentFor(t);
  const container = new Element();
  container.ownerDocument = doc;
  doc.cleanup.push(mountTransformTools(container));
  const panel = container.children[0];
  const [, move, rotate] = panel.children;
  move.fire('contextmenu');
  let menu = doc.body.children[0], items = menu.querySelectorAll();
  assert.equal(menu.attributes['aria-label'], 'Translate space');
  assert.equal(items[0].attributes['role'], 'menuitemradio');
  assert.equal(items[0].attributes['aria-checked'], 'true');
  assert.equal(items[1].attributes['aria-checked'], 'false');
  items[1].fire('click');
  assert.equal(doc.body.children.length, 0);
  assert.deepEqual(state.get('transformSpaces'), { Move: 'World', Rotate: 'Local' });
  assert.equal(state.get('transformTool'), 'Move');
  move.fire('pointerdown');
  await new Promise(resolve => setTimeout(resolve, 320));
  move.fire('pointerup');
  move.fire('click', { detail: 1 });
  assert.equal(state.get('transformSpaces').Move, 'World');
  assert.equal(doc.body.children.length, 1);
  closeMenu();
  rotate.fire('keydown', { key: 'ArrowRight' });
  menu = doc.body.children[0];
  assert.equal(menu.attributes['aria-label'], 'Rotate space');
  menu.querySelectorAll()[0].fire('click');
  assert.equal(state.get('transformTool'), 'Rotate');
  assert.equal(state.get('transformSpaces').Rotate, 'Local');
});

async function gizmoFor(t, mode, space, live = false, paths = ['/Cube']) {
  const doc = documentFor(t);
  state.set('transformTool', mode);
  state.set('transformSpaces', { Move: space, Rotate: space });
  selection.set(paths);
  const element = new Element();
  const calls = [];
  const s = Math.SQRT1_2;
  const capture = { generation: '1', capture_id: '1',
    transforms: { '/Cube': [0,2,0,0, -3,0,0,0, 0,0,4,0, 0,0,0,1] },
    camera: { width: 640, height: 480,
      view: [[1,0,0,0],[0,1,0,0],[0,0,1,-10],[0,0,0,1]],
      projection: [[2,0,0,0],[0,8/3,0,0],[0,0,-1.002,-0.2002],[0,0,-1,0]] } };
  const controls = createTransformControls(element, 0, () => ({ capture }), {
    editing: async targets => ({ generation: 1, transform: !live, live, authoring: !live, reason: '', world_matrix: null,
      pivot_key: targets.length > 1 ? 'selection:test' : targets[0], paths: [...targets], roots: [...targets] }),
    manipulate: async command => {
      calls.push(command);
      return { position: [0,0,0], orientation: [0,0,s,s] };
    },
  });
  capture.transforms['selection:test'] = [0,1,0,0, -1,0,0,0, 0,0,1,0, 0,0,0,1];
  doc.cleanup.push(() => { controls.dispose(); selection.clear(); });
  await settle();
  const svg = element.children[0].children[0];
  const handle = (axis, kind = 'axis') => svg.children.find(node => node.dataset.axis === String(axis) && node.dataset.kind === kind);
  const drag = async (axis, start, end, kind = 'axis') => {
    const target = handle(axis, kind);
    assert.ok(target, `missing ${mode} ${axis} ${kind} handle`);
    svg.fire('pointerdown', { target, clientX: start[0], clientY: start[1] });
    await settle();
    svg.fire('pointermove', { clientX: end[0], clientY: end[1] });
    await settle();
  };
  return { calls, svg, drag, capture };
}

for (const live of [false, true]) {
  test(`a ${live ? 'live' : 'stopped'} translation repaints between displayed captures`, async t => {
    const { svg, drag, capture } = await gizmoFor(t, 'Move', 'World', live, ['/A', '/B']);
    const tip = () => svg.children.find(node => node.dataset.axis === '0' && node.dataset.kind === 'axis')
      .attributes.d.match(/^M ([^,]+),([^ ]+)/).slice(1).map(Number);
    await drag(0, [320,240], [384,240]);
    near(tip(), [469,240]);
    svg.fire('pointermove', { clientX: 416, clientY: 240 });
    near(tip(), [501,240]);
    assert.equal(capture.capture_id, '1');
    svg.fire('pointerup');
    await settle();
  });

  test(`a ${live ? 'live' : 'stopped'} group drag uses the shared pivot and one gesture for all members`, async t => {
    const paths = ['/A', '/B'];
    const { calls, svg, drag } = await gizmoFor(t, 'Move', 'Local', live, paths);
    await drag(0, [320,240], [320,176]);
    const update = calls.find(call => call.action === 'update');
    assert.deepEqual(update.paths, paths);
    assert.equal(update.space, 'Local');
    assert.equal(update.authoring, !live);
    near(update.position, [0,1,0]);
    svg.fire('pointerup');
    await settle();
    assert.equal(calls.at(-1).action, 'end');
    assert.deepEqual(calls.at(-1).paths, paths);
    assert.equal(new Set(calls.map(call => call.gesture)).size, 1);
  });
}

test('changing a group selection cancels the entire gesture', async t => {
  const { calls, drag } = await gizmoFor(t, 'Move', 'World', false, ['/A', '/B']);
  await drag(0, [320,240], [384,240]);
  selection.clear();
  await settle();
  assert.equal(calls.at(-1).action, 'cancel');
  assert.deepEqual(calls.at(-1).paths, ['/A', '/B']);
});

test('a completed drag releases the first object before manipulating another selection', async t => {
  const { calls, svg, drag, capture } = await gizmoFor(t, 'Move', 'Local');
  await drag(0, [320,240], [320,176]);
  svg.fire('pointerup');
  await settle();
  assert.equal(calls.at(-1).action, 'end');
  capture.transforms['/Ground'] = [...capture.transforms['/Cube']];
  selection.set(['/Ground']);
  await settle();
  await drag(0, [320,240], [320,176]);
  svg.fire('pointerup');
  await settle();
  const begins = calls.filter(call => call.action === 'begin');
  assert.deepEqual(begins.map(call => call.paths), [['/Cube'], ['/Ground']]);
  assert.notEqual(begins[0].gesture, begins[1].gesture);
  assert.deepEqual(calls.filter(call => call.action === 'update').map(call => call.paths), [['/Cube'], ['/Ground']]);
  assert.equal(calls.at(-1).action, 'end');
  assert.deepEqual(calls.at(-1).paths, ['/Ground']);
});

for (const live of [false, true]) for (const space of ['World', 'Local']) {
  test(`${live ? 'live' : 'authored'} ${space} X drag sends the displayed axis to the host`, async t => {
    const { calls, svg, drag } = await gizmoFor(t, 'Move', space, live);
    assert.equal(svg.dataset.transformSpace, space);
    const arrow = svg.children.find(node => node.dataset.axis === '0' && node.dataset.kind === 'axis');
    const tip = arrow.attributes.d.match(/^M ([^,]+),([^ ]+)/).slice(1).map(Number);
    near(tip, space === 'Local' ? [320,155] : [405,240]);
    await drag(0, [320,240], space === 'Local' ? [320,176] : [384,240]);
    const update = calls.find(call => call.action === 'update');
    assert.ok(update);
    near(update.position, space === 'Local' ? [0,1,0] : [1,0,0]);
    assert.equal(update.authoring, !live);
    svg.fire('pointerup');
    await settle();
    assert.equal(calls.at(-1).action, 'end');
  });
}

test('local plane drag stays in its plane and changing space cancels the gesture', async t => {
  const { calls, svg, drag } = await gizmoFor(t, 'Move', 'Local');
  await drag(2, [320,240], [352,208], 'plane');
  near(calls.find(call => call.action === 'update').position, [0.5,0.5,0]);
  toggleTransformSpace('Move');
  await settle();
  assert.equal(calls.at(-1).action, 'cancel');
  assert.equal(svg.dataset.transformSpace, 'World');
});

test('local rotation sends a world quaternion around the selected local axis', async t => {
  const { calls, svg, drag } = await gizmoFor(t, 'Rotate', 'Local');
  await drag(2, [320,176], [256,240]);
  near(calls.find(call => call.action === 'update').orientation, [0,0,1,0]);
  const radius = svg.children.find(node => 'data-rotation-radius' in node.attributes);
  assert.equal(radius.attributes['stroke-dasharray'], '2 5');
  const tip = radius.attributes.d.split(' L ')[1].split(',').map(Number);
  near(tip, [235,240]);
  assert.equal(svg.children.find(node => 'data-rotation-angle' in node.attributes).textContent, '90.0°');
  svg.fire('pointermove', { clientX: 320, clientY: 304, shiftKey: true });
  assert.equal(svg.children.find(node => 'data-rotation-angle' in node.attributes).textContent, '99.0°');
  svg.fire('pointerup');
  await settle();
  assert.equal(svg.children.some(node => 'data-rotation-radius' in node.attributes), false);
});

test('repeated capability probes stay quiet and recover without clearing failed gestures', async t => {
  const doc = documentFor(t);
  state.set('sim', null);
  state.clearError();
  selection.set(['/Cube']);
  const timers = new Map();
  t.mock.method(globalThis, 'setInterval', (callback, delay) => { timers.set(delay, callback); return 0; });
  let reads = 0;
  const controls = createTransformControls(new Element(), 0, () => null, {
    editing: async () => {
      if (++reads < 3) throw new Error('Editing unavailable');
      return { generation: 1, transform: false, live: false, authoring: false, reason: 'Read only' };
    },
    manipulate: async () => assert.fail('no gesture was requested'),
  });
  doc.cleanup.push(() => { controls.dispose(); selection.clear(); state.clearError(); });
  await settle();
  assert.equal(state.get('error'), null);
  timers.get(500)();
  await settle();
  assert.equal(state.get('error'), null);
  state.report('manipulation', 'Gesture refused');
  timers.get(500)();
  await settle();
  assert.equal(reads, 3);
  assert.equal(state.get('error').message, 'Gesture refused');
});
