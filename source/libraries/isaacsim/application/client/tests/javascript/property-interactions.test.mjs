// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import test from 'node:test';
import assert from 'node:assert/strict';
import * as api from '../../dist/renderer/api.js';
import * as selection from '../../dist/renderer/selection.js';
import * as state from '../../dist/renderer/state.js';
import { mount } from '../../dist/renderer/panes/property.js';
import { attribute, connection, primMetadata, simulation, simulations } from '../helpers/host-fixtures.ts';

const settle = () => new Promise((resolve) => setImmediate(resolve));

class Element {
  listeners = new Map();
  children = [];
  dataset = {};
  textContent = '';
  captured = new Set();
  classes = new Set();
  classList = { add: (name) => this.classes.add(name), remove: (name) => this.classes.delete(name) };
  constructor(tag = 'div') {
    this.tag = tag;
  }
  addEventListener(name, listener) {
    if (!this.listeners.has(name)) this.listeners.set(name, new Set());
    this.listeners.get(name).add(listener);
  }
  removeEventListener(name, listener) {
    this.listeners.get(name)?.delete(listener);
  }
  fire(name, fields = {}) {
    for (const listener of [...(this.listeners.get(name) || [])])
      listener({ target: this, button: 0, pointerId: 1, clientX: 0, preventDefault() {}, ...fields });
  }
  appendChild(child) {
    this.children.push(child);
  }
  querySelector(selector) {
    return selector === 'input' ? this.children.find((child) => child.tag === 'input') : null;
  }
  querySelectorAll() {
    return [];
  }
  closest(selector) {
    if (selector.startsWith('.attr.editable')) return this.attr || null;
    if (selector.includes('select.attr-choice') && this.tag === 'select') return this;
    if (selector === '[data-lane]') return this.dataset.lane === undefined ? null : this;
    return null;
  }
  setPointerCapture(id) {
    this.captured.add(id);
  }
  hasPointerCapture(id) {
    return this.captured.has(id);
  }
  releasePointerCapture(id) {
    this.captured.delete(id);
    this.fire('lostpointercapture');
  }
  focus() {}
  select() {}
}

async function harness(
  t,
  malformed = false,
  { withSignal = true, propertyOverrides = {}, isVisible = () => false, omitted = false, extra = [] } = {},
) {
  const body = new Element(),
    win = new Element();
  const document = { createElement: (tag) => new Element(tag), defaultView: win };
  body.ownerDocument = document;
  const signal = new AbortController();
  const vector = attribute({
    name: 'position',
    type_name: 'float3',
    lanes: 3,
    value: [1, 2, 3],
    kind: 'packed_float3',
  });
  const bad = attribute({ name: 'broken', value: { elided: true, length: 'invalid' }, is_array: true });
  const writes = [];
  api.configure('http://properties.test');
  t.mock.method(globalThis, 'fetch', async (url, options) => {
    if (url.endsWith('/connect')) return Response.json(connection());
    if (new URL(url).pathname === '/simulations') return Response.json(simulations('one'));
    if (new URL(url).pathname === '/state') return Response.json(simulation());
    // An omitted value is one the timed read leaves out, as it does unpublished engine data.
    if (url.endsWith(':read') && omitted) return Response.json({ read_watermark_ns: 1, result_sets: [] });
    if (url.endsWith(':read'))
      return Response.json({
        read_watermark_ns: 1,
        result_sets: [
          {
            simulation_time_ns: 1,
            attributes: ['usd-path', 'position', 'broken'],
            columns: [
              { packed_string: { values: ['/Cube'] } },
              { packed_float3: { values: [[1, 2, 3]] } },
              { packed_string: { values: [bad.value] } },
            ],
          },
        ],
      });
    if (new URL(url).pathname.endsWith(':write')) {
      writes.push({ ...JSON.parse(options.body), component: Number(new URL(url).searchParams.get('component')) });
      return Response.json({});
    }
    return Response.json(
      primMetadata({ paths: ['/Cube'], attributes: [...(malformed ? [vector, bad] : [vector]), ...extra] }),
    );
  });
  t.after(() => {
    signal.abort();
    selection.clear();
    state.set('session', null);
    api.configure(null);
    state.clearError();
  });
  const { session } = await api.connect();
  state.set('session', session);
  state.set('sim', simulation());
  selection.set(['/Cube']);
  const dispose = mount(
    { getElementById: () => body },
    {
      properties: { ...api.properties, ...propertyOverrides },
      state,
      selection,
      errors: state,
      ...(withSignal ? { signal: signal.signal } : {}),
      isVisible,
    },
  );
  t.after(dispose);
  await settle();
  assert.match(body.innerHTML, /data-edit-name="position"/);
  if (malformed) assert.match(body.innerHTML, /invalid value/);
  assert.doesNotMatch(body.innerHTML, /could not read/);
  const attr = new Element();
  attr.dataset = { editName: 'position', editKind: 'number', editScrub: '1' };
  const label = new Element();
  label.attr = attr;
  const cell = new Element();
  cell.attr = attr;
  cell.dataset.lane = '1';
  cell.textContent = '2';
  return { body, win, signal, attr, label, cell, writes, dispose };
}

function deferred() {
  let resolve, reject;
  const promise = new Promise((complete, fail) => {
    resolve = complete;
    reject = fail;
  });
  return { promise, resolve, reject };
}

const positionSnapshot = () =>
  primMetadata({
    paths: ['/Cube'],
    attributes: [attribute({ name: 'position', type_name: 'float3', lanes: 3, value: [1, 2, 3] })],
  });

for (const failure of [false, true]) {
  test(`a session change reloads unchanged selection and ignores a late metadata ${failure ? 'failure' : 'response'}`, async (t) => {
    const reads = [];
    let hold = false;
    const { body } = await harness(t, false, {
      propertyOverrides: {
        inspect: (_paths, { signal }) => {
          const read = { ...deferred(), signal, session: state.get('session').session_id };
          reads.push(read);
          if (!hold) read.resolve(positionSnapshot());
          return read.promise;
        },
      },
    });
    hold = true;
    state.set('sim', simulation({ run_state: 'paused' }));
    const previous = reads.at(-1);
    const selected = selection.get(),
      sim = state.get('sim');
    const count = reads.length;
    state.set('session', { session_id: 'replacement', role: 'constructor' });
    assert.equal(reads.length, count + 1, 'session alone reloads metadata');
    const current = reads.at(-1);
    assert.equal(current.session, 'replacement');
    assert.equal(previous.signal.aborted, true);
    assert.doesNotMatch(body.innerHTML, /data-edit-name="position"/, 'old host rows are removed immediately');
    assert.equal(selection.get(), selected);
    assert.equal(state.get('sim'), sim);
    current.resolve(primMetadata({ paths: ['/Cube'], attributes: [attribute({ name: 'replacement-only' })] }));
    await settle();
    const html = body.innerHTML;
    assert.match(html, /replacement-only/);
    if (failure) previous.reject(new Error('previous host failed'));
    else previous.resolve(positionSnapshot());
    await settle();
    assert.equal(body.innerHTML, html);
    assert.equal(state.get('error'), null);
    state.set('session', { session_id: 'replacement', role: 'constructor' });
    assert.equal(reads.length, count + 1, 'the same session notification does not reload');
    state.set('session', null);
    state.set('sim', simulation({ run_state: 'playing' }));
    assert.match(body.innerHTML, /not connected/);
    assert.equal(reads.length, count + 1, 'disconnect cannot read through the old service');
    assert.equal(current.signal.aborted, true);
    assert.equal(selection.get(), selected);
  });
}

for (const gesture of ['typing', 'scrubbing']) {
  for (const disconnected of [false, true]) {
    test(`${disconnected ? 'disconnect' : 'session replacement'} cancels active ${gesture}`, async (t) => {
      const { body, cell, attr, writes } = await harness(t);
      let input;
      if (gesture === 'typing') {
        body.fire('dblclick', { target: cell });
        input = cell.children[0];
        input.value = '9';
        input.fire('input');
      } else {
        body.fire('pointerdown', { target: cell });
        cell.fire('pointermove', { clientX: 40 });
      }
      state.set('session', disconnected ? null : { session_id: 'replacement', role: 'constructor' });
      input?.fire('keydown', { key: 'Enter' });
      input?.fire('blur');
      cell.fire('pointerup');
      await settle();
      assert.deepEqual(writes, []);
      assert.equal(cell.textContent, '2');
      assert.equal(attr.classes.has('scrubbing'), false);
      assert.equal(cell.hasPointerCapture(1), false);
    });
  }
}

for (const failure of [false, true]) {
  test(`a prior session's ${failure ? 'failed' : 'completed'} edit cannot reload or report into a replacement`, async (t) => {
    const pending = deferred();
    let reads = 0;
    const { body, cell } = await harness(t, false, {
      propertyOverrides: {
        inspect: async () => {
          reads++;
          return positionSnapshot();
        },
        write: () => pending.promise,
      },
    });
    body.fire('dblclick', { target: cell });
    const input = cell.children[0];
    input.value = '9';
    input.fire('input');
    input.fire('keydown', { key: 'Enter' });
    // Reusing the original ID must not make an old operation current again.
    state.set('session', { session_id: 'replacement', role: 'constructor' });
    state.set('session', { session_id: 'test', role: 'constructor' });
    await settle();
    const currentReads = reads,
      html = body.innerHTML;
    state.report('property', 'new connection error');
    const currentError = state.get('error');
    if (failure) pending.reject(new Error('old connection error'));
    else pending.resolve({});
    await settle();
    assert.equal(reads, currentReads);
    assert.equal(body.innerHTML, html);
    assert.equal(state.get('error'), currentError);
  });
}

test('a prim read that failed while the scene reset is retried once the reset finishes', async (t) => {
  let failing = false;
  const { body } = await harness(t, false, {
    propertyOverrides: {
      inspect: async () => {
        if (failing) throw new Error('Transform publication failed; reset required');
        return positionSnapshot();
      },
    },
  });
  failing = true;
  const failed = simulation({ run_state: 'paused', failure: 'Transform publication failed; reset required' });
  state.set('sim', failed);
  await settle();
  assert.match(state.get('error').message, /^prim: /);
  // Stop: a new generation opens while the failure is still set, then loading ends and it clears.
  state.set('sim', { ...failed, generation: 1, run_state: 'stopped', scene: { ...failed.scene, loading: true } });
  await settle();
  failing = false;
  state.set('sim', simulation({ generation: 1 }));
  await settle();
  assert.equal(state.get('error'), null);
  assert.match(body.innerHTML, /data-edit-name="position"/);
});

test('a session change starts live inspection without waiting for the previous host', async (t) => {
  let poll;
  const samples = [];
  t.mock.method(globalThis, 'setInterval', (callback) => {
    poll = callback;
    return callback;
  });
  t.mock.method(globalThis, 'clearInterval', () => {});
  const { body } = await harness(t, false, {
    isVisible: () => true,
    propertyOverrides: {
      inspect: async () => positionSnapshot(),
      inspectLive: (_paths, _names, _generation, _refresh, { signal }) => {
        const sample = { ...deferred(), signal };
        samples.push(sample);
        return sample.promise;
      },
    },
  });
  body.isConnected = true;
  body.getClientRects = () => [{}];
  state.set('sim', simulation({ run_state: 'playing' }));
  await settle();
  poll();
  assert.equal(samples.length, 1);
  state.set('session', { session_id: 'replacement', role: 'constructor' });
  await settle();
  assert.equal(samples[0].signal.aborted, true);
  poll();
  assert.equal(samples.length, 2, 'new session does not wait for the previous live request');
  samples[0].resolve({ state: 'error', message: 'previous host failed' });
  await settle();
  assert.equal(state.get('error'), null);
  poll();
  assert.equal(samples.length, 2, 'previous completion cannot release the new in-flight guard');
  samples[1].resolve({ state: 'pending' });
  await settle();
  poll();
  assert.equal(samples.length, 3);
  samples[2].resolve({ state: 'pending' });
});

for (const gesture of ['typing', 'scrubbing']) {
  test(`disposing without an external signal cancels ${gesture} and removes panel listeners`, async (t) => {
    const { body, win, cell, attr, writes, dispose } = await harness(t, false, { withSignal: false });
    let input;
    if (gesture === 'typing') {
      body.fire('dblclick', { target: cell });
      input = cell.children[0];
      input.value = '9';
      input.fire('input');
    } else {
      body.fire('pointerdown', { target: cell });
      cell.fire('pointermove', { clientX: 40 });
    }
    dispose();
    dispose();
    input?.fire('blur');
    cell.fire('pointerup');
    body.fire('dblclick', { target: cell });
    await settle();
    assert.deepEqual(writes, []);
    assert.equal(cell.textContent, '2');
    assert.equal(attr.classes.has('scrubbing'), false);
    assert.equal(cell.hasPointerCapture(1), false);
    for (const element of [body, cell, win, ...(input ? [input] : [])]) {
      for (const listeners of element.listeners.values()) assert.equal(listeners.size, 0);
    }
  });
}

test('a pre-aborted property panel does not access its DOM or services', () => {
  const signal = AbortSignal.abort();
  const forbidden = new Proxy({}, { get: () => assert.fail('A cancelled panel must not start work') });
  const dispose = mount(forbidden, {
    properties: forbidden,
    state: forbidden,
    selection: forbidden,
    errors: forbidden,
    signal,
  });
  dispose();
  dispose();
});

for (const source of ['session', 'capabilities', 'sim', 'selection']) {
  test(`synchronous abort during the initial ${source} subscription releases all property resources`, async (t) => {
    const body = new Element();
    body.ownerDocument = { defaultView: null };
    body.innerHTML = 'before';
    const lifetime = new AbortController();
    const pending = [],
      reported = [];
    const subscriptions = new Set();
    const values = { session: { session_id: 'test' }, sim: simulation(), capabilities: null };
    const subscribe = (key, listener, value) => {
      subscriptions.add(listener);
      listener(value);
      if (key === source) lifetime.abort();
      return () => subscriptions.delete(listener);
    };
    const dispose = mount(
      { getElementById: () => body },
      {
        properties: { inspect: (_paths, { signal }) => new Promise((resolve) => pending.push({ signal, resolve })) },
        state: { get: (key) => values[key], subscribe: (key, listener) => subscribe(key, listener, values[key]) },
        selection: { get: () => ['/Cube'], subscribe: (listener) => subscribe('selection', listener, ['/Cube']) },
        errors: { clearError() {}, fail: (...args) => reported.push(args), report: (...args) => reported.push(args) },
        signal: lifetime.signal,
        isVisible: () => false,
      },
    );
    t.after(dispose);
    assert.equal(subscriptions.size, 0);
    for (const listeners of body.listeners.values()) assert.equal(listeners.size, 0);
    for (const request of pending) {
      assert.equal(request.signal.aborted, true);
      request.resolve(primMetadata({ paths: ['/Cube'], attributes: [] }));
    }
    await settle();
    assert.equal(body.innerHTML, 'before');
    assert.deepEqual(reported, []);
  });
}

test('a failing property subscription releases the first subscription, timer, and DOM listeners', (t) => {
  const body = new Element();
  body.ownerDocument = { defaultView: null };
  let subscribers = 0;
  const timers = new Set();
  t.mock.method(globalThis, 'setInterval', (callback) => {
    timers.add(callback);
    return callback;
  });
  t.mock.method(globalThis, 'clearInterval', (timer) => timers.delete(timer));
  assert.throws(
    () =>
      mount(
        { getElementById: () => body },
        {
          properties: {},
          state: {
            get: () => null,
            subscribe(key, listener) {
              if (key === 'sim') throw new Error('subscription failed');
              subscribers++;
              listener(null);
              return () => subscribers--;
            },
          },
          selection: { get: () => ['/Cube'] },
          errors: { clearError() {}, fail() {}, report() {} },
        },
      ),
    /subscription failed/,
  );
  assert.equal(subscribers, 0);
  assert.equal(timers.size, 0);
  for (const listeners of body.listeners.values()) assert.equal(listeners.size, 0);
});

test('live property refresh owns its rows without mutating a cached provider snapshot', async (t) => {
  const body = new Element();
  body.ownerDocument = { defaultView: null, hidden: false };
  body.isConnected = true;
  body.getClientRects = () => [{}];
  const cached = primMetadata({ paths: ['/Cube'], attributes: [Object.freeze(attribute({ value: 1 }))] });
  const values = { session: { session_id: 'test' }, sim: simulation({ run_state: 'playing' }), capabilities: null };
  const reported = [];
  let poll,
    samples = 0;
  t.mock.method(globalThis, 'setInterval', (callback) => {
    poll = callback;
    return callback;
  });
  t.mock.method(globalThis, 'clearInterval', () => {});
  const dispose = mount(
    { getElementById: () => body },
    {
      properties: {
        isConnected: () => true,
        inspect: async () => cached,
        inspectLive: async () => {
          samples++;
          return {
            state: 'ready',
            generation: 0,
            time_ns: '1',
            objects: { '/Cube': { pose: null, transform: null, values: { gain: 9 } } },
          };
        },
      },
      state: {
        get: (key) => values[key],
        subscribe(key, listener) {
          listener(values[key]);
          return () => {};
        },
      },
      selection: {
        get: () => ['/Cube'],
        subscribe(listener) {
          listener(['/Cube']);
          return () => {};
        },
      },
      errors: { clearError() {}, fail: (...args) => reported.push(args), report: (...args) => reported.push(args) },
    },
  );
  t.after(dispose);
  await settle();
  poll();
  await settle();
  assert.equal(samples, 1);
  assert.equal(cached.attributes[0].value, 1);
  assert.deepEqual(reported, [], 'an immutable provider row must not block live updates');
});

for (const failed of [false, true]) {
  test(`disposing suppresses a late ${failed ? 'failed' : 'successful'} property read`, async () => {
    const body = new Element();
    body.ownerDocument = { defaultView: null };
    body.innerHTML = 'before';
    const pending = [];
    let subscriptions = 0;
    const subscribe = (listener, value) => {
      subscriptions++;
      listener(value);
      return () => subscriptions--;
    };
    const values = { session: { session_id: 'test' }, sim: simulation(), capabilities: null };
    const reported = [];
    const dispose = mount(
      { getElementById: () => body },
      {
        properties: {
          inspect: (_paths, { signal }) => new Promise((resolve, reject) => pending.push({ signal, resolve, reject })),
        },
        state: { get: (key) => values[key], subscribe: (key, listener) => subscribe(listener, values[key]) },
        selection: { get: () => ['/Cube'], subscribe: (listener) => subscribe(listener, ['/Cube']) },
        errors: { clearError() {}, fail: (...args) => reported.push(args), report: (...args) => reported.push(args) },
      },
    );
    assert.ok(pending.length);
    dispose();
    dispose();
    assert.equal(subscriptions, 0);
    for (const request of pending) {
      assert.equal(request.signal.aborted, true);
      if (failed) request.reject(new Error('late failure'));
      else request.resolve(primMetadata({ paths: ['/Cube'], attributes: [] }));
    }
    await settle();
    assert.equal(body.innerHTML, 'before');
    assert.deepEqual(reported, []);
  });
}

test('a write completed after disposal neither reports errors nor reloads the panel', async (t) => {
  let rejectWrite;
  const { body, cell, dispose } = await harness(t, false, {
    withSignal: false,
    propertyOverrides: { write: () => new Promise((_, reject) => (rejectWrite = reject)) },
  });
  body.fire('dblclick', { target: cell });
  const input = cell.children[0];
  input.value = '9';
  input.fire('input');
  input.fire('keydown', { key: 'Enter' });
  dispose();
  const html = body.innerHTML;
  rejectWrite(new Error('late write failure'));
  await settle();
  assert.equal(body.innerHTML, html);
  assert.equal(state.get('error'), null);
});

test('an invalid property stays local to its row', async (t) => {
  await harness(t, true);
  assert.equal(state.get('error'), null);
});

test('a vector label is not an editable value', async (t) => {
  const { body, label, writes } = await harness(t);
  assert.doesNotThrow(() => body.fire('pointerdown', { target: label }));
  assert.doesNotThrow(() => body.fire('dblclick', { target: label }));
  assert.deepEqual(writes, []);
  assert.equal(state.get('error'), null);
});

test('typing a vector component sends an execution-time component edit for a single prim', async (t) => {
  const { body, cell, writes } = await harness(t);
  body.fire('dblclick', { target: cell });
  const input = cell.children[0];
  assert.equal(input.value, '2');
  input.value = '9';
  input.fire('input');
  input.fire('keydown', { key: 'Enter' });
  await settle();
  assert.equal(writes.length, 1);
  assert.deepEqual(writes[0].write[0].update.keys.packed_string.values, ['/Cube']);
  assert.equal(writes[0].component, 1);
  assert.deepEqual(writes[0].write[0].update.columns, [{ packed_float3: { values: [[1, 9, 3]] } }]);
});

for (const terminal of ['pointerup', 'pointercancel', 'lostpointercapture', 'blur', 'unmount']) {
  test(`a scrub ends and removes all listeners on ${terminal}`, async (t) => {
    const { body, win, signal, attr, cell, writes } = await harness(t);
    for (let count = 0; count < 3; count++) {
      body.fire('pointerdown', { target: cell });
      cell.fire('pointerup');
    }
    assert.deepEqual(writes, [], 'plain clicks never write');
    body.fire('pointerdown', { target: cell });
    cell.fire('pointermove', { clientX: 40 });
    assert.notEqual(cell.textContent, '2');
    if (terminal === 'blur') win.fire('blur');
    else if (terminal === 'unmount') signal.abort();
    else cell.fire(terminal);
    cell.fire('pointerup'); // A late terminal event must not commit a cancelled drag.
    await settle();
    assert.equal(writes.length, terminal === 'pointerup' ? 1 : 0);
    if (terminal === 'pointerup') {
      assert.deepEqual(writes[0].write[0].update.keys.packed_string.values, ['/Cube']);
      assert.equal(writes[0].component, 1);
      assert.notEqual(writes[0].write[0].update.columns[0].packed_float3.values[0][1], 2);
    } else assert.equal(cell.textContent, '2');
    assert.equal(attr.classes.has('scrubbing'), false);
    assert.equal(cell.hasPointerCapture(1), false);
    for (const listeners of cell.listeners.values()) assert.equal(listeners.size, 0);
    assert.equal(win.listeners.get('blur')?.size || 0, 0);
  });
}

test('typed entry edits one lane of a value the read leaves out', async (t) => {
  const { body, cell, writes } = await harness(t, false, { omitted: true });
  assert.match(body.innerHTML, /data-lane="1" title="Component 2">—</);
  assert.doesNotMatch(body.innerHTML, /data-edit-scrub/);
  cell.textContent = '—';
  body.fire('dblclick', { target: cell });
  const input = cell.children[0];
  assert.equal(input.value, '');
  input.value = '9';
  input.fire('input');
  input.fire('keydown', { key: 'Enter' });
  await settle();
  await settle();
  assert.deepEqual(writes, [
    {
      write: [
        {
          update: {
            keys: { packed_string: { values: ['/Cube'] } },
            attributes: ['position'],
            columns: [{ packed_float3: { values: [[0, 9, 0]] } }],
          },
        },
      ],
      component: 1,
    },
  ]);
});

/** A control of the omitted row `name`, as the pane's delegated handlers find it. */
function control(name, editKind, tag, value) {
  const attr = new Element();
  attr.dataset = { editName: name, editKind };
  const element = new Element(tag);
  element.attr = attr;
  element.dataset.lane = '0';
  element.value = value;
  return element;
}

test('an omitted boolean or token offers each value, with none chosen, and never toggles', async (t) => {
  const enabled = attribute({ name: 'enabled', type_name: 'bool', value_type: 'boolean', kind: 'packed_bool' });
  const mode = attribute({
    name: 'mode',
    type_name: 'token',
    value_type: 'string',
    kind: 'packed_token',
    allowed_values: ['a', 'b'],
  });
  const { body, writes } = await harness(t, false, { omitted: true, extra: [enabled, mode] });
  // Neither row draws a checkbox or a chosen value: a placeholder is selected, so either value is a change.
  assert.doesNotMatch(body.innerHTML, /attr-check/);
  const enabledRow = body.innerHTML.slice(body.innerHTML.indexOf('data-attribute-name="enabled"'));
  assert.match(
    enabledRow,
    /^[^]*?<select class="attr-choice" data-lane="0"><option value="" disabled selected>—<\/option><option value="true">true<\/option><option value="false">false<\/option><\/select>/,
  );
  const modeRow = body.innerHTML.slice(body.innerHTML.indexOf('data-attribute-name="mode"'));
  assert.match(modeRow, /^[^]*?<option value="" disabled selected>—<\/option><option value="a">a<\/option>/);
  // A double-click on the boolean row writes nothing; choosing false writes false, and the first token writes it.
  const row = control('enabled', 'toggle', 'span', undefined);
  body.fire('dblclick', { target: row });
  await settle();
  assert.deepEqual(writes, []);
  body.fire('change', { target: control('enabled', 'toggle', 'select', 'false') });
  body.fire('change', { target: control('mode', 'choice', 'select', 'a') });
  await settle();
  await settle();
  const sent = writes.map((write) => write.write[0].update.columns[0]);
  assert.deepEqual(sent, [{ packed_bool: { values: [false] } }, { packed_token: { values: ['a'] } }]);
});

test('a live value for every selected prim replaces the omission', async (t) => {
  const body = new Element();
  // A refresh rebuilds each row from a template and replaces the drawn one; keep the rebuilt rows' HTML.
  const rebuilt = [];
  const drawn = {
    dataset: { attributeName: 'velocity' },
    isEqualNode: () => false,
    replaceWith: (row) => rebuilt.push(row.html),
  };
  const template = () => {
    const element = { content: {} };
    Object.defineProperty(element, 'innerHTML', {
      set: (html) => {
        element.content.firstElementChild = { html };
      },
    });
    return element;
  };
  body.ownerDocument = { defaultView: null, hidden: false, createElement: template };
  body.querySelectorAll = (selector) => (selector === '.attr[data-attribute-name]' ? [drawn] : []);
  body.isConnected = true;
  body.getClientRects = () => [{}];
  const velocity = attribute({ name: 'velocity', type_name: 'float3', lanes: 3, value: null, omitted: true });
  const values = { session: { session_id: 'test' }, sim: simulation({ run_state: 'playing' }), capabilities: null };
  let poll;
  t.mock.method(globalThis, 'setInterval', (callback) => {
    poll = callback;
    return callback;
  });
  t.mock.method(globalThis, 'clearInterval', () => {});
  const dispose = mount(
    { getElementById: () => body },
    {
      properties: {
        isConnected: () => true,
        inspect: async () => primMetadata({ paths: ['/Cube'], attributes: [velocity] }),
        inspectLive: async () => ({
          state: 'ready',
          generation: 0,
          time_ns: '1',
          objects: { '/Cube': { pose: null, transform: null, values: { velocity: [4, 5, 6] } } },
        }),
      },
      state: {
        get: (key) => values[key],
        subscribe(key, listener) {
          listener(values[key]);
          return () => {};
        },
      },
      selection: {
        get: () => ['/Cube'],
        subscribe(listener) {
          listener(['/Cube']);
          return () => {};
        },
      },
      errors: { clearError() {}, fail() {}, report() {} },
    },
  );
  t.after(dispose);
  await settle();
  assert.match(body.innerHTML, /title="Component 2">—</);
  poll();
  await settle();
  assert.equal(rebuilt.length, 1);
  assert.doesNotMatch(rebuilt[0], />—</);
  assert.match(rebuilt[0], /data-edit-scrub="1"/);
  assert.match(rebuilt[0], />5</);
});
