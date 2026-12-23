// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

import test from 'node:test';
import assert from 'node:assert/strict';
import * as api from '../../dist/renderer/api.js';
import * as selection from '../../dist/renderer/selection.js';
import * as state from '../../dist/renderer/state.js';
import { camera as cameraState, capabilities, connection, simulation, simulations } from '../helpers/host-fixtures.ts';
import { createCamera } from '../../dist/renderer/panes/viewport-camera.js';
import { ApiError } from '../../dist/renderer/errors.js';

const settle = () => new Promise(resolve => setImmediate(resolve));
const reply = hits => new Response(JSON.stringify({ hits: hits.map(hit => ({ object_id: hit.prim_path, ...hit })) }));

function harness(t, useVideo = false, options = {}, host = connection()) {
  const previousSession = state.get('session'), previousCapabilities = state.get('capabilities');
  state.set('session', host);
  state.set('capabilities', host.capabilities);
  const previousDocument = globalThis.document;
  globalThis.document = { createElementNS: () => ({ setAttribute() {}, appendChild() {} }) };
  t.after(() => { globalThis.document = previousDocument; });
  const surface = () => {
    const listeners = new Map(), classes = new Set(), captures = new Set();
    return {
      width: 640, height: 360, naturalWidth: 640, naturalHeight: 360,
      focus(options) { this.focusOptions = options; },
      addEventListener: (name, fn) => listeners.set(name, fn),
      replaceChildren(...children) { this.children = children; },
      getBoundingClientRect: () => ({ left: 0, top: 0, width: 640, height: 360 }),
      setPointerCapture: id => captures.add(id),
      hasPointerCapture: id => captures.has(id),
      releasePointerCapture: id => captures.delete(id),
      classList: {
        contains: name => classes.has(name),
        add: name => classes.add(name), remove: name => classes.delete(name),
        toggle: (name, on) => on ? classes.add(name) : classes.delete(name),
      },
      fire: (type, fields = {}) => listeners.get(type)?.({
        type, button: 0, pointerId: 1, clientX: 320, clientY: 180,
        preventDefault() {}, stopPropagation() {}, ...fields,
      }),
    };
  };
  const image = surface();
  const video = useVideo === true ? { ...surface(), naturalWidth: 0, naturalHeight: 0, videoWidth: 640, videoHeight: 360, hidden: false } : null;
  const canvas = useVideo === 'gpu' ? { ...surface(), naturalWidth: 0, naturalHeight: 0, width: 640, height: 360, hidden: false } : null;
  const imageCanvas = image;
  if (useVideo === 'http') {
    imageCanvas.naturalWidth = imageCanvas.naturalHeight = 0;
    imageCanvas.width = 640;
    imageCanvas.height = 360;
  }
  const element = surface(), lockButton = surface();
  const camera = createCamera({ index: 0, element, imageCanvas, video, canvas, lockButton, ...options });
  api.configure('http://test.invalid');
  selection.clear();
  const requests = t.mock.method(globalThis, 'fetch', async () => reply([{ object_id: '/World/Cube', prim_path: '/World/Cube' }]));
  t.after(() => {
    camera.dispose();
    selection.clear();
    api.configure(null);
    state.set('session', previousSession);
    state.set('capabilities', previousCapabilities);
  });
  const target = canvas || video || imageCanvas || image;
  const click = fields => { target.fire('pointerdown', fields); target.fire('pointerup', fields); };
  return { camera, target, image, click, requests, element, lockButton };
}

for (const presentation of ['http', true, 'gpu']) {
  test(`marquee selects all hits in a letterboxed ${presentation} presentation`, async t => {
    const { camera, target, requests } = harness(t, presentation);
    state.set('transformTool', 'Selection');
    camera.setEnabled(true, { picking: true, region: true });
    target.getBoundingClientRect = () => ({ left: 100, top: 50, width: 800, height: 600 });
    requests.mock.mockImplementation(async () => reply([{ prim_path: '/A' }, { prim_path: '/B' }, { prim_path: '/A' }]));
    target.fire('pointerdown', { clientX: 700, clientY: 500 });
    target.fire('pointermove', { clientX: 300, clientY: 100 });
    target.fire('pointerup', { clientX: 300, clientY: 100 });
    target.fire('lostpointercapture');
    await settle();
    assert.deepEqual(selection.get(), ['/A', '/B']);
    const body = JSON.parse(requests.mock.calls[0].arguments[1].body);
    assert.equal(body.left, .25);
    assert.equal(body.right, .75);
    assert.equal(body.top, 0);
    assert.equal(body.maximum_hits, 4096);
  });
}

for (const [modifiers, expected] of [
  [{ shiftKey: true }, ['/Existing', '/A', '/B']],
  [{ ctrlKey: true }, ['/Existing']],
  [{ ctrlKey: true, shiftKey: true }, ['/Existing', '/A', '/B']],
]) {
  test(`marquee set operation ${JSON.stringify(modifiers)}`, async t => {
    const { camera, target, requests } = harness(t);
    state.set('transformTool', 'Selection');
    selection.set(['/Existing', '/A']);
    camera.setEnabled(true, { picking: true, region: true });
    requests.mock.mockImplementation(async () => reply([{ prim_path: '/A' }, { prim_path: '/B' }]));
    target.fire('pointerdown', modifiers);
    target.fire('pointermove', { ...modifiers, clientX: 400, clientY: 250 });
    target.fire('pointerup', { ...modifiers, clientX: 400, clientY: 250 });
    await settle();
    assert.deepEqual(selection.get(), expected);
  });
}

for (const tool of ['Move', 'Rotate', 'Scale']) {
  for (const [modifiers, expected] of [
    [{}, ['/A', '/B']],
    [{ shiftKey: true }, ['/Existing', '/A', '/B']],
    [{ ctrlKey: true }, ['/Existing']],
    [{ metaKey: true }, ['/Existing']],
    [{ ctrlKey: true, shiftKey: true }, ['/Existing', '/A', '/B']],
  ]) {
    test(`${tool} surface drag selects a rectangle with ${JSON.stringify(modifiers)}`, async t => {
      const { camera, target, requests } = harness(t);
      state.set('transformTool', tool);
      t.after(() => state.set('transformTool', 'Selection'));
      selection.set(['/Existing', '/A']);
      camera.setEnabled(true, { picking: true, region: true });
      requests.mock.mockImplementation(async () => reply([{ prim_path: '/A' }, { prim_path: '/B' }]));
      target.fire('pointerdown', modifiers);
      target.fire('pointermove', { ...modifiers, clientX: 400, clientY: 250 });
      target.fire('pointerup', { ...modifiers, clientX: 400, clientY: 250 });
      await settle();
      assert.deepEqual(selection.get(), expected);
      assert.equal(state.get('transformTool'), tool, 'selection keeps the active transform tool');
      assert.equal(requests.mock.callCount(), 1);
      const body = JSON.parse(requests.mock.calls[0].arguments[1].body);
      assert.equal(body.left, 0.5);
      assert.equal(body.top, 0.5);
      assert.equal(body.right, 0.625);
      assert.equal(body.maximum_hits, 4096);
    });
  }
}

test('Escape cancels a marquee without clearing the existing selection', async t => {
  const { camera, element, target, requests } = harness(t);
  state.set('transformTool', 'Selection');
  selection.set(['/Existing']);
  camera.setEnabled(true, { picking: true, region: true });
  target.fire('pointerdown');
  target.fire('pointermove', { clientX: 400, clientY: 250 });
  element.fire('keydown', { key: 'Escape' });
  target.fire('pointerup', { clientX: 400, clientY: 250 });
  await settle();
  assert.equal(requests.mock.callCount(), 0);
  assert.deepEqual(selection.get(), ['/Existing']);
});

test('late and truncated marquee replies preserve selection', async t => {
  const { camera, target, requests } = harness(t);
  state.set('transformTool', 'Selection');
  camera.setEnabled(true, { picking: true, region: true });
  let resolve;
  requests.mock.mockImplementation(() => new Promise(r => { resolve = r; }));
  const drag = () => {
    target.fire('pointerdown');
    target.fire('pointermove', { clientX: 400, clientY: 250 });
    target.fire('pointerup', { clientX: 400, clientY: 250 });
  };
  drag();
  selection.set(['/Newer']);
  resolve(reply([{ prim_path: '/Stale' }]));
  await settle();
  assert.deepEqual(selection.get(), ['/Newer']);
  drag();
  resolve(new Response(JSON.stringify({ hits: [{ object_id: '/Partial', prim_path: '/Partial' }], truncated: true })));
  await settle();
  assert.deepEqual(selection.get(), ['/Newer']);
  assert.match(state.get('error').message, /smaller rectangle/);
  state.clearError('pick');
});

test('transitions disable picks and cancel a click begun on the previous output', async t => {
  const { camera, target, click, requests } = harness(t);
  camera.setEnabled(false, { picking: true });
  target.fire('pointerdown');
  camera.setEnabled(false);
  assert.equal(target.hasPointerCapture(1), false);
  click();
  camera.setEnabled(false, { picking: true });
  target.fire('pointerup');
  await settle();
  assert.equal(requests.mock.callCount(), 0);
});

test('cancelled clicks and drags do not select objects', async t => {
  const { camera, target, requests } = harness(t);
  camera.setEnabled(false, { picking: true });
  target.fire('pointerdown');
  target.fire('pointercancel');
  target.fire('pointerdown');
  target.fire('pointermove', { clientX: 350 });
  target.fire('pointerup', { clientX: 350 });
  await settle();
  assert.equal(requests.mock.callCount(), 0);
});

test('empty-space picking still clears selection', async t => {
  const { camera, click, requests } = harness(t);
  camera.setEnabled(false, { picking: true });
  selection.set(['/World/Cube']);
  requests.mock.mockImplementation(async () => reply([]));
  click();
  await settle();
  assert.deepEqual(selection.get(), []);
});

for (const dispose of [false, true]) {
  test(`a pick finishing after ${dispose ? 'pane disposal' : 'an output transition'} is ignored`, async t => {
    const { camera, click, requests } = harness(t);
    let resolve;
    requests.mock.mockImplementation(() => new Promise(r => { resolve = r; }));
    camera.setEnabled(false, { picking: true });
    click();
    if (dispose) camera.dispose();
    else { camera.setEnabled(false); camera.setEnabled(false, { picking: true }); }
    resolve(reply([{ prim_path: '/World/OldOutput' }]));
    await settle();
    assert.deepEqual(selection.get(), []);
  });
}

for (const fields of [{ button: 2 }, { button: 1 }, { button: 0, altKey: true }]) {
  test(`navigation survives state refreshes without picking: ${JSON.stringify(fields)}`, t => {
    const { camera, target } = harness(t);
    const originalRequest = globalThis.requestAnimationFrame;
    const originalCancel = globalThis.cancelAnimationFrame;
    globalThis.requestAnimationFrame = () => 1;
    globalThis.cancelAnimationFrame = () => {};
    t.after(() => {
      globalThis.requestAnimationFrame = originalRequest;
      globalThis.cancelAnimationFrame = originalCancel;
    });
    camera.setEnabled(true, { picking: false });
    target.fire('pointerdown', fields);
    if (fields.button === 2) camera.keyDown('w');
    camera.setEnabled(true, { picking: false });
    camera.setEnabled(true, { picking: false });
    assert.equal(target.hasPointerCapture(1), true);
    if (fields.button === 2) assert.equal(camera.keyUp('w'), true, 'flight remains active');
    camera.setEnabled(false, { picking: true });
    assert.equal(target.hasPointerCapture(1), false, 'disabling navigation cancels its gesture');
  });
}


test('video presentations preserve pointer picking and decoded-frame dimensions', async t => {
  const { camera, click, requests } = harness(t, true);
  camera.setEnabled(false, { picking: true });
  click();
  await settle();
  assert.equal(requests.mock.callCount(), 1);
  const body = JSON.parse(requests.mock.calls[0].arguments[1].body);
  assert.equal(body.x, 0.5);
  assert.equal(body.y, 0.5);
});

test('GPU canvas preserves pointer picking and intrinsic frame dimensions', async t => {
  const { camera, click, requests } = harness(t, 'gpu');
  camera.setEnabled(false, { picking: true });
  click();
  await settle();
  assert.equal(requests.mock.callCount(), 1);
  const body = JSON.parse(requests.mock.calls[0].arguments[1].body);
  assert.equal(body.x, 0.5);
  assert.equal(body.y, 0.5);
});


test('viewport gestures reclaim keyboard focus without scrolling', t => {
  const { target } = harness(t);
  target.fire('pointerdown', { button: 2 });
  assert.equal(target.tabIndex, -1);
  assert.deepEqual(target.focusOptions, { preventScroll: true });
});

test('HTTP canvas picks the displayed frame using canvas dimensions', async t => {
  const { camera, target, click, requests } = harness(t, 'http');
  camera.setEnabled(false, { picking: true });
  target.getBoundingClientRect = () => ({ left: 100, top: 50, width: 800, height: 600 });
  // A 640x360 frame is letterboxed to 800x450, with 75px bars above and below.
  click({ clientX: 300, clientY: 237.5 });
  await settle();
  assert.equal(requests.mock.callCount(), 1);
  const body = JSON.parse(requests.mock.calls[0].arguments[1].body);
  assert.equal(body.x, 0.25);
  assert.equal(body.y, 0.25);
  assert.deepEqual(selection.get(), ['/World/Cube']);
  click({ clientX: 300, clientY: 75 });
  await settle();
  assert.equal(requests.mock.callCount(), 1, 'letterbox clicks must not pick');
});


test('navigation and picking use the renderer view while focus uses the dock slot', async t => {
  const navigationCalls = [];
  const { camera, target, click, requests, element, lockButton } = harness(t, false, {
    index: 7, focusIndex: 42, navigation: {
      camera: async (body, view) => { navigationCalls.push({ body, view }); return cameraState(); },
      cameraState: async view => { assert.equal(view, 7); return cameraState(); },
      pick: api.pick,
    },
  });
  requests.mock.mockImplementation(async () => new Response(JSON.stringify({ hits: [{ object_id: '/Cube' }] })));
  const frames = [];
  const previous = globalThis.requestAnimationFrame;
  globalThis.requestAnimationFrame = callback => { frames.push(callback); return frames.length; };
  t.after(() => { globalThis.requestAnimationFrame = previous; });
  const flush = async () => { while (frames.length) frames.shift()(); await settle(); };
  element.fire('pointerdown');
  assert.equal(state.get('focusedView'), 42);
  await camera.refresh();
  for (const fields of [{ button: 0, altKey: true }, { button: 1 }, { button: 2, altKey: true }]) {
    target.fire('pointerdown', fields);
    target.fire('pointermove', { ...fields, clientX: 340, clientY: 200 });
    await flush();
    target.fire('pointerup', fields);
  }
  target.fire('wheel', { deltaY: 20 });
  await flush();
  selection.set(['/Cube']);
  camera.frameSelection();
  await settle();
  lockButton.fire('click');
  await settle();
  click();
  await settle();
  const calls = requests.mock.calls;
  assert.ok(calls.some(call => call.arguments[0].includes('/pick')));
  const operations = navigationCalls.map(call => call.body);
  assert.ok(navigationCalls.every(call => call.view === 7));
  for (const key of ['orbit', 'pan', 'dolly', 'frame', 'lock']) {
    assert.ok(operations.some(operation => key in operation), `exercised ${key}`);
  }
  for (const call of calls) assert.equal(new URL(call.arguments[0]).searchParams.get('view'), '7');
});

test('a mounted scene-camera lock follows host write capability and session role', async t => {
  const operations = [], frames = [];
  let current = cameraState({ locked: true, lockable: true, active: '/World/Camera' });
  const { camera, lockButton, target } = harness(t, false, {
    navigation: {
      cameraState: async () => current,
      camera: async operation => {
        operations.push(operation);
        current = { ...current, locked: operation.lock };
        return current;
      },
    },
  }, connection({ capabilities: { stage_writes: false } }));
  const previousRequest = globalThis.requestAnimationFrame;
  globalThis.requestAnimationFrame = callback => { frames.push(callback); return frames.length; };
  t.after(() => { globalThis.requestAnimationFrame = previousRequest; });
  await camera.refresh();
  assert.equal(lockButton.hidden, false, 'a bound scene camera shows its lock');
  // Switching to the viewport's own camera hides the lock; binding the scene camera again shows it, still locked.
  const bound = current;
  current = cameraState({ locked: false, lockable: false });
  await camera.refresh();
  assert.equal(lockButton.hidden, true);
  current = bound;
  await camera.refresh();
  assert.equal(lockButton.hidden, false);
  assert.equal(lockButton.disabled, true);
  assert.match(lockButton.title, /read-only.*host/);
  assert.equal(lockButton.classList.contains('unavailable'), true);
  lockButton.fire('click');
  await settle();
  assert.deepEqual(operations, [], 'programmatic clicks cannot unlock a read-only scene camera');

  state.set('capabilities', capabilities({ stage_writes: true }));
  assert.equal(lockButton.disabled, false, 'capability changes update the mounted control without a camera reply');
  assert.match(lockButton.title, /Navigation locked/);
  lockButton.fire('click');
  await settle();
  assert.deepEqual(operations, [{ lock: false }]);
  assert.match(lockButton.title, /Navigation unlocked/);

  target.fire('wheel', { deltaY: 20 });
  assert.equal(frames.length, 1, 'a writable camera queues navigation');
  target.fire('pointerdown', { button: 1 });
  assert.equal(target.hasPointerCapture(1), true);
  state.set('capabilities', capabilities({ stage_writes: false }));
  assert.equal(lockButton.disabled, false, 'a read-only camera can still be safely relocked');
  assert.match(lockButton.title, /read-only/);
  assert.equal(target.classList.contains('locked'), true, 'losing authoring prevents moving an unlocked scene camera');
  assert.equal(target.hasPointerCapture(1), false, 'permission loss cancels an active camera drag');
  frames.shift()();
  target.fire('wheel', { deltaY: 20 });
  target.fire('pointerdown', { button: 1 });
  assert.equal(target.hasPointerCapture(1), true, 'a refused gesture keeps capture until its blocked cursor ends');
  assert.equal(target.classList.contains('navigating'), true);
  target.fire('pointerup', { button: 1 });
  selection.set(['/World/Cube']);
  camera.frameSelection();
  await settle();
  assert.equal(frames.length, 0);
  assert.equal(operations.length, 1, 'permission loss drops queued navigation and blocks new moves and framing');
  lockButton.fire('click');
  await settle();
  assert.deepEqual(operations, [{ lock: false }, { lock: true }]);
  assert.equal(lockButton.disabled, true, 'a relocked read-only camera cannot be unlocked');

  state.set('capabilities', capabilities());
  for (const role of ['operator', 'observer']) {
    state.set('session', connection({ role }));
    assert.equal(lockButton.disabled, true);
    assert.match(lockButton.title, /constructor role/);
    lockButton.fire('click');
  }
  await settle();
  assert.equal(operations.length, 2);
  state.set('session', connection());
  assert.equal(lockButton.disabled, false);
  camera.setEnabled(false);
  state.set('capabilities', capabilities({ stage_writes: false }));
  state.set('capabilities', capabilities());
  assert.equal(lockButton.disabled, true, 'permission changes cannot enable a transitioning viewport');
  camera.setEnabled(true);
  assert.equal(lockButton.disabled, false);

  camera.dispose();
  const title = lockButton.title;
  state.set('capabilities', capabilities({ stage_writes: false }));
  assert.equal(lockButton.title, title, 'disposed controls unsubscribe from permission changes');
  lockButton.fire('click');
  await settle();
  assert.equal(operations.length, 2);
});

test('read-only sessions can still navigate their private camera', async t => {
  const operations = [], frames = [];
  const current = cameraState({ locked: false, lockable: false });
  const { camera, lockButton, target } = harness(t, false, {
    navigation: {
      cameraState: async () => current,
      camera: async operation => { operations.push(operation); return current; },
    },
  }, connection({ role: 'observer', capabilities: { stage_writes: false } }));
  const previousRequest = globalThis.requestAnimationFrame;
  globalThis.requestAnimationFrame = callback => { frames.push(callback); return frames.length; };
  t.after(() => {
    globalThis.requestAnimationFrame = previousRequest;
  });
  await camera.refresh();
  assert.equal(lockButton.disabled, true);
  assert.equal(lockButton.hidden, true, 'a private camera has nothing to lock, so the control is hidden');
  assert.equal(target.classList.contains('locked'), false);
  target.fire('wheel', { deltaY: 20 });
  assert.equal(frames.length, 1);
  frames.shift()();
  await settle();
  assert.deepEqual(operations, [{ dolly: Math.exp(20 * 0.0015) }]);
});

// Each drag must produce its own operation; a later wheel event cannot mask a broken dolly binding.
for (const capabilities of [{ picking: false }, { picking: true, region: false }, { picking: true, region: true }]) {
  for (const [fields, operation] of [
    [{ button: 0, altKey: true }, 'orbit'],
    [{ button: 0, altKey: true, shiftKey: true }, 'orbit'],
    [{ button: 1 }, 'pan'],
    [{ button: 1, ctrlKey: true }, 'pan'],
    [{ button: 2, altKey: true }, 'dolly'],
    [{ button: 2 }, 'look'],
    [{ button: 2, shiftKey: true }, 'look'],
  ]) {
    test(`${operation} drag independently navigates with ${JSON.stringify({ ...capabilities, ...fields })}`, async t => {
      const operations = [], frames = [];
      const previous = globalThis.requestAnimationFrame;
      globalThis.requestAnimationFrame = callback => { frames.push(callback); return frames.length; };
      t.after(() => { globalThis.requestAnimationFrame = previous; });
      const { camera, target, requests } = harness(t, false, { navigation: {
        camera: async body => { operations.push(body); return cameraState(); },
        cameraState: async () => cameraState(),
      } });
      selection.set(['/Existing']);
      camera.setEnabled(true, capabilities);
      target.fire('pointerdown', fields);
      target.fire('pointermove', { ...fields, clientX: 360, clientY: 220 });
      while (frames.length) frames.shift()();
      await settle();
      target.fire('pointerup', { ...fields, clientX: 360, clientY: 220 });
      assert.equal(operations.length, 1);
      assert.deepEqual(Object.keys(operations[0]), [operation]);
      assert.equal(requests.mock.callCount(), 0, 'camera gesture never picks');
      assert.deepEqual(selection.get(), ['/Existing']);
    });
  }
}

for (const region of [false, true]) {
  for (const [fields, expected] of [
    [{}, ['/A']],
    [{ shiftKey: true }, ['/Existing', '/A']],
    [{ ctrlKey: true }, ['/Existing']],
    [{ metaKey: true }, ['/Existing']],
    [{ ctrlKey: true, shiftKey: true }, ['/Existing', '/A']],
    [{ metaKey: true, shiftKey: true }, ['/Existing', '/A']],
  ]) {
    test(`point pick uses Kit modifiers with region=${region}: ${JSON.stringify(fields)}`, async t => {
      const { camera, target, requests } = harness(t);
      camera.setEnabled(true, { picking: true, region });
      selection.set(['/Existing', '/A']);
      requests.mock.mockImplementation(async () => reply([{ prim_path: '/A' }]));
      target.fire('pointerdown', fields);
      // The press owns the gesture; releasing modifiers before pointerup does not change it.
      target.fire('pointerup');
      await settle();
      assert.deepEqual(selection.get(), expected);
      assert.equal(requests.mock.callCount(), 1);
    });
  }
}

test('Alt-left clicks never select and Alt-right dolly never starts flight', async t => {
  const { camera, target, click, requests } = harness(t);
  camera.setEnabled(true, { picking: true, region: true });
  selection.set(['/Existing']);
  click({ altKey: true });
  target.fire('pointerdown', { button: 2, altKey: true });
  camera.keyDown('w');
  assert.equal(camera.keyUp('w'), false, 'dolly does not take flight keys');
  target.fire('pointerup', { button: 2, altKey: true });
  await settle();
  assert.equal(requests.mock.callCount(), 0);
  assert.deepEqual(selection.get(), ['/Existing']);
});

for (const fields of [{}, { shiftKey: true }, { ctrlKey: true }, { metaKey: true }]) {
  test(`unsupported rectangle drag never becomes camera navigation: ${JSON.stringify(fields)}`, async t => {
    const { camera, target, requests } = harness(t);
    camera.setEnabled(true, { picking: true, region: false });
    selection.set(['/Existing']);
    target.fire('pointerdown', fields);
    target.fire('pointermove', { ...fields, clientX: 360, clientY: 220 });
    target.fire('pointerup', { ...fields, clientX: 360, clientY: 220 });
    await settle();
    assert.equal(requests.mock.callCount(), 0);
    assert.deepEqual(selection.get(), ['/Existing']);
  });
}

for (const [label, host, locked] of [
  ['observer', connection({ role: 'observer' }), true],
  ['read-only host', connection({ capabilities: { stage_writes: false } }), true],
  ['unlocked read-only camera', connection({ capabilities: { stage_writes: false } }), false],
  ['locked constructor', connection(), true],
]) {
  test(`${label} shows the blocked cursor only during camera gestures`, async t => {
    const operations = [], frames = [], picks = [];
    const previousFrame = globalThis.requestAnimationFrame;
    globalThis.requestAnimationFrame = callback => { frames.push(callback); return frames.length; };
    t.after(() => { globalThis.requestAnimationFrame = previousFrame; });
    const current = cameraState({ locked, lockable: true, active: '/World/Camera' });
    const { camera, target, requests, click } = harness(t, false, { navigation: {
      cameraState: async () => current,
      camera: async operation => { operations.push(operation); return current; },
      pick: async () => { picks.push(true); return { hits: [{ object_id: '/Cube', prim_path: '/Cube' }] }; },
    } }, host);
    state.set('navigating', null);
    await camera.refresh();
    assert.equal(target.classList.contains('locked'), true);
    assert.equal(target.classList.contains('navigating'), false, 'hover retains the normal cursor');
    selection.set(['/Existing']);
    for (const fields of [{ button: 0, altKey: true }, { button: 1 }, { button: 2, altKey: true }, { button: 2 }]) {
      target.fire('pointerdown', fields);
      assert.equal(target.classList.contains('navigating'), true);
      assert.equal(target.hasPointerCapture(1), true);
      assert.equal(state.get('navigating'), null, 'refused navigation does not claim tool shortcuts');
      target.fire('pointermove', { ...fields, clientX: 360, clientY: 220 });
      camera.keyDown('w');
      assert.equal(camera.keyUp('w'), false, 'a refused drag does not enter flight');
      target.fire('pointerup', fields);
      assert.equal(target.classList.contains('navigating'), false);
      assert.equal(target.hasPointerCapture(1), false);
    }
    target.fire('wheel', { deltaY: 20 });
    camera.frameSelection();
    await settle();
    assert.deepEqual(operations, []);
    assert.deepEqual(frames, []);
    assert.deepEqual(picks, [], 'camera gestures never pick');
    assert.deepEqual(selection.get(), ['/Existing']);
    assert.equal(requests.mock.callCount(), 0);
    target.fire('pointerdown');
    assert.equal(target.classList.contains('navigating'), false, 'selection keeps the normal cursor');
    target.fire('pointerup');
    await settle();
    assert.deepEqual(selection.get(), ['/Cube']);
    click({ shiftKey: true });
    await settle();
    assert.deepEqual(picks, [true, true]);
  });
}

for (const cancellation of ['pointercancel', 'lostpointercapture', 'blur', 'disabled', 'tool', 'scene', 'dispose']) {
  test(`a refused gesture clears its cursor on ${cancellation}`, async t => {
    const oldSim = state.get('sim'), oldTool = state.get('transformTool');
    t.after(() => { state.set('sim', oldSim); state.set('transformTool', oldTool); });
    const current = cameraState({ locked: true, lockable: true, active: '/World/Camera' });
    const { camera, target } = harness(t, false, { navigation: {
      cameraState: async () => current,
      camera: async () => { assert.fail('Refused gestures cannot navigate'); },
    } }, connection({ role: 'observer' }));
    await camera.refresh();
    target.fire('pointerdown', { button: 2 });
    assert.equal(target.classList.contains('navigating'), true);
    if (cancellation === 'blur') camera.endFlightMode();
    else if (cancellation === 'disabled') camera.setEnabled(false);
    else if (cancellation === 'tool') state.set('transformTool', oldTool === 'Move' ? 'Rotate' : 'Move');
    else if (cancellation === 'scene') state.set('sim', { ...oldSim, generation: (oldSim?.generation ?? 0) + 1 });
    else if (cancellation === 'dispose') camera.dispose();
    else target.fire(cancellation);
    assert.equal(target.classList.contains('navigating'), false);
    assert.equal(target.hasPointerCapture(1), false);
    assert.equal(state.get('navigating'), null);
  });
}

for (const code of ['reloading', 'UNAVAILABLE', 'NOT_FOUND']) {
  test(`${code} interrupts a drag without a banner or a stale queued write`, async t => {
    const frames = [], operations = [];
    const previousFrame = globalThis.requestAnimationFrame, previousError = state.get('error');
    globalThis.requestAnimationFrame = callback => { frames.push(callback); return frames.length; };
    state.clearError();
    t.after(() => { globalThis.requestAnimationFrame = previousFrame; state.set('error', previousError); });
    let refuse;
    const { camera, target } = harness(t, false, { navigation: {
      cameraState: async () => cameraState(),
      camera: operation => {
        operations.push(operation);
        if (operations.length === 1) return new Promise((_, reject) => { refuse = reject; });
        return Promise.resolve(cameraState());
      },
    } });
    target.fire('pointerdown', { button: 1 });
    target.fire('pointermove', { clientX: 360, clientY: 220 });
    frames.shift()();
    target.fire('pointermove', { clientX: 380, clientY: 240 });
    refuse(new ApiError('The world is being replaced', code));
    await settle();
    while (frames.length) frames.shift()();
    target.fire('pointermove', { clientX: 400, clientY: 260 });
    await settle();
    assert.equal(operations.length, 1, 'interrupted movement is not replayed into the replacement world');
    assert.equal(target.classList.contains('navigating'), false);
    assert.equal(target.hasPointerCapture(1), false);
    assert.equal(state.get('error'), null);
    target.fire('pointerdown', { button: 1 });
    target.fire('pointermove', { clientX: 360, clientY: 220 });
    frames.shift()();
    await settle();
    assert.equal(operations.length, 2, 'a new gesture can navigate after the interruption');
    camera.dispose();
  });

  test(`${code} also interrupts selection framing without a banner`, async t => {
    const previousError = state.get('error');
    state.clearError();
    t.after(() => state.set('error', previousError));
    const { camera } = harness(t, false, { navigation: {
      cameraState: async () => cameraState(),
      camera: async () => { throw new ApiError('The world is being replaced', code); },
    } });
    selection.set(['/Cube']);
    camera.frameSelection();
    await settle();
    assert.equal(state.get('error'), null);
  });

  test(`${code} from a pose refresh that a confirmed world replacement overtook shows no banner`, async t => {
    worldOnScreen(t);
    let replaceWorld;
    const { camera, requests } = harness(t, false, { navigation: {
      cameraState: async (view, read) => {
        read.simulationId = 'world-1';
        await replaceWorld();
        throw new ApiError('The simulation no longer exists', code);
      },
      camera: async () => cameraState(),
    } });
    replaceWorld = await observedWorld(requests);
    await camera.refresh();
    assert.equal(state.get('error'), null);
  });

  test(`${code} from a pose refresh on an unchanged world is reported`, async t => {
    worldOnScreen(t);
    const { camera } = harness(t, false, { navigation: {
      cameraState: async () => { throw new ApiError('Camera attribute is absent', code); },
      camera: async () => cameraState(),
    } });
    await camera.refresh();
    assert.equal(state.get('error').source, 'camera');
    assert.equal(state.get('error').message, `camera: ${code}: Camera attribute is absent`);
  });
}

/** Publish world 1 to the store, as the state poll does; the store alone never excuses a refresh error. */
function worldOnScreen(t) {
  const previousSim = state.get('sim'), previousError = state.get('error');
  state.clearError();
  state.set('sim', simulation({ generation: 1 }));
  t.after(() => { state.set('sim', previousSim); state.set('error', previousError); });
}

/** Count every banner a camera reports, including one that repeats the message already shown. */
function cameraBanners(t) {
  const banners = [];
  t.after(state.subscribe('error', error => { if (error?.source === 'camera') banners.push(error.message); }));
  return banners;
}

/** Answer a camera-state read through the client's own API; `read` answers its world-state reads. */
function cameraHost(requests, { world, read, poll = () => simulation({ generation: 1 }) }) {
  const route = async input => {
    const path = new URL(input).pathname;
    if (path === '/connect') return Response.json(connection());
    if (path === '/state') return Response.json(poll());
    if (path === '/simulations') return Response.json(await world());
    if (path === '/viewport')
      return Response.json({ cameras: { active: '/Camera', free: '/Spectator', world_up: [0, 0, 1] } });
    return read(path);
  };
  requests.mock.mockImplementation(route);
  return route;
}

/**
 * Let the client poll and discover world 1, after connecting when asked. The returned function replaces the world on the
 * host; the client confirms it when it polls the new generation and discovers world 2, as its panes do after Stop.
 */
async function observedWorld(requests, { read = () => assert.fail('No world-state read is expected'), connect } = {}) {
  let generation = 1;
  const route = cameraHost(requests, {
    world: () => simulations(`world-${generation}`),
    poll: () => simulation({ generation }),
    read,
  });
  if (connect) await api.connect();
  await api.state();
  await api.worldState.describe();
  const replaceWorld = async () => {
    generation++;
    await api.state();
    await api.worldState.describe();
  };
  // Replace the world on the host only; the client has not polled or discovered it yet.
  const advance = () => generation++;
  return Object.assign(replaceWorld, { route, advance });
}

test('a pose refresh abandoned without a confirmed world replacement is reported', async t => {
  worldOnScreen(t);
  const { camera, requests } = harness(t, false, { navigation: {
    cameraState: async () => { throw new globalThis.DOMException('The host or simulation changed', 'AbortError'); },
    camera: async () => cameraState(),
  } });
  await observedWorld(requests);
  await camera.refresh();
  assert.equal(state.get('error').message, 'camera: The host or simulation changed');
});

test('a pose refresh the client abandons after a confirmed world replacement shows no banner', async t => {
  worldOnScreen(t);
  let replaceWorld;
  const { camera, requests } = harness(t, false, { navigation: {
    cameraState: async () => {
      await replaceWorld();
      throw new globalThis.DOMException('The host or simulation changed', 'AbortError');
    },
    camera: async () => cameraState(),
  } });
  replaceWorld = await observedWorld(requests);
  await camera.refresh();
  assert.equal(state.get('error'), null);
});

for (const failure of [
  () => new globalThis.DOMException('The host connection changed', 'AbortError'),
  () => new globalThis.DOMException('The host or simulation changed', 'AbortError'),
  () => new ApiError('The simulation no longer exists', 'NOT_FOUND'),
]) {
  test(`a pose refresh across a new host connection reports ${failure().message}`, async t => {
    worldOnScreen(t);
    let replaceWorld;
    const { camera, requests } = harness(t, false, { navigation: {
      cameraState: async () => {
        // The client also confirmed a replaced world first; the new connection alone decides.
        await replaceWorld();
        api.configure('http://other.invalid');
        throw failure();
      },
      camera: async () => cameraState(),
    } });
    replaceWorld = await observedWorld(requests);
    await camera.refresh();
    assert.equal(state.get('error').source, 'camera');
    assert.ok(state.get('error').message.includes(failure().message));
  });
}

test('a pose refresh after the host forgot the session is reported, even after a confirmed replacement', async t => {
  worldOnScreen(t);
  let replaceWorld;
  const { camera, requests } = harness(t, false, { navigation: {
    cameraState: async () => {
      await replaceWorld();
      // The host answers a session request with unknown_session, so the client drops its session on this connection.
      await api.capabilities().catch(() => {});
      assert.equal(api.session(), null);
      throw new globalThis.DOMException('The host connection changed', 'AbortError');
    },
    camera: async () => cameraState(),
  } });
  replaceWorld = await observedWorld(requests, {
    connect: true,
    read: path => {
      assert.equal(path, '/capabilities');
      return Response.json({ code: 'unknown_session', message: 'Unknown session' }, { status: 404 });
    },
  });
  await camera.refresh();
  assert.equal(state.get('error').message, 'camera: The host connection changed');
});

test('a camera attribute that is missing on the same world is reported by every refresh', async t => {
  worldOnScreen(t);
  const banners = cameraBanners(t);
  const { camera, requests } = harness(t);
  await observedWorld(requests, {
    connect: true,
    read: path => {
      assert.equal(path, '/simulations/world-1/world-state:read');
      return Response.json({ code: 'NOT_FOUND', message: 'Camera attribute is absent' }, { status: 404 });
    },
  });
  await api.worldState.describe();
  await camera.refresh();
  await camera.refresh();
  assert.deepEqual(banners, Array(2).fill('camera: NOT_FOUND: Camera attribute is absent'));
});

test('a host without a simulation is reported by every refresh on the same connection', async t => {
  worldOnScreen(t);
  const banners = cameraBanners(t);
  const { camera, requests } = harness(t);
  requests.mock.mockImplementation(async input => {
    assert.equal(new URL(input).pathname, '/simulations');
    return Response.json({ total: 0, simulations: [], limit: 10, offset: 0 });
  });
  await camera.refresh();
  await camera.refresh();
  assert.deepEqual(banners, Array(2).fill('camera: UNAVAILABLE: No simulation is available'));
});

test('a camera read answered after a confirmed world replacement shows no banner', async t => {
  worldOnScreen(t);
  const banners = cameraBanners(t);
  const { camera, requests } = harness(t);
  const replaceWorld = await observedWorld(requests, {
    connect: true,
    read: async path => {
      // The host answers a read queued behind Stop once the next world is open; the client has polled it by then.
      assert.equal(path, '/simulations/world-1/world-state:read');
      await replaceWorld();
      return Response.json({ code: 'NOT_FOUND', message: 'The simulation no longer exists' }, { status: 404 });
    },
  });
  await camera.refresh();
  assert.deepEqual(banners, []);
});

test('a camera read that finds another simulation after a confirmed replacement shows no banner', async t => {
  worldOnScreen(t);
  const banners = cameraBanners(t);
  const { camera, requests } = harness(t);
  const replaceWorld = await observedWorld(requests, { connect: true, read: () => assert.fail('The old world is read') });
  await api.worldState.describe();
  requests.mock.mockImplementation(async input => {
    if (new URL(input).pathname !== '/viewport') return replaceWorld.route(input);
    // Stop replaces the world while the read is in flight; the client confirms it before the store's next state poll.
    await replaceWorld();
    return replaceWorld.route(input);
  });
  await camera.refresh();
  assert.equal((await api.worldState.describe()).simulation_id, 'world-2');
  assert.equal(state.get('sim').generation, 1);
  assert.deepEqual(banners, []);
});

test('a camera discovery abandoned after Stop of the known world was accepted shows no banner', async t => {
  worldOnScreen(t);
  const banners = cameraBanners(t);
  const { camera, requests } = harness(t);
  const world = await observedWorld(requests, { connect: true });
  const stopSent = Promise.withResolvers();
  const deliverStop = Promise.withResolvers();
  let stopped, released = false;
  requests.mock.mockImplementation(async input => {
    const path = new URL(input).pathname;
    if (path === '/simulations/world-1:stop') {
      stopSent.resolve();
      await deliverStop.promise;
      return new Response(null, { status: 202 });
    }
    if (path === '/simulations' && !released) {
      // Stop's answer for world 1 arrives while the refresh discovers world 2.
      released = true;
      deliverStop.resolve();
      await stopped;
    }
    return world.route(input);
  });
  stopped = api.submit('stop');
  await stopSent.promise;
  world.advance();
  await api.state();
  await camera.refresh();
  await stopped;
  assert.deepEqual(banners, []);
});

for (const [name, interrupt] of [
  ['without a confirmed replacement', world => { world.advance(); return api.state(); }],
  ['for a new host connection', () => api.configure('http://other.invalid')],
]) {
  test(`a camera discovery abandoned ${name} reports it`, async t => {
    worldOnScreen(t);
    const banners = cameraBanners(t);
    const { camera, requests } = harness(t);
    const world = await observedWorld(requests, { connect: true });
    let interrupted = false;
    requests.mock.mockImplementation(async input => {
      if (new URL(input).pathname === '/simulations' && !interrupted) {
        interrupted = true;
        await interrupt(world);
      }
      return world.route(input);
    });
    // The client polls a new generation, so the refresh discovers again; no simulation is confirmed replaced yet.
    world.advance();
    await api.state();
    await camera.refresh();
    assert.deepEqual(banners, ['camera: The host or simulation changed']);
  });
}

for (const pollFirst of [false, true]) {
  test(`a camera read that an accepted Stop overtook shows no banner, ${pollFirst ? 'after' : 'before'} the next poll`, async t => {
    worldOnScreen(t);
    const banners = cameraBanners(t);
    const { camera, requests } = harness(t);
    let current = 'world-1';
    const started = Promise.withResolvers();
    const release = Promise.withResolvers();
    const route = cameraHost(requests, {
      world: () => simulations(current),
      poll: () => simulation({ generation: current === 'world-1' ? 1 : 2 }),
      read: async path => {
        assert.equal(path, '/simulations/world-1/world-state:read');
        started.resolve();
        await release.promise;
        assert.equal(current, 'world-2');
        return Response.json({ code: 'NOT_FOUND', message: 'The simulation no longer exists' }, { status: 404 });
      },
    });
    requests.mock.mockImplementation(async (input, options) => {
      if (new URL(input).pathname === '/simulations/world-1:stop') {
        assert.equal(options.method, 'POST');
        current = 'world-2';
        return Response.json({ ok: true });
      }
      return route(input);
    });
    await api.connect();
    await api.state();
    await api.worldState.describe();
    const pending = camera.refresh();
    await started.promise;
    await api.submit('stop');
    if (pollFirst) state.set('sim', await api.state());
    release.resolve();
    await pending;
    state.set('sim', await api.state());
    assert.equal((await api.worldState.describe()).simulation_id, 'world-2');
    assert.deepEqual(banners, [], 'An accepted Stop should not leave a banner for its previous world');
  });
}

for (const initiallyConnected of [false, true]) {
  test(`a camera discovery cut short by connecting again to the same host reports it, ${initiallyConnected ? 'with' : 'without'} a session`, async t => {
    worldOnScreen(t);
    const banners = cameraBanners(t);
    const { camera, requests } = harness(t);
    const discovery = Promise.withResolvers();
    const finishDiscovery = Promise.withResolvers();
    const connecting = Promise.withResolvers();
    const finishConnect = Promise.withResolvers();
    let delayConnect = false;
    const route = cameraHost(requests, {
      world: async () => {
        discovery.resolve();
        await finishDiscovery.promise;
        return simulations('stable');
      },
      read: () => assert.fail('An abandoned discovery cannot issue a world-state read'),
    });
    requests.mock.mockImplementation(async (input, options) => {
      if (new URL(input).pathname === '/connect' && delayConnect) {
        connecting.resolve();
        await finishConnect.promise;
        return Response.json({ ...connection(), session_id: 'next-session' });
      }
      return route(input, options);
    });
    if (initiallyConnected) await api.connect();
    await api.state();
    const previous = api.session();
    const read = camera.refresh();
    await discovery.promise;
    delayConnect = true;
    const connect = api.connect();
    await connecting.promise;
    assert.equal(api.session(), previous);
    finishDiscovery.resolve();
    await read;
    finishConnect.resolve();
    await connect;
    assert.notEqual(api.session(), previous);
    assert.equal((await api.worldState.describe()).simulation_id, 'stable');
    assert.deepEqual(banners, ['camera: The host or simulation changed']);
  });
}

function missingAttribute() {
  return Response.json({ code: 'NOT_FOUND', message: 'Camera attribute is absent' }, { status: 404 });
}

for (const pollDuringRead of [false, true]) {
  test(`an error of a read sent to the new world after Stop is reported, polled ${pollDuringRead ? 'during' : 'before'} the read`, async t => {
    worldOnScreen(t);
    const banners = cameraBanners(t);
    const { camera, requests } = harness(t);
    const started = Promise.withResolvers();
    const finish = Promise.withResolvers();
    const reads = [];
    let generation = 1;
    const route = cameraHost(requests, {
      world: () => simulations(`world-${generation}`),
      poll: () => simulation({ generation }),
      read: async path => {
        assert.equal(path, '/simulations/world-2/world-state:read');
        reads.push(path);
        started.resolve();
        await finish.promise;
        return missingAttribute();
      },
    });
    requests.mock.mockImplementation(async (url, options) => {
      if (new URL(url).pathname !== '/simulations/world-1:stop') return route(url, options);
      assert.equal(options.method, 'POST');
      generation = 2;
      return new Response(null, { status: 202 });
    });
    await api.connect();
    state.set('sim', await api.state());
    assert.equal((await api.worldState.describe()).simulation_id, 'world-1');
    await api.submit('stop');
    if (!pollDuringRead) state.set('sim', await api.state());
    const pending = camera.refresh();
    await started.promise;
    if (pollDuringRead) state.set('sim', await api.state());
    finish.resolve();
    await pending;
    const firstReads = reads.length;
    assert.ok(firstReads > 0);
    await camera.refresh();
    assert.equal((await api.worldState.describe()).simulation_id, 'world-2');
    assert.ok(reads.length > firstReads);
    assert.deepEqual(banners, Array(2).fill('camera: NOT_FOUND: Camera attribute is absent'));
  });
}

for (const action of ['stop', 'pause']) {
  test(`a late ${action} answer for the old world does not hide an error of the new world`, async t => {
    worldOnScreen(t);
    const banners = cameraBanners(t);
    const { camera, requests } = harness(t);
    const controlStarted = Promise.withResolvers();
    const deliverControl = Promise.withResolvers();
    const readStarted = Promise.withResolvers();
    const deliverRead = Promise.withResolvers();
    let generation = 1;
    const route = cameraHost(requests, {
      world: () => simulations(`world-${generation}`),
      poll: () => simulation({ generation }),
      read: async path => {
        assert.equal(path, '/simulations/world-2/world-state:read');
        readStarted.resolve();
        await deliverRead.promise;
        return missingAttribute();
      },
    });
    requests.mock.mockImplementation(async (url, options) => {
      if (new URL(url).pathname !== `/simulations/world-1:${action}`) return route(url, options);
      assert.equal(options.method, 'POST');
      controlStarted.resolve();
      await deliverControl.promise;
      if (action === 'stop') return new Response(null, { status: 202 });
      return Response.json({ code: 'NOT_FOUND', message: 'The simulation does not exist' }, { status: 404 });
    });
    await api.connect();
    state.set('sim', await api.state());
    const request = api.submit(action);
    const response = action === 'stop' ? request : assert.rejects(request, { code: 'NOT_FOUND' });
    await controlStarted.promise;
    // The host replaced world-1. Its control response can reach the client after the next state poll.
    generation = 2;
    state.set('sim', await api.state());
    assert.equal((await api.worldState.describe()).simulation_id, 'world-2');
    const pending = camera.refresh();
    await readStarted.promise;
    deliverControl.resolve();
    await response;
    deliverRead.resolve();
    await pending;
    await camera.refresh();
    assert.deepEqual(banners, Array(2).fill('camera: NOT_FOUND: Camera attribute is absent'));
  });
}

test('invalidating another HostClient does not hide an error of the world the viewer reads', async t => {
  worldOnScreen(t);
  const banners = cameraBanners(t);
  const { camera, requests } = harness(t);
  const { HostClient } = await import('@isaacsim/application/services');
  const embedded = new HostClient();
  const started = Promise.withResolvers();
  const finish = Promise.withResolvers();
  let discoveries = 0;
  cameraHost(requests, {
    world: () => { discoveries++; return simulations('stable'); },
    read: async path => {
      assert.equal(path, '/simulations/stable/world-state:read');
      started.resolve();
      await finish.promise;
      return missingAttribute();
    },
  });
  await api.connect();
  state.set('sim', await api.state());
  embedded.configure(api.base());
  await embedded.connect();
  assert.equal(embedded.session(), api.session());
  assert.equal((await embedded.worldState.describe()).simulation_id, 'stable');
  const pending = camera.refresh();
  await started.promise;
  const before = api.worldContext?.();
  const beforeDiscovery = discoveries;
  embedded.invalidateSimulation();
  assert.equal((await embedded.worldState.describe()).simulation_id, 'stable');
  assert.equal(discoveries, beforeDiscovery + 1);
  assert.deepEqual(api.worldContext?.(), before);
  finish.resolve();
  await pending;
  assert.deepEqual(banners, ['camera: NOT_FOUND: Camera attribute is absent']);
});

/**
 * Send Stop for world 1 while a camera read of world 1 is in flight, and let the host answer that read with NOT_FOUND
 * before the client receives Stop's answer. `then` runs while the error waits; `answer` is Stop's HTTP answer.
 */
async function stopAnsweredAfterRead(t, answer, then = () => {}) {
  worldOnScreen(t);
  const banners = cameraBanners(t);
  const { camera, requests } = harness(t);
  const readSent = Promise.withResolvers();
  const answerRead = Promise.withResolvers();
  const stopSent = Promise.withResolvers();
  const answerStop = Promise.withResolvers();
  const route = cameraHost(requests, {
    world: () => simulations('world-1'),
    read: async path => {
      assert.equal(path, '/simulations/world-1/world-state:read');
      readSent.resolve();
      await answerRead.promise;
      return Response.json({ code: 'NOT_FOUND', message: 'The simulation no longer exists' }, { status: 404 });
    },
  });
  requests.mock.mockImplementation(async (input, options) => {
    if (new URL(input).pathname !== '/simulations/world-1:stop') return route(input, options);
    stopSent.resolve();
    await answerStop.promise;
    return answer();
  });
  await api.connect();
  await api.state();
  await api.worldState.describe();
  const refreshed = camera.refresh();
  await readSent.promise;
  const stopped = api.submit('stop').catch(error => error);
  await stopSent.promise;
  answerRead.resolve();
  for (let turn = 0; turn < 5; turn++) await settle();
  assert.deepEqual(banners, [], 'no banner while Stop is in flight');
  then(camera);
  answerStop.resolve();
  await stopped;
  await refreshed;
  return banners;
}

test('a camera error that arrives before an accepted Stop of its world shows no banner', async t => {
  const banners = await stopAnsweredAfterRead(t, () => new Response(null, { status: 202 }));
  assert.deepEqual(banners, []);
});

test('a camera error that arrives before a refused Stop of its world is reported once Stop fails', async t => {
  const refused = () =>
    Response.json({ code: 'reloading', message: 'The simulation is loading or stopping' }, { status: 503 });
  const banners = await stopAnsweredAfterRead(t, refused);
  assert.deepEqual(banners, ['camera: NOT_FOUND: The simulation no longer exists']);
});

test('a camera error waiting for Stop is dropped when its viewport closes', async t => {
  const refused = () =>
    Response.json({ code: 'reloading', message: 'The simulation is loading or stopping' }, { status: 503 });
  const banners = await stopAnsweredAfterRead(t, refused, camera => camera.dispose());
  assert.deepEqual(banners, []);
});

test('a camera error waiting for Stop is reported when the client connects again meanwhile', async t => {
  const accepted = () => new Response(null, { status: 202 });
  const banners = await stopAnsweredAfterRead(t, accepted, () => api.configure('http://test.invalid'));
  assert.deepEqual(banners, ['camera: NOT_FOUND: The simulation no longer exists']);
});

test('the world context stays small and still tells replaced simulations after many Stops', async t => {
  worldOnScreen(t);
  const { requests } = harness(t);
  let current = 1;
  const route = cameraHost(requests, {
    world: () => simulations(`world-${current}`),
    poll: () => simulation({ generation: current }),
    read: () => assert.fail('No world-state read is expected'),
  });
  requests.mock.mockImplementation(async (input, options) => {
    if (new URL(input).pathname !== `/simulations/world-${current}:stop`) return route(input, options);
    current++;
    return new Response(null, { status: 202 });
  });
  await api.connect();
  await api.state();
  for (let stop = 0; stop < 5; stop++) await api.submit('stop');
  await api.worldState.describe();
  const context = api.worldContext();
  assert.deepEqual(Object.keys(context).sort(), ['connection', 'session', 'simulation']);
  assert.equal(context.simulation, 'world-6');
  for (let world = 1; world <= 5; world++) assert.equal(api.wasReplaced(context, `world-${world}`), true);
  assert.equal(api.wasReplaced(context, 'world-6'), false);
  // Another connection, even to the same host, has confirmed nothing.
  api.configure('http://test.invalid');
  assert.equal(api.wasReplaced(context, 'world-1'), false);
});

for (const error of [
  new ApiError('Not authorized', 'PERMISSION_DENIED'),
  new ApiError('Invalid camera pose', 'INVALID_ARGUMENT'),
  new ApiError('The viewport is inactive', 'PRECONDITION_FAILED', { reason: 'viewport_unavailable' }),
  new Error('UNAVAILABLE and NOT_FOUND are merely words in this message'),
]) {
  test(`camera write errors still report ${error.message}`, async t => {
    const frames = [];
    const previousFrame = globalThis.requestAnimationFrame, previousError = state.get('error');
    globalThis.requestAnimationFrame = callback => { frames.push(callback); return frames.length; };
    state.clearError();
    t.after(() => { globalThis.requestAnimationFrame = previousFrame; state.set('error', previousError); });
    const { target } = harness(t, false, { navigation: {
      cameraState: async () => cameraState(),
      camera: async () => { throw error; },
    } });
    target.fire('wheel', { deltaY: 20 });
    frames.shift()();
    await settle();
    assert.equal(state.get('error').source, 'camera');
    assert.ok(state.get('error').message.includes(error.message));
  });

  for (const replaced of [false, true]) {
    test(`camera refresh errors still report ${error.message}${replaced ? ' after a world replacement' : ''}`, async t => {
      worldOnScreen(t);
      let replaceWorld;
      const { camera, requests } = harness(t, false, { navigation: {
        cameraState: async () => {
          if (replaced) await replaceWorld();
          throw error;
        },
        camera: async () => cameraState(),
      } });
      replaceWorld = await observedWorld(requests);
      await camera.refresh();
      assert.equal(state.get('error').source, 'camera');
      assert.ok(state.get('error').message.includes(error.message));
    });
  }
}
