// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import { connection, capabilities as hostCapabilities, cameraData, cameras, renderVars, renderVar, renderer } from '../helpers/host-fixtures.ts';

import test from 'node:test';
import assert from 'node:assert/strict';
import { create } from '../../dist/renderer/panes/viewport.js';
import { create as createManagedViewport } from '../../dist/renderer/panes/managed-viewport.js';
import * as api from '../../dist/renderer/api.js';
import * as state from '../../dist/renderer/state.js';

const COLOR = '/Render/Viewport_0:LdrColor';
const DEPTH = '/Render/Product:DistanceToCameraSD';
const capabilities = { stage_writes: true, view_streams: [{ index: 0, stream: COLOR }] };
const SAME_NAMED_MODES = [
  { mode: 'Lit', renderer: 'lite.gl', label: 'Lit (lite.gl)' },
  { mode: 'Lit', renderer: 'full.rtx', label: 'Lit (full.rtx)' },
];

function hostState(stream, overrides = {}) {
  return { streams: {}, scene: { loading: false }, views: [{
    index: 0, active: true, stream_id: stream, renderer: renderer(),
    cameras: { active: '/World/Camera', available: [], free: '/Free', view: 'perspective', orthographic: false },
    output: !stream || stream === COLOR ? null : { result_id: 'depth' },
    ...overrides,
  }] };
}

async function setupHost(t, cameraOverrides = {}, route) {
  const elements = [];
  function element(tagName) {
    const listeners = new Map();
    const node = {
      tagName, children: [], dataset: {}, hidden: false, src: null,
      classList: { add() {}, remove() {}, toggle() {} },
      append(...children) { this.children.push(...children); },
      appendChild(child) { this.children.push(child); },
      replaceChildren(...children) { this.children = children; },
      setAttribute(name, value) { this[name] = value; },
      removeAttribute(name) { delete this[name]; },
      addEventListener(type, listener) { listeners.set(type, listener); },
      removeEventListener(type) { listeners.delete(type); },
      remove() {}, getContext() { return { drawImage() {} }; },
      fire(type) { return listeners.get(type)?.(); },
      getBoundingClientRect() { return { width: 0, height: 0 }; },
    };
    elements.push(node);
    return node;
  }
  const previousDocument = globalThis.document;
  const previousObserver = globalThis.ResizeObserver;
  globalThis.document = { createElement: element, createElementNS: (_, tag) => element(tag) };
  globalThis.ResizeObserver = class { observe() {} disconnect() {} };
  const streams = [];
  const fetch = t.mock.method(globalThis, 'fetch', async (url, options) => {
    const response = route?.(new URL(url).pathname, options);
    if (response) return response;
    if (new URL(url).pathname === '/stream') return new Promise((resolve, reject) => {
      streams.push({ url, signal: options.signal, reject });
      options.signal.addEventListener('abort', () => reject(Error('aborted')));
    });
    const switching = {
      modes: SAME_NAMED_MODES, current: 'Lit', renderer: 'lite.gl', requested: 'Lit', requested_renderer: 'full.rtx', pending: true,
    };
    if (new URL(url).pathname === '/simulations') return Response.json({ simulations: [{ simulation_id: 'world' }], total: 1, limit: 10, offset: 0 });
    if (new URL(url).pathname.endsWith(':write')) return Response.json({});
    if (new URL(url).pathname.endsWith(':read')) return Response.json(cameraData(cameraOverrides.active || '/Free'));
    if (new URL(url).pathname === '/viewport' && options.method === 'POST') {
      cameraOverrides.active = JSON.parse(options.body).camera ?? '/Free';
    }
    return Response.json(new URL(url).pathname === '/connect' ? connection({ session_id: 'test-client', capabilities })
      : new URL(url).pathname === '/renderer' ? renderer(switching)
      : new URL(url).pathname === '/rendervars' ? renderVars({ camera: '/World/Camera', sources: { presentation: false, stage: true } }) : { cameras: { active: cameraOverrides.active || '/Free', free: '/Free', world_up: [0, 0, 1] } });
  });
  const streamUrl = () => streams.findLast(request => !request.signal.aborted)?.url;
  const failStream = () => streams.at(-1).reject(Error('connection lost'));
  api.configure('http://viewer.test');
  const previousSession = state.get('session'), previousCapabilities = state.get('capabilities');
  const session = await api.connect();
  state.set('session', session.session);
  state.set('capabilities', session.capabilities);
  state.set('sim', null);
  state.clearError();
  const cleanup = () => {
    api.disconnect();
    api.configure(null);
    state.set('sim', null);
    state.set('session', previousSession);
    state.set('capabilities', previousCapabilities);
    state.clearError();
    globalThis.document = previousDocument;
    globalThis.ResizeObserver = previousObserver;
  };
  return { elements, fetch, streamUrl, failStream, streams, cleanup };
}

async function harness(t, focusIndex = 0, cameraOverrides = {}, context = {}) {
  const { elements, fetch, streamUrl, failStream, streams, cleanup } = await setupHost(t, cameraOverrides);
  const pane = create(0, { focusIndex, ...context });
  t.after(() => { pane.dispose(); cleanup(); });
  await pane.bind(capabilities);
  const image = elements.find(node => node.tagName === 'canvas');
  const placeholder = elements.find(node => node.className === 'placeholder');
  const overlay = elements.find(node => node.className === 'viewport-overlay');
  const camera = elements.find(node => node.className === 'camera-select');
  const rendererSelect = elements.find(node => node.className === 'renderer-select');
  const lock = elements.find(node => node.className === 'nav-lock');
  return { pane, image, placeholder, overlay, camera, rendererSelect, lock, fetch, streamUrl, failStream, streams };
}

test('presentation requests use the dock identity, retry only that pane, and survive presenter disposal', async t => {
  t.after(() => state.set('presentationChoices', {}));
  const { pane, streams } = await harness(t, 42);
  state.set('sim', hostState(COLOR));
  state.setPresentationChoice(0, 'images');
  assert.equal(streams.length, 1, 'a renderer index is not the dock identity');
  state.setPresentationChoice(42, 'images');
  assert.equal(streams.length, 2);
  assert.equal(streams[0].signal.aborted, true);
  state.setPresentationChoice(42, 'images');
  assert.equal(streams.length, 3, 'the same choice retries the focused presenter');
  assert.ok(state.get('viewportTransports')[42], 'transport status uses the dock identity');
  pane.dispose();
  assert.deepEqual(state.get('presentationChoices')[42], { method: 'images', request: 2 });
});

test('state polls rebind the actual pane after an AOV change without new capabilities', async t => {
  const { streamUrl, placeholder } = await harness(t);
  assert.equal(new URL(streamUrl()).searchParams.get('id'), COLOR);
  for (const next of [DEPTH, COLOR, DEPTH]) {
    state.set('sim', hostState(next));
    assert.equal(state.get('error'), null);
    assert.equal(new URL(streamUrl()).searchParams.get('id'), next);
    assert.equal(placeholder.hidden, true);
    const subscribed = streamUrl();
    state.set('sim', hostState(next));
    assert.equal(streamUrl(), subscribed, 'unchanged stream must keep its subscription');
  }
});

test('a failed old stream recovers on the next state poll without a reload', async t => {
  const { pane, streamUrl, failStream, placeholder } = await harness(t);
  failStream();
  await new Promise(resolve => setImmediate(resolve));
  assert.equal(placeholder.hidden, false);
  assert.ok(state.get('viewportErrors')[0]);
  state.set('sim', hostState(DEPTH));
  assert.equal(new URL(streamUrl()).searchParams.get('id'), DEPTH);
  assert.equal(placeholder.hidden, true);
  assert.ok(state.get('viewportErrors')[0], 'a subscription alone does not prove frame recovery');
  pane.dispose();
  assert.equal(state.get('viewportErrors')[0], undefined);
});

test('an unbound renderer pane drops its transport failure, as a managed image does', async t => {
  const { pane, failStream } = await harness(t);
  failStream();
  await new Promise(resolve => setImmediate(resolve));
  assert.ok(state.get('viewportErrors')[0]);
  // Closing the session or hiding a managed pane unbinds it; no frame will arrive to clear the failure.
  await pane.bind(null);
  assert.equal(state.get('viewportErrors')[0], undefined);
});

test('a presentation switch keeps the transport failure until a frame, and a pane with no transport drops it', async t => {
  t.after(() => state.set('presentationChoices', {}));
  const { pane, streams, failStream } = await harness(t);
  state.set('sim', hostState(COLOR));
  failStream();
  await new Promise(resolve => setImmediate(resolve));
  assert.ok(state.get('viewportErrors')[0]);
  const subscriptions = streams.length;
  state.setPresentationChoice(0, 'images');
  assert.equal(streams.length, subscriptions + 1, 'the switch re-subscribes');
  assert.ok(state.get('viewportErrors')[0], 'a subscription alone does not prove frame recovery');
  // A poll without the view leaves the stream alone, so only the rebind can say there is none.
  state.set('sim', { streams: {}, scene: { loading: false }, views: [] });
  assert.ok(state.get('viewportErrors')[0]);
  await pane.bind({ ...capabilities, view_streams: [] });
  assert.equal(state.get('viewportErrors')[0], undefined, 'a host with no stream for the pane sends no frame');
});

test('a renderer pane whose stream is withdrawn drops its transport failure', async t => {
  const { failStream } = await harness(t);
  failStream();
  await new Promise(resolve => setImmediate(resolve));
  assert.ok(state.get('viewportErrors')[0]);
  state.set('sim', hostState(null));
  assert.equal(state.get('viewportErrors')[0], undefined, 'no frame will arrive to clear it');
});

test('hidden panes and loading or inactive views do not resubscribe from state polls', async t => {
  const { pane, streamUrl } = await harness(t);
  const subscribed = streamUrl();
  state.set('sim', { ...hostState(DEPTH), scene: { loading: true } });
  assert.equal(streamUrl(), subscribed);
  state.set('sim', hostState(DEPTH, { active: false }));
  assert.equal(streamUrl(), subscribed);
  await pane.bind(null);
  state.set('sim', hostState(DEPTH));
  assert.equal(streamUrl(), undefined);
});

test('an active camera without a stream still loads its AOV dropdown', async t => {
  let now = 5000;
  t.mock.method(performance, 'now', () => now);
  const { fetch } = await harness(t);
  await new Promise(resolve => setImmediate(resolve));
  fetch.mock.resetCalls();
  now += 2000;
  state.set('sim', hostState(null));
  await new Promise(resolve => setImmediate(resolve));
  assert.ok(fetch.mock.calls.some(call => String(call.arguments[0]).includes('/rendervars')));
});

test('a camera without outputs explains why and keeps camera controls available for recovery', async t => {
  t.mock.method(performance, 'now', () => 5000);
  const { pane, streamUrl, placeholder, overlay, camera, fetch } = await harness(t);
  await new Promise(resolve => setImmediate(resolve));
  state.set('sim', hostState(null));
  await new Promise(resolve => setImmediate(resolve));
  assert.match(placeholder.children[0].textContent, /no authored render outputs/i);
  assert.equal(overlay.hidden, false);
  assert.equal(camera.disabled, false);
  pane.setWaiting('Viewport waiting on stream');
  assert.match(placeholder.children[0].textContent, /no authored render outputs/i);
  camera.value = 'view:perspective';
  camera.fire('change');
  await new Promise(resolve => setImmediate(resolve));
  assert.ok(fetch.mock.calls.some(call => String(call.arguments[0]).includes('/world-state:write')
    && JSON.parse(call.arguments[1].body).write[0].update.keys.packed_string.values[0] === '/Free'));
  state.set('sim', hostState(COLOR));
  assert.equal(placeholder.hidden, true);
  assert.equal(new URL(streamUrl()).searchParams.get('id'), COLOR);
});

test('a managed pane hears of renderer explanations, but not of a subscription without frames', async t => {
  t.mock.method(performance, 'now', () => 5000);
  let shown = 0;
  const { pane, failStream } = await harness(t, 0, {}, { onShown: () => shown++ });
  assert.equal(pane.reportsContent, true);
  await new Promise(resolve => setImmediate(resolve));
  assert.equal(shown, 0, 'an attached stream has not shown a frame yet');
  failStream();
  await new Promise(resolve => setImmediate(resolve));
  assert.equal(shown, 1, 'the managed pane must not cover why the stream stopped');
  state.set('sim', hostState(null));
  await new Promise(resolve => setImmediate(resolve));
  assert.equal(shown, 2, 'nor why the camera has no outputs');
});

test('a managed renderer waits again when a poll first offers its stream', async t => {
  let id, poll;
  let viewStreams = [];
  const { streamUrl, failStream, cleanup } = await setupHost(t, {}, (path, options) => {
    if (path === '/managed-viewports/open') {
      id = JSON.parse(options.body).id;
      return Response.json({});
    }
    if (path === '/managed-viewports') return Response.json({ viewports: [
      { id, phase: 'ready', error: null, presentation: { type: 'renderer', view: 0 } },
    ] });
    if (path === '/capabilities') return Response.json(hostCapabilities({ renderer: 'full.rtx', view_streams: viewStreams }));
  });
  t.mock.method(globalThis, 'setTimeout', callback => { poll = callback; return 1; });
  const pane = createManagedViewport(3, { id: 'debug', label: 'Debug' });
  t.after(() => { pane.dispose(); cleanup(); });
  const waiting = pane.element.children[0];
  await new Promise(resolve => setImmediate(resolve));
  const reason = pane.element.children[0].children.find(node => node.className === 'placeholder');
  assert.equal(waiting.hidden, true);
  assert.equal(reason.hidden, false);
  assert.match(reason.children[0].textContent, /no stream for view 1/);
  assert.equal(streamUrl(), undefined);
  await poll();
  assert.equal(waiting.hidden, true, 'the same capability report keeps the explanation visible');
  assert.equal(reason.hidden, false);

  viewStreams = capabilities.view_streams;
  await poll();
  assert.equal(new URL(streamUrl()).searchParams.get('id'), COLOR);
  assert.equal(reason.hidden, true);
  assert.equal(waiting.hidden, false);
  assert.match(waiting.textContent, /Starting Debug/);

  failStream();
  await new Promise(resolve => setImmediate(resolve));
  assert.equal(waiting.hidden, true);
  assert.equal(reason.hidden, false);
  assert.match(reason.children[0].textContent, /stopped delivering frames/);
});

test('unusable outputs display their reason instead of waiting indefinitely', async t => {
  t.mock.method(performance, 'now', () => 5000);
  const { placeholder, overlay, fetch } = await harness(t);
  await new Promise(resolve => setImmediate(resolve));
  fetch.mock.mockImplementation(async () => new Response(JSON.stringify(renderVars({ vars: [renderVar({
    name: 'DepthSD', selectable: false, unsupported_reason: 'The renderer has not produced this output',
  })] }))));
  state.set('sim', hostState(null));
  await new Promise(resolve => setImmediate(resolve));
  assert.match(placeholder.children[0].textContent, /No usable render outputs/);
  assert.match(placeholder.children[0].textContent, /not produced/);
  assert.match(placeholder.children[0].textContent, /Choose another camera/);
  assert.equal(overlay.hidden, false);
});

test('output discovery errors are visible in a viewport without a stream', async t => {
  t.mock.method(performance, 'now', () => 5000);
  const { placeholder, fetch } = await harness(t);
  await new Promise(resolve => setImmediate(resolve));
  fetch.mock.mockImplementation(async () => { throw new Error('Host connection lost'); });
  state.set('sim', hostState(null));
  await new Promise(resolve => setImmediate(resolve));
  assert.match(placeholder.children[0].textContent, /Unable to display this camera: Host connection lost/);
});

test('host failures show the actual error and are not hidden by subsequent state polls', async t => {
  const { pane, image, placeholder } = await harness(t);
  const failed = { ...hostState(COLOR), failure: 'RenderProduct camera could not be resolved' };
  state.set('sim', failed);
  state.set('sim', { ...failed });
  pane.setWaiting('Viewport waiting on stream');
  assert.equal(placeholder.hidden, false);
  assert.equal(image.hidden, true);
  assert.match(placeholder.children[0].textContent, /Rendering stopped: RenderProduct camera could not be resolved/);
  assert.match(placeholder.children[0].textContent, /Press Stop to reset the simulation/);
  state.set('sim', hostState(COLOR));
  assert.equal(placeholder.hidden, true);
});

test('the renderer menu keeps same-named modes of different renderers apart and names the renderer', async t => {
  const { rendererSelect, fetch } = await harness(t);
  state.set('sim', hostState(COLOR, { renderer: renderer({ modes: SAME_NAMED_MODES, current: 'Lit', renderer: 'lite.gl' }) }));
  const [opengl, ovrtx] = rendererSelect.children;
  assert.deepEqual([opengl.textContent, ovrtx.textContent], ['Lit (lite.gl)', 'Lit (full.rtx)']);
  assert.notEqual(opengl.value, ovrtx.value);
  assert.equal(rendererSelect.value, opengl.value);
  assert.equal(rendererSelect.disabled, false);
  rendererSelect.value = ovrtx.value;
  await rendererSelect.fire('change');
  const posts = fetch.mock.calls.filter(call => new URL(call.arguments[0]).pathname === '/renderer');
  assert.deepEqual(posts.map(call => JSON.parse(call.arguments[1].body)), [{ mode: 'Lit', renderer: 'full.rtx' }]);
  assert.equal(state.get('error'), null);
  // While the switch runs, the menu keeps both modes, shows the requested one of the named renderer, and waits.
  assert.deepEqual(rendererSelect.children.map(option => option.value), [opengl.value, ovrtx.value]);
  assert.equal(rendererSelect.hidden, false);
  assert.equal(rendererSelect.value, ovrtx.value);
  assert.equal(rendererSelect.disabled, true);
  // Once the host reports the switch as done, the menu is available again on the new mode.
  state.set('sim', hostState(COLOR, { renderer: renderer({ modes: SAME_NAMED_MODES, current: 'Lit', renderer: 'full.rtx' }) }));
  assert.equal(rendererSelect.value, ovrtx.value);
  assert.equal(rendererSelect.disabled, false);
});

test('the camera selector hint follows the navigation lock when switching cameras on viewport color', async t => {
  const report = cameras({ available: ['/World/Camera'] });
  const { camera, lock } = await harness(t, 0, report);
  await new Promise(resolve => setImmediate(resolve));
  state.set('sim', hostState(COLOR, { cameras: { ...report } }));
  assert.equal(lock.hidden, true);
  assert.match(camera.title, /Bind a scene camera to lock its navigation/);

  for (const [choice, active] of [['camera:/World/Camera', '/World/Camera'], ['view:perspective', '/Free']]) {
    camera.value = choice;
    camera.fire('change');
    await new Promise(resolve => setImmediate(resolve));
    assert.equal(report.active, active);
    state.set('sim', hostState(COLOR, { cameras: { ...report } }));
    assert.equal(lock.hidden, active === report.free);
    assert.match(camera.title, lock.hidden ? /Bind a scene camera to lock its navigation/ : /Choose another scene camera/);
  }
});

test('authored output keeps the lock button available to unlock navigation', async t => {
  const { camera, lock, fetch } = await harness(t, 0, { active: '/World/Camera' });
  await new Promise(resolve => setImmediate(resolve));
  state.set('sim', hostState(DEPTH));
  await new Promise(resolve => setImmediate(resolve));
  assert.equal(lock.disabled, false);
  assert.match(camera.title, /Choose another scene camera/);
  await lock.fire('click');
  assert.equal(fetch.mock.calls.some(call => new URL(call.arguments[0]).pathname === '/camera'
    && call.arguments[1]?.method === 'POST'), false);
  assert.match(lock.title, /Navigation unlocked/);
});

test('the renderer menu marks modes that restart the simulation and says which switches reload the world', async t => {
  const { rendererSelect } = await harness(t);
  const modes = [
    { mode: 'Lit', renderer: 'lite.gl', label: 'Lit (lite.gl)', loaded: true },
    { mode: 'Lit', renderer: 'full.rtx', label: 'Lit (full.rtx)', loaded: false },
  ];
  state.set('sim', hostState(COLOR, { renderer: renderer({ modes, current: 'Lit', renderer: 'lite.gl' }) }));
  assert.deepEqual(rendererSelect.children.map(option => option.textContent), [
    'Lit (lite.gl)',
    'Lit (full.rtx) (restarts simulation)',
  ]);
  assert.equal(rendererSelect.title, 'Renderer: Lit (lite.gl)');
  const switching = { modes, current: 'Lit', renderer: 'lite.gl', requested: 'Lit', requested_renderer: 'full.rtx', pending: true };
  state.set('sim', hostState(COLOR, { renderer: renderer({ ...switching, phase: 'loading' }) }));
  assert.equal(rendererSelect.title, 'Loading Lit (full.rtx); the simulation restarts');
  state.set('sim', hostState(COLOR, { renderer: renderer({ ...switching, phase: 'preparing' }) }));
  assert.equal(rendererSelect.title, 'Preparing Lit (full.rtx); current pixels remain visible');
});
