// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import { connection, capabilities } from '../helpers/host-fixtures.ts';

import assert from 'node:assert/strict';
import { test } from 'node:test';
import { createViewportPresenter, presentationUrl, registerViewportPresenter } from '../../dist/renderer/viewport-presenters.js';
import * as api from '../../dist/renderer/api.js';
import * as state from '../../dist/renderer/state.js';
import {
  create as createManagedViewport,
  SLOW_START_MS,
  startingText,
} from '../../dist/renderer/panes/managed-viewport.js';

test('sources select trusted presenters without supplying executable code', async () => {
  const descriptor = { type: 'test-renderer', resource: 'frame' };
  registerViewportPresenter('test-renderer', (description, context) => ({ description, context }));
  assert.deepEqual(await createViewportPresenter(descriptor, { focusIndex: 17 }), {
    description: descriptor, context: { focusIndex: 17 },
  });
  assert.throws(() => registerViewportPresenter('test-renderer', () => {}), /already/);
  await assert.rejects(() => createViewportPresenter({ type: 'not-installed' }), /Unsupported/);
});

test('media URLs are local and never inherit arbitrary protocols or credentials', () => {
  assert.equal(presentationUrl('/frame?id=x', 'http://127.0.0.1:8214'), 'http://127.0.0.1:8214/frame?id=x');
  for (const value of ['javascript:alert(1)', 'file:///tmp/x', 'https://example.com',
    '//example.com/x', 'http://user:secret@127.0.0.1:8080']) {
    assert.throws(() => presentationUrl(value, 'http://127.0.0.1:8214'), /local/);
  }
});

function element() {
  return {
    children: [], attributes: {}, classList: { toggle() {} },
    addEventListener() {},
    append(...children) { this.children.push(...children); },
    replaceChildren(...children) { this.children = children; },
    setAttribute(name, value) { this.attributes[name] = value; },
    removeAttribute(name) { delete this.attributes[name]; },
  };
}

test('a pending open keeps its waiting clock running and closing releases the clock and subscription', async t => {
  let now = 0, tick, cleared = false;
  t.mock.method(performance, 'now', () => now);
  t.mock.method(globalThis, 'setInterval', callback => { tick = callback; return 123; });
  t.mock.method(globalThis, 'clearInterval', id => { assert.equal(id, 123); cleared = true; });
  const oldDocument = globalThis.document;
  const oldResize = globalThis.ResizeObserver;
  const oldFetch = globalThis.fetch;
  globalThis.document = { createElement: element };
  globalThis.ResizeObserver = class { observe() {} disconnect() {} };
  let release;
  const delayed = new Promise(resolve => { release = resolve; });
  const calls = [];
  globalThis.fetch = async (url, options) => {
    const path = new URL(url).pathname;
    const body = options.body ? JSON.parse(options.body) : null;
    calls.push({ path, body });
    if (path === '/managed-viewports/open') await delayed;
    return { ok: true, text: async () => JSON.stringify(path === '/connect' ? connection({ session_id: 'owner' }) : {}) };
  };
  try {
    api.configure('http://127.0.0.1:8214', 'token');
    await api.connect();
    const pane = createManagedViewport(12, { id: 'debug', label: 'Debug' });
    now = 35_000;
    tick();
    assert.match(pane.element.children[0].textContent, /35 s.*first launch/);
    pane.dispose();
    assert.equal(cleared, true);
    release();
    await new Promise(resolve => setImmediate(resolve));
    const opened = calls.find(call => call.path === '/managed-viewports/open');
    const closed = calls.find(call => call.path === '/managed-viewports/close');
    assert.equal(closed.body.id, opened.body.id);
    assert.equal(calls.some(call => call.path === '/managed-viewports/update'), false);
  } finally {
    api.disconnect();
    globalThis.document = oldDocument;
    globalThis.ResizeObserver = oldResize;
    globalThis.fetch = oldFetch;
  }
});

test('the waiting clock shows the host startup phase only while the host is starting', async t => {
  let now = 0, tick;
  t.mock.method(performance, 'now', () => now);
  t.mock.method(globalThis, 'setInterval', callback => { tick = callback; return 7; });
  t.mock.method(globalThis, 'clearInterval', () => {});
  const oldDocument = globalThis.document;
  const oldResize = globalThis.ResizeObserver;
  const oldFetch = globalThis.fetch;
  const oldHost = state.get('host');
  let pane;
  globalThis.document = { createElement: element };
  globalThis.ResizeObserver = class { observe() {} disconnect() {} };
  globalThis.fetch = async url => new URL(url).pathname === '/connect'
    ? { ok: true, text: async () => JSON.stringify(connection({ session_id: 'owner' })) }
    : new Promise(() => {});
  try {
    api.configure('http://127.0.0.1:8214', 'token');
    await api.connect();
    state.set('host', { status: 'starting', detail: 'STARTUP world: loading extensions' });
    pane = createManagedViewport(3, { id: 'debug', label: 'Debug' });
    const placeholder = pane.element.children[0];
    pane.setWaiting('STARTUP world: loading extensions');
    now = 2_000;
    tick();
    assert.equal(placeholder.textContent, 'STARTUP world: loading extensions 2 s');
    // Other statuses carry details too, such as a supervisor's exit code; only a startup phase is shown.
    state.set('host', { status: 'failed', detail: 'exit=1 signal=null' });
    now = 3_000;
    tick();
    assert.equal(placeholder.textContent, 'Starting Debug… 3 s');
  } finally {
    pane?.dispose();
    state.set('host', oldHost);
    api.disconnect();
    globalThis.document = oldDocument;
    globalThis.ResizeObserver = oldResize;
    globalThis.fetch = oldFetch;
  }
});

test('embedded presenters are sandboxed and do not receive the authoring session', async () => {
  const oldDocument = globalThis.document;
  globalThis.document = { createElement: element };
  try {
    api.configure('http://127.0.0.1:8214', 'secret');
    const presenter = await createViewportPresenter({ type: 'embedded', url: 'http://127.0.0.1:8080' });
    presenter.bind({});
    assert.equal(presenter.element.src, 'http://127.0.0.1:8080/');
    assert.equal(presenter.element.attributes.sandbox, 'allow-scripts allow-same-origin');
    assert.equal(presenter.element.referrerPolicy, 'no-referrer');
    presenter.dispose();
    assert.equal(presenter.element.src, 'about:blank');
  } finally {
    globalThis.document = oldDocument;
  }
});

test('both renderer backends use the shared renderer presenter', async () => {
  for (const renderer of ['lite.gl', 'full.rtx']) {
    await assert.rejects(() => createViewportPresenter({ type: 'renderer', renderer, view: -1 }),
      /renderer presentation.view/);
  }
});

test('managed panes pause for scene reload and restore their visibility demand', async () => {
  const saved = { document: globalThis.document, ResizeObserver: globalThis.ResizeObserver,
    fetch: globalThis.fetch, setTimeout: globalThis.setTimeout, clearTimeout: globalThis.clearTimeout };
  const timers = [];
  globalThis.document = { createElement: element };
  globalThis.ResizeObserver = class { observe() {} disconnect() {} };
  globalThis.setTimeout = callback => { timers.push(callback); return callback; };
  globalThis.clearTimeout = callback => { const i = timers.indexOf(callback); if (i >= 0) timers.splice(i, 1); };
  const binds = [], demands = [];
  let view = null, opens = 0, closes = 0, renewals = 0, renewalError = null, pane;
  registerViewportPresenter('reload-test', () => ({ element: element(),
    bind: async value => { binds.push(value); }, dispose() {} }));
  globalThis.fetch = async (url, options = {}) => {
    const path = new URL(url).pathname;
    const body = options.body ? JSON.parse(options.body) : null;
    let result = {};
    if (path === '/connect') result = connection({ session_id: 'owner' });
    if (path === '/capabilities') result = capabilities();
    if (path === '/managed-viewports/open') {
      opens += 1;
      view = { id: body.id, phase: 'ready', error: null, presentation: { type: 'reload-test' } };
    }
    if (path === '/managed-viewports/update') demands.push(body);
    if (path === '/managed-viewports') {
      renewals++;
      if (renewalError) {
        const error = { code: renewalError, message: 'renewal refused' };
        return { ok: false, status: renewalError === 'unknown_session' ? 404 : 500,
          text: async () => JSON.stringify(error) };
      }
      result = { viewports: view ? [view] : [] };
    }
    if (path === '/managed-viewports/close') closes += 1;
    return { ok: true, text: async () => JSON.stringify(result) };
  };
  const flush = () => new Promise(resolve => setImmediate(resolve));
  const tick = async () => { const callback = timers.shift(); assert.ok(callback); await callback(); await flush(); };
  try {
    api.configure('http://127.0.0.1:8214', 'token');
    await api.connect();
    state.setPresentationChoice(14, 'webrtc');
    const choice = state.get('presentationChoices')[14];
    state.set('scene', { loading: true });
    pane = createManagedViewport(14, { id: 'debug', label: 'Debug' });
    await flush();
    assert.equal(opens, 0);
    assert.equal(renewals, 0);
    state.set('scene', { loading: false });
    await tick();
    assert.equal(opens, 1);
    assert.equal(demands.at(-1).visible, true);
    assert.ok(binds.at(-1));
    view.presentation = { type: 'reload-test', revision: 2 };
    await tick();
    assert.equal(state.get('presentationChoices')[14], choice, 'a presenter swap preserves the request counter');
    pane.setVisible(false);
    await flush();
    assert.equal(demands.at(-1).visible, false);
    assert.equal(binds.at(-1), null);
    state.set('scene', { loading: true });
    const beforeReload = renewals;
    await tick();
    await tick();
    assert.equal(renewals, beforeReload + 2, 'keep the open pane leased throughout a long reload');
    assert.equal(opens, 1);
    // Renewal during a load is best effort: a refused renewal neither fails the pane nor stops renewing.
    renewalError = 'INTERNAL';
    await tick();
    assert.equal(renewals, beforeReload + 3);
    assert.notEqual(state.get('managedViewportStatus')[14].phase, 'failed');
    // A lost session clears the client's session, so the next renewal throws before it sends a request.
    renewalError = 'unknown_session';
    await tick();
    renewalError = null;
    assert.equal(renewals, beforeReload + 4);
    await tick();
    assert.equal(renewals, beforeReload + 4, 'no renewal is sent without a session');
    assert.notEqual(state.get('managedViewportStatus')[14].phase, 'failed');
    await api.connect();
    await tick();
    assert.equal(renewals, beforeReload + 5);
    view = null;
    await tick();
    assert.equal(opens, 1);
    state.set('scene', { loading: false });
    await tick();
    await tick();
    assert.equal(opens, 2);
    assert.equal(demands.at(-1).visible, false);
    pane.setVisible(true);
    await flush();
    await tick();
    assert.equal(demands.at(-1).visible, true);
    assert.ok(binds.at(-1));
    pane.dispose();
    pane = null;
    assert.equal(state.get('presentationChoices')[14], undefined, 'the owning pane clears its preference');
    await flush();
    assert.equal(closes, 1);
    assert.equal(timers.length, 0);
  } finally {
    pane?.dispose();
    state.set('scene', null);
    state.set('presentationChoices', {});
    api.disconnect();
    Object.assign(globalThis, saved);
  }
});

test('a refresh error while content is shown clears once the source answers again', async t => {
  let now = 0, clock;
  t.mock.method(performance, 'now', () => now);
  t.mock.method(globalThis, 'setInterval', callback => { clock = callback; return 1; });
  t.mock.method(globalThis, 'clearInterval', () => {});
  const saved = { document: globalThis.document, ResizeObserver: globalThis.ResizeObserver,
    fetch: globalThis.fetch, setTimeout: globalThis.setTimeout, clearTimeout: globalThis.clearTimeout };
  const timers = [];
  globalThis.document = { createElement: element };
  globalThis.ResizeObserver = class { observe() {} disconnect() {} };
  globalThis.setTimeout = callback => { timers.push(callback); return callback; };
  globalThis.clearTimeout = callback => { const i = timers.indexOf(callback); if (i >= 0) timers.splice(i, 1); };
  let view, frame, pane, broken = false;
  registerViewportPresenter('recovery-test', (_, context) => {
    frame = context.onShown;
    return { element: element(), reportsContent: true, bind: async () => {}, dispose() {} };
  });
  globalThis.fetch = async (url, options = {}) => {
    const path = new URL(url).pathname;
    const body = options.body ? JSON.parse(options.body) : null;
    if (path === '/managed-viewports' && broken) {
      return { ok: false, status: 503, text: async () => JSON.stringify({ code: 'unavailable', message: 'busy' }) };
    }
    let result = {};
    if (path === '/connect') result = connection({ session_id: 'owner' });
    if (path === '/capabilities') result = capabilities();
    if (path === '/managed-viewports/open') view = { id: body.id, phase: 'ready', error: null, presentation: { type: 'recovery-test' } };
    if (path === '/managed-viewports') result = { viewports: [view] };
    return { ok: true, text: async () => JSON.stringify(result) };
  };
  const flush = () => new Promise(resolve => setImmediate(resolve));
  try {
    api.configure('http://127.0.0.1:8214', 'token');
    await api.connect();
    pane = createManagedViewport(17, { id: 'debug', label: 'Debug' });
    const placeholder = pane.element.children[0];
    await flush();
    frame();
    assert.equal(placeholder.hidden, true);
    broken = true;
    await timers.shift()();
    await flush();
    assert.match(placeholder.textContent, /^Debug: .*busy/);
    assert.equal(placeholder.hidden, false);
    broken = false;
    await timers.shift()();
    await flush();
    assert.equal(placeholder.hidden, true, 'the shown content is visible again');
    // A later release must wait and count again rather than keep the old error.
    now = 10_000;
    await pane.bind(null);
    assert.equal(placeholder.hidden, false);
    now = 12_000;
    clock();
    assert.equal(placeholder.textContent, 'Starting Debug… 2 s');
  } finally {
    pane?.dispose();
    api.disconnect();
    Object.assign(globalThis, saved);
  }
});

test('replacing a presenter restarts the waiting clock only if it was showing content', async t => {
  let now = 0, clock;
  t.mock.method(performance, 'now', () => now);
  t.mock.method(globalThis, 'setInterval', callback => { clock = callback; return 1; });
  t.mock.method(globalThis, 'clearInterval', () => {});
  const saved = { document: globalThis.document, ResizeObserver: globalThis.ResizeObserver,
    fetch: globalThis.fetch, setTimeout: globalThis.setTimeout, clearTimeout: globalThis.clearTimeout };
  const timers = [];
  globalThis.document = { createElement: element };
  globalThis.ResizeObserver = class { observe() {} disconnect() {} };
  globalThis.setTimeout = callback => { timers.push(callback); return callback; };
  globalThis.clearTimeout = callback => { const i = timers.indexOf(callback); if (i >= 0) timers.splice(i, 1); };
  // A presenter without `reportsContent` shows its content as soon as it is bound.
  registerViewportPresenter('plain-replace-test', () => ({ element: element(), bind: async () => {}, dispose() {} }));
  for (const type of ['reporting-replace-test', 'reporting-replace-test-2']) {
    registerViewportPresenter(type, () => ({ element: element(), reportsContent: true, bind: async () => {}, dispose() {} }));
  }
  let view, pane;
  globalThis.fetch = async (url, options = {}) => {
    const path = new URL(url).pathname;
    const body = options.body ? JSON.parse(options.body) : null;
    let result = {};
    if (path === '/connect') result = connection({ session_id: 'owner' });
    if (path === '/capabilities') result = capabilities();
    if (path === '/managed-viewports/open') view = { id: body.id, phase: 'ready', error: null, presentation: { type: 'plain-replace-test' } };
    if (path === '/managed-viewports') result = { viewports: [view] };
    return { ok: true, text: async () => JSON.stringify(result) };
  };
  const flush = () => new Promise(resolve => setImmediate(resolve));
  try {
    api.configure('http://127.0.0.1:8214', 'token');
    await api.connect();
    pane = createManagedViewport(18, { id: 'debug', label: 'Debug' });
    const placeholder = pane.element.children[0];
    await flush();
    assert.equal(placeholder.hidden, true);
    now = 600_000;
    view = { ...view, presentation: { type: 'reporting-replace-test' } };
    await timers.shift()();
    await flush();
    assert.equal(placeholder.hidden, false, 'the new presenter waits for its first frame');
    now = 601_000;
    clock();
    assert.equal(placeholder.textContent, 'Starting Debug… 1 s');
    // Replacing a presenter that is still waiting continues the same wait.
    now = 620_000;
    view = { ...view, presentation: { type: 'reporting-replace-test-2' } };
    await timers.shift()();
    await flush();
    now = 621_000;
    clock();
    assert.equal(placeholder.textContent, 'Starting Debug… 21 s');
  } finally {
    pane?.dispose();
    api.disconnect();
    Object.assign(globalThis, saved);
  }
});

test('a bound presenter keeps the waiting clock until it reports its first frame', async t => {
  let now = 0, clock;
  t.mock.method(performance, 'now', () => now);
  t.mock.method(globalThis, 'setInterval', callback => { clock = callback; return 1; });
  t.mock.method(globalThis, 'clearInterval', () => {});
  const saved = { document: globalThis.document, ResizeObserver: globalThis.ResizeObserver,
    fetch: globalThis.fetch, setTimeout: globalThis.setTimeout, clearTimeout: globalThis.clearTimeout };
  const timers = [];
  globalThis.document = { createElement: element };
  globalThis.ResizeObserver = class { observe() {} disconnect() {} };
  globalThis.setTimeout = callback => { timers.push(callback); return callback; };
  globalThis.clearTimeout = callback => { const i = timers.indexOf(callback); if (i >= 0) timers.splice(i, 1); };
  let view, frame, bound = 0, pane;
  registerViewportPresenter('first-frame-test', (_, context) => {
    frame = context.onShown;
    return { element: element(), reportsContent: true, bind: async value => { if (value) bound++; }, dispose() {} };
  });
  globalThis.fetch = async (url, options = {}) => {
    const path = new URL(url).pathname;
    const body = options.body ? JSON.parse(options.body) : null;
    let result = {};
    if (path === '/connect') result = connection({ session_id: 'owner' });
    if (path === '/capabilities') result = capabilities();
    if (path === '/managed-viewports/open') view = { id: body.id, phase: 'ready', error: null, presentation: { type: 'first-frame-test' } };
    if (path === '/managed-viewports') result = { viewports: [view] };
    return { ok: true, text: async () => JSON.stringify(result) };
  };
  const flush = () => new Promise(resolve => setImmediate(resolve));
  try {
    api.configure('http://127.0.0.1:8214', 'token');
    await api.connect();
    pane = createManagedViewport(16, { id: 'debug', label: 'Debug' });
    const placeholder = pane.element.children[0];
    await flush();
    assert.equal(bound, 1);
    // Binding only starts the presenter's reads; the pane still waits and counts.
    assert.equal(placeholder.hidden, false);
    now = 35_000;
    clock();
    assert.match(placeholder.textContent, /^Starting Debug… 35 s\. The first launch compiles/);
    await timers.shift()();
    await flush();
    assert.equal(placeholder.hidden, false, 'a later refresh does not hide the wait before a frame');
    frame();
    assert.equal(placeholder.hidden, true);
    now = 40_000;
    clock();
    await timers.shift()();
    await flush();
    assert.equal(placeholder.hidden, true);
    assert.match(placeholder.textContent, /35 s/, 'the clock stops once a frame is shown');

    state.set('scene', { loading: true });
    await pane.bind(null);
    assert.equal(placeholder.hidden, false, 'releasing a binding shows the wait immediately');
    assert.equal(placeholder.textContent, 'Loading scene…');
    now = 45_000;
    clock();
    assert.equal(placeholder.textContent, 'Loading scene… 5 s');
    state.set('scene', { loading: false });
    await pane.bind(capabilities());
    await timers.shift()();
    await flush();
    assert.equal(placeholder.hidden, false, 'reusing the presenter waits for new content');
    assert.equal(placeholder.textContent, 'Starting Debug… 5 s', 'binding preserves the scene loading wait');
    now = 75_000;
    clock();
    assert.match(placeholder.textContent, /^Starting Debug… 35 s\. The first launch compiles/);
    frame();
    assert.equal(placeholder.hidden, true);

    pane.setVisible(false);
    await flush();
    now = 175_000;
    pane.setVisible(true);
    await timers.shift()();
    await flush();
    clock();
    assert.equal(placeholder.hidden, false, 'revealing a released presenter waits for new content');
    assert.equal(placeholder.textContent, 'Starting Debug…', 'time behind a tab is not counted as a wait');
    now = 180_000;
    clock();
    assert.equal(placeholder.textContent, 'Starting Debug… 5 s');
    frame();
    assert.equal(placeholder.hidden, true);
  } finally {
    pane?.dispose();
    state.set('scene', null);
    api.disconnect();
    Object.assign(globalThis, saved);
  }
});

test('closing while a presenter loads disposes the late result without binding it', async () => {
  const saved = { document: globalThis.document, ResizeObserver: globalThis.ResizeObserver, fetch: globalThis.fetch };
  globalThis.document = { createElement: element };
  globalThis.ResizeObserver = class { observe() {} disconnect() {} };
  let release, started, pane, view, disposed = 0, bound = 0;
  const loading = new Promise(resolve => { started = resolve; });
  const delayed = new Promise(resolve => { release = resolve; });
  registerViewportPresenter('delayed-test', async () => {
    started();
    await delayed;
    return { element: element(), bind() { bound++; }, dispose() { disposed++; } };
  });
  globalThis.fetch = async (url, options = {}) => {
    const path = new URL(url).pathname;
    const body = options.body ? JSON.parse(options.body) : null;
    let result = {};
    if (path === '/connect') result = connection({ session_id: 'owner' });
    if (path === '/capabilities') result = capabilities();
    if (path === '/managed-viewports/open') view = { id: body.id, phase: 'ready', error: null, presentation: { type: 'delayed-test' } };
    if (path === '/managed-viewports') result = { viewports: [view] };
    return { ok: true, text: async () => JSON.stringify(result) };
  };
  try {
    api.configure('http://127.0.0.1:8214', 'token');
    await api.connect();
    state.setPresentationChoice(15, 'images');
    pane = createManagedViewport(15, { id: 'debug', label: 'Debug' });
    await loading;
    pane.dispose();
    pane = null;
    release();
    await new Promise(resolve => setImmediate(resolve));
    assert.equal(disposed, 1);
    assert.equal(bound, 0);
    assert.equal(state.get('presentationChoices')[15], undefined, 'a late presenter cannot restore a closed pane choice');
  } finally {
    release();
    pane?.dispose();
    api.disconnect();
    Object.assign(globalThis, saved);
  }
});

test('a pane waiting for its first frame shows its phase and how long it has waited', () => {
  assert.equal(startingText('Viewport 1', false, 400), 'Starting Viewport 1…');
  assert.equal(startingText('Viewport 1', false, 12_700), 'Starting Viewport 1… 12 s');
  assert.equal(startingText('Viewport 1', true, 3_000), 'Loading scene… 3 s');
  assert.equal(startingText('Viewport 1', false, 2_000, 'STARTUP world: loading extensions'),
    'STARTUP world: loading extensions 2 s');
  assert.equal(startingText('Viewport 1', true, 2_000, 'STARTUP world'), 'Loading scene… 2 s');
  // Past the threshold a cold start explains itself instead of looking hung.
  assert.match(startingText('Viewport 1', false, SLOW_START_MS), /^Starting Viewport 1… 30 s\. The first launch compiles/);
});
