// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// Focused viewport renderer and transport status.

import test from 'node:test';
import assert from 'node:assert/strict';

import { describeHostLatency, describeHostStatus, describeViewportTransport } from '../../dist/renderer/panes/statusbar.js';
import { renderer, simulation } from '../helpers/host-fixtures.ts';

const MODES = [{ mode: 'Fast', label: 'Fast mode' }, { mode: 'Slow', label: 'Slow mode' }];

test('Image stream status names the codec the host published', () => {
  const { text, level } = describeViewportTransport({ method: 'framed-images', encoding: 'jpeg' }, 0);
  assert.equal(text, 'viewport 1: JPEG');
  assert.equal(level, 'ok');
  assert.equal(describeViewportTransport({ method: 'framed-images', encoding: 'png' }, 2).text,
    'viewport 3: PNG');
  assert.equal(describeViewportTransport({ method: 'framed-images', encoding: null }, 0).text,
    'viewport 1: image stream');
});

test('a viewport with no displayed transport says that it is waiting', () => {
  assert.equal(describeViewportTransport({ method: 'waiting', encoding: null }, 0).text,
    'viewport 1: waiting for stream…');
  assert.equal(describeViewportTransport(null, 0).text, 'viewport 1: —');
});

test('a token the host did not label is shown as is', () => {
  const { text } = describeViewportTransport(
    { method: 'framed-images', encoding: 'jpeg' }, 0, { current: 'Anything', pending: false });
  assert.equal(text, 'viewport 1: Anything · JPEG');
});

test('viewport status names both renderer and transport, using the host labels', () => {
  const { text, level } = describeViewportTransport(
    { method: 'framed-images', encoding: 'jpeg' }, 0, { current: 'Fast', pending: false, modes: MODES });
  assert.equal(text, 'viewport 1: Fast mode · JPEG');
  assert.equal(level, 'ok');
});

test('a pending renderer is named while the old picture remains visible', () => {
  const { text, level } = describeViewportTransport(
    { method: 'framed-images', encoding: 'jpeg' }, 1,
    { current: 'Fast', requested: 'Slow', pending: true, phase: 'preparing', modes: MODES });
  assert.equal(text, 'viewport 2: preparing Slow mode · JPEG');
  assert.equal(level, 'warn');
  const loading = describeViewportTransport(
    { method: 'framed-images', encoding: 'jpeg' }, 1,
    { current: 'Fast', requested: 'Slow', pending: true, phase: 'loading', modes: MODES });
  assert.equal(loading.text, 'viewport 2: loading Slow mode · JPEG');
});


test('video and native textures report their active presentation', () => {
  assert.equal(describeViewportTransport({ method: 'webrtc', encoding: 'h264' }).text, 'viewport 1: H264');
  assert.equal(describeViewportTransport({ method: 'shared_gpu', encoding: 'rgba' }).text, 'viewport 1: GPU texture');
});

test('host RTT shows measured responses without mixing client and server clocks', () => {
  assert.equal(describeHostLatency(null, 0), 'Host RTT: —');
  assert.equal(describeHostLatency({ roundTripMs: 38.6, pendingSince: null }, 9000), 'Host RTT: 39 ms');
  assert.equal(describeHostLatency({ roundTripMs: 0.2, pendingSince: null }, 9000), 'Host RTT: 0 ms');
});

test('slow requests replace the old RTT with elapsed waiting time', () => {
  const pending = { roundTripMs: 20, pendingSince: 0 };
  assert.equal(describeHostLatency(pending, 500), 'Host RTT: 20 ms');
  assert.equal(describeHostLatency(pending, 2500), 'Host RTT: waiting 2.5 s');
  assert.equal(describeHostLatency({ pendingSince: 0 }, 2500), 'Host RTT: waiting 2.5 s');
  assert.equal(describeHostLatency(null, 2500), 'Host RTT: —');
});

test('closing the first pane preserves status updates for the second pane', async t => {
  t.mock.method(globalThis, 'setInterval', () => 0);
  const state = await import('../../dist/renderer/state.js');
  const { mount } = await import('../../dist/renderer/panes/statusbar.js');
  const nodes = new Map();
  mount({ getElementById(id) {
    if (!nodes.has(id)) nodes.set(id, { setAttribute() {}, removeAttribute() {}, addEventListener() {} });
    return nodes.get(id);
  } });
  state.set('focusedView', 1);
  state.set('viewportTransports', { 1: { method: 'framed-images', encoding: 'jpeg' } });
  assert.doesNotThrow(() => state.set('sim', simulation({ views: [null, { renderer: renderer({ current: 'Fast' }) }] })));
  assert.match(nodes.get('transport-chip').textContent, /viewport 2:.*JPEG/);
});

test('the status bar labels a mode with the renderer that offers it, also while switching to it', () => {
  const modes = [
    { mode: 'Lit', renderer: 'lite.gl', label: 'Lit (lite.gl)' },
    { mode: 'Lit', renderer: 'full.rtx', label: 'Lit (full.rtx)' },
  ];
  const transport = { method: 'framed-images', encoding: 'jpeg' };
  const current = renderer({ modes, current: 'Lit', renderer: 'full.rtx' });
  assert.equal(describeViewportTransport(transport, 0, current).text, 'viewport 1: Lit (full.rtx) · JPEG');
  const switching = renderer({
    modes, current: 'Lit', renderer: 'lite.gl', requested: 'Lit', requested_renderer: 'full.rtx', pending: true,
  });
  assert.equal(describeViewportTransport(transport, 0, switching).text, 'viewport 1: preparing Lit (full.rtx) · JPEG');
});

test('a ready host reports what keeps the viewer from working instead of ready', () => {
  const ready = { status: 'ready', detail: '' };
  const scene = { path: '/s.usda', loading: false, error: null };
  assert.deepEqual(describeHostStatus(ready), { text: 'host: ready', status: 'ready', reason: '' });
  assert.deepEqual(describeHostStatus(ready, { refusal: 'Open the client URL the host printed.' }), {
    text: 'host: refused this page', status: 'failed', reason: 'Open the client URL the host printed.',
  });
  const failed = describeHostStatus(ready, { sim: { failure: 'Transform publication failed', scene } });
  assert.equal(failed.text, 'host: simulation failed');
  assert.match(failed.reason, /Press Stop/);
  assert.equal(describeHostStatus(ready, { sim: { failure: null, scene: { ...scene, error: 'no such file' } } }).text,
    'host: scene failed to open');
  assert.equal(describeHostStatus(ready, { managed: { 0: { label: 'Viewport 1', phase: 'failed' } } }).text,
    'host: Viewport 1 failed');
  assert.equal(describeHostStatus(ready, { managed: { 0: { label: 'Viewport 1', phase: 'starting' } } }).text,
    'host: ready');
});

test('supervision states other than ready keep their own label', () => {
  assert.deepEqual(describeHostStatus({ status: 'starting', detail: 'STARTUP world' }, { refusal: 'x' }), {
    text: 'host: starting (STARTUP world)', status: 'starting', reason: '',
  });
});


test('a transport failure changes the host chip and a frame clears it; a failed renderer switch does not', async t => {
  t.mock.method(globalThis, 'setInterval', () => 0);
  const state = await import('../../dist/renderer/state.js');
  const { mount } = await import('../../dist/renderer/panes/statusbar.js');
  const nodes = new Map();
  mount({ getElementById(id) {
    if (!nodes.has(id)) nodes.set(id, { setAttribute() {}, removeAttribute() {}, addEventListener() {} });
    return nodes.get(id);
  } });
  state.set('host', { status: 'ready', detail: '' });
  const sim = error => simulation({ views: [{ index: 2, active: true, renderer: renderer({ error }) }] });
  // The host reports a failed switch on the view while it keeps rendering the previous mode.
  state.set('sim', sim('RTX - Interactive could not be loaded'));
  assert.equal(nodes.get('host-status').textContent, 'host: ready');
  state.set('sim', sim(null));
  state.setViewportError(7, 'connection lost');
  assert.equal(nodes.get('host-status').textContent, 'host: viewport 8 failed');
  assert.equal(nodes.get('host-status').title, 'connection lost');
  state.setViewportError(7, null);
  assert.equal(nodes.get('host-status').textContent, 'host: ready');
});
