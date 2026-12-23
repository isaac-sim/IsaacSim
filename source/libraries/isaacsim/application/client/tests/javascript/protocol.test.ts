// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import { present, editError } from '../helpers/assertions.ts';
import test from 'node:test';
import assert from 'node:assert/strict';
import * as host from '../../dist/renderer/host-protocol.js';
import * as api from '../../dist/renderer/api-protocol.js';
import { imageFrame } from '../../dist/renderer/frame-protocol.js';
import { viewerConfiguration } from '../../dist/renderer/viewer-protocol.js';
import { withLane } from '../../dist/renderer/panes/property-edit.js';
import { stringifyDataJson } from '../../dist/renderer/worldstate.js';
import {
  simulation,
  capabilities,
  capture,
  renderVar,
  attribute,
  view,
  renderer,
  primMetadata,
} from '../helpers/host-fixtures.ts';

test('selection contracts reject missing capabilities instead of assuming an older host', () => {
  for (const field of ['compatible', 'write_reason', 'kind']) {
    const row: Record<string, unknown> = { ...attribute() };
    delete row[field];
    assert.throws(() => api.primMetadata({ ...primMetadata(), attributes: [row] }, 'prim'), new RegExp(field));
  }
  // A host that names no write kind is from an older build, which the client does not support.
  const older: Record<string, unknown> = { ...attribute() };
  delete older.kind;
  assert.throws(
    () => api.primMetadata({ ...primMetadata(), attributes: [older] }, 'prim'),
    /prim\.attributes\[0\]\.kind: missing; this host is older than the client, use both from one build/,
  );
  const editing = {
    generation: 0,
    live: false,
    transform: false,
    authoring: false,
    reason: '',
    paths: [],
    roots: [],
    pivot_key: null,
    world_matrix: null,
  };
  assert.deepEqual(api.editing(editing, 'editing'), editing);
  for (const field of ['paths', 'roots', 'pivot_key', 'world_matrix']) {
    const incomplete: Record<string, unknown> = { ...editing };
    delete incomplete[field];
    assert.throws(() => api.editing(incomplete, 'editing'), new RegExp(field));
  }
  const { pick_capabilities: _capabilities, ...incomplete } = renderer();
  assert.throws(() => host.rendererState(incomplete, 'renderer'), /pick_capabilities/);
});

test('host capabilities require an explicit stage write policy', () => {
  for (const stage_writes of [false, true]) {
    const payload = capabilities({ stage_writes });
    assert.deepEqual(host.capabilities(payload, '/capabilities'), payload);
  }
  for (const stage_writes of [undefined, null, 'false']) {
    assert.throws(() => host.capabilities({ ...capabilities(), stage_writes }, '/capabilities'), /stage_writes/);
  }
});

test('generic hosts are supported, but incomplete simulation state cannot masquerade as one', () => {
  assert.deepEqual(host.hostState({ viewport_sources: [] }, '/state'), { viewport_sources: [] });
  assert.deepEqual(host.hostState(simulation(), '/state'), simulation());
  assert.equal(
    present(host.simulationState(simulation({ streams: { warming: { encoding: null } } }), '/state').streams.warming)
      .encoding,
    null,
  );
  for (const run_state of [undefined, null, 'running']) {
    assert.throws(() => host.hostState({ ...simulation(), run_state }, '/state'), /state.run_state/);
  }
  assert.throws(() => host.hostState({ generation: 1, viewport_sources: [] }, '/state'), /run_state/);
  assert.throws(() => host.hostState(simulation({ ticks: NaN }), '/state'), /ticks/);
});

test('required fields fail with their paths instead of using empty camera or output defaults', () => {
  assert.throws(() => api.viewportConfiguration({ cameras: {} }, '/viewport'), /viewport.cameras.active/);
  assert.throws(() => api.renderVar({ ...renderVar(), resolution: null }, '/rendervars'), /resolution/);
  assert.throws(() => host.rendererState({ current: 'OpenGL', pending: 1 }, '/renderer'), TypeError);
});

test('capture identities stay exact and incomplete frame metadata is rejected before display', () => {
  const metadata = {
    encoding: 'jpeg',
    width: 1,
    height: 1,
    capture: capture({ sequence: '18446744073709551615', time_ns: '-100' }),
  };
  assert.deepEqual(imageFrame(metadata, 'frame'), metadata);
  for (const sequence of [1, null, undefined, '-1']) {
    assert.throws(() => imageFrame({ ...metadata, capture: { ...capture(), sequence } }, 'frame'), /capture.sequence/);
  }
  assert.throws(() => imageFrame({ ...metadata, capture: {} }, 'frame'), /capture.source/);
});

test('editing receipts require the fields for their state', () => {
  const decode = api.receipt(api.pose);
  assert.deepEqual(decode({ state: 'pending' }, 'receipt'), { state: 'pending' });
  assert.throws(() => decode({ state: 'failed' }, 'receipt'), /receipt.error/);
  assert.throws(() => decode({ state: 'applied' }, 'receipt'), /receipt.position/);
  assert.throws(() => decode({ state: 'complete' }, 'receipt'), /receipt.state/);
  assert.equal(api.pick({ hits: [], pick_id: 7 }, 'pick').pick_id, 7);
});

test('remote configuration accepts declarative fields and excludes executable extensions', () => {
  const config = {
    id: 'test',
    title: 'Test',
    panels: ['viewports'],
    initialSources: ['camera'],
    layout: { panel: 'viewport:0' },
    layoutEditing: true,
  };
  assert.deepEqual(viewerConfiguration({ ...config, commands: { dangerous: 'remote' } }), config);
  assert.deepEqual(viewerConfiguration({ ...config, layoutEditing: false }), { ...config, layoutEditing: false });
  assert.throws(() => viewerConfiguration({ ...config, layoutEditing: 'no' }), /layoutEditing/);
  const { layoutEditing: _, ...missing } = config;
  assert.throws(() => viewerConfiguration(missing), /layoutEditing/);
  assert.throws(() => viewerConfiguration({ ...config, panels: [5] }), /panels\[0\]/);
  assert.throws(
    () => viewerConfiguration({ ...config, layout: { type: 'split', direction: 'diagonal', children: [] } }),
    /direction/,
  );
});

test('invalid vector edits and missing JSON values fail instead of inventing data', () => {
  assert.match(
    editError(withLane(attribute({ lanes: 3, value: [1, 2], value_type: 'number' }), 0, 4)),
    /every component/,
  );
  assert.throws(() => stringifyDataJson(undefined), TypeError);
  assert.throws(() => stringifyDataJson(Array(1)), TypeError);
});

test('closed viewport slots remain null without losing the surviving renderer indices', () => {
  const payload = simulation({ views: [null, view({ index: 7 })] });
  assert.deepEqual(host.simulationState(payload, '/state').views, payload.views);
  assert.throws(() => host.simulationState({ ...payload, views: [null, {}] }, '/state'), /views\[1\]/);
});

test('renderer blocks decode with or without the renderer of each mode', () => {
  const legacy = renderer({ modes: [{ mode: 'OpenGL', label: 'OpenGL' }] });
  const decoded = host.rendererState(legacy, '/renderer');
  assert.deepEqual(decoded, legacy);
  assert.equal(decoded.renderer, undefined);
  const named = renderer({
    modes: [{ mode: 'OpenGL', label: 'OpenGL (lite.gl)', renderer: 'lite.gl' }],
    current: 'OpenGL',
    renderer: 'lite.gl',
    requested: null,
    requested_renderer: null,
  });
  assert.deepEqual(host.rendererState(named, '/renderer'), named);
  assert.throws(
    () => host.rendererState({ ...named, modes: [{ mode: 'OpenGL', label: 'OpenGL', renderer: 7 }] }, '/renderer'),
    /modes\[0\]\.renderer/,
  );
  assert.throws(() => host.rendererState({ ...named, renderer: 7 }, '/renderer'), /\/renderer\.renderer/);
  assert.throws(() => host.rendererState({ ...named, requested_renderer: 7 }, '/renderer'), /requested_renderer/);
  // A host reports whether its world runs each mode.
  const loaded = {
    ...named,
    modes: [{ mode: 'OpenGL', label: 'OpenGL (lite.gl)', renderer: 'lite.gl', loaded: false }],
  };
  assert.deepEqual(host.rendererState(loaded, '/renderer'), loaded);
  assert.throws(
    () => host.rendererState({ ...named, modes: [{ ...loaded.modes[0], loaded: 'no' }] }, '/renderer'),
    /modes\[0\]\.loaded/,
  );
});

test('viewport configuration contains camera identity without navigation state', () => {
  const input = { cameras: { active: '/Camera', free: '/Free', world_up: [0, 1, 0] } };
  assert.deepEqual(api.viewportConfiguration(input, '/viewport'), input);
  assert.throws(
    () => api.viewportConfiguration({ cameras: { active: '/Camera', free: '/Free' } }, '/viewport'),
    /viewport.cameras.world_up/,
  );
});
