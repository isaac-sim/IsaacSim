// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import test from 'node:test';
import assert from 'node:assert/strict';
import { compileLayout, restoreLayout, workspaceKey } from '../../dist/renderer/workspaces.js';
import { createPanelRegistry } from '../../dist/renderer/panel-registry.js';
import { normalizeAppManifest } from '../../dist/renderer/app.js';
import * as model from '../../dist/renderer/dock-model.js';

const known = key => ['tree', 'inspector', 'chart@left', 'chart@right'].includes(key);
const layout = { type: 'split', direction: 'horizontal', children: [
  { panel: 'tree', size: 1 },
  { type: 'tabs', size: 3, panels: ['inspector', { panel: 'chart', instance: 'left' }], active: 1 },
] };

test('declarative layout preserves proportions, tab selection and instance ids', () => {
  const tree = compileLayout(layout, known);
  assert.deepEqual(tree.sizes, [0.25, 0.75]);
  assert.deepEqual(model.visiblePanes(tree), ['tree', 'chart@left']);
  assert.deepEqual(model.panes(tree), ['tree', 'inspector', 'chart@left']);
});

test('invalid declarations fail at startup instead of producing empty panels', () => {
  for (const invalid of [
    { panel: 'missing' }, { type: 'tabs', panels: ['tree', 'tree'] },
    { ...layout, direction: 'diagonal' },
    { ...layout, children: [{ panel: 'tree', size: -1 }, { panel: 'inspector' }] },
    { type: 'tabs', panels: ['tree'], active: 3 },
  ]) assert.throws(() => compileLayout(invalid, known));
});

test('only the current format restores and removed panels do not displace the active tab', () => {
  const tree = model.tabs(['removed', 'tree', 'inspector'], 2);
  assert.deepEqual(restoreLayout(tree, known, 'fallback'), 'fallback');
  assert.deepEqual(restoreLayout({ version: 1, tree }, known, null), model.tabs(['tree', 'inspector'], 1));
  assert.equal(restoreLayout({ version: 99, tree }, known, 'fallback'), 'fallback');
  assert.equal(restoreLayout({}, known, 'fallback'), 'fallback');
  const deep = { type: 'split', dir: 'row', children: [] };
  deep.children.push(deep);
  assert.equal(restoreLayout({ version: 1, tree: deep }, known, 'fallback'), 'fallback');
});

test('every workspace has its own storage key', () => {
  assert.equal(workspaceKey('viewer.layout.dock', 'default'), 'viewer.layout.dock.workspace.default');
  assert.notEqual(workspaceKey('viewer.layout.dock', 'editing'), workspaceKey('viewer.layout.dock', 'debugging'));
  assert.throws(() => workspaceKey('viewer', '../other'));
});

const document = { createElement: () => ({ dataset: {}, remove() { this.removed = true; } }) };
test('instances own their subscriptions and cleanup runs once on close or workspace removal', () => {
  const signals = [], disposed = [];
  const panels = createPanelRegistry([{ id: 'chart', title: 'Chart', mount(element, services) {
    signals.push(services.signal);
    return () => disposed.push(services.instance);
  } }], { document });
  assert.notEqual(panels.mount('chart@left'), panels.mount('chart@right'));
  assert.equal(panels.mount('chart@left'), panels.element('chart@left'));
  panels.reconcile(['chart@right']);
  assert.deepEqual(disposed, ['left']);
  assert.equal(signals[0].aborted, true);
  assert.equal(signals[1].aborted, false);
  panels.dispose(); panels.dispose();
  assert.deepEqual(disposed, ['left', 'right']);
});

test('one failing cleanup cannot prevent other instances from releasing resources', () => {
  let released = 0;
  const panels = createPanelRegistry([{ id: 'tool', title: 'Tool', mount() {
    return () => { released++; throw new Error('broken cleanup'); };
  } }], { document });
  panels.mount('tool@one'); panels.mount('tool@two');
  assert.throws(() => panels.dispose(), AggregateError);
  assert.equal(released, 2);
  assert.equal(panels.element('tool@one'), null);
});

test('app registers custom panels without modifying built-in pane tables', () => {
  const chart = { id: 'chart', title: 'Chart', mount() {} };
  const manifest = normalizeAppManifest({ panels: ['stage', chart],
    layout: { panel: 'chart', instance: 'left' } });
  assert.deepEqual(manifest.builtinPanels, ['stage']);
  assert.deepEqual(manifest.workspaces.default, model.leaf('chart@left'));
  assert.throws(() => normalizeAppManifest({ panels: [{ ...chart, id: 'stage' }] }), /reserved/);
  assert.throws(() => normalizeAppManifest({ panels: [chart, chart] }), /Duplicate/);
  assert.throws(() => normalizeAppManifest({ workspace: 'missing' }), /Unknown workspace/);
});


test('an intentionally empty workspace stays empty and duplicate saved instances collapse', () => {
  assert.equal(restoreLayout({ version: 1, tree: null }, known, model.leaf('tree')), null);
  assert.deepEqual(restoreLayout({ version: 1, tree: model.tabs(['tree', 'tree']) }, known, null), model.leaf('tree'));
});

test('manifest validation rejects instances of singleton panels', () => {
  const panel = { id: 'singleton', title: 'Singleton', singleton: true, mount() {} };
  assert.throws(() => normalizeAppManifest({ panels: [panel], layout: { panel: 'singleton', instance: 'extra' } }),
    /Unknown layout panel/);
});


test('workspace commands before dock initialization report the missing dock', async () => {
  const { switchWorkspace } = await import('../../dist/renderer/dock.js');
  assert.throws(() => switchWorkspace('default'), /dock is not initialized/);
});
