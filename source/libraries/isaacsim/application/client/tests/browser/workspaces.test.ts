// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import { present } from '../helpers/assertions.ts';
import test from 'node:test';
import assert from 'node:assert/strict';
import { createServer } from 'node:http';
import { readFile } from 'node:fs/promises';
import { chromium } from 'playwright';

const renderer = new URL('../../dist/renderer/', import.meta.url);
const fixture = `
import { startApp } from '@isaacsim/application/renderer';
window.simHost = { menus: async () => null, onMenuCommand() {}, onStatus() {}, url: () => new Promise(() => {}) };
window.mounted = []; window.cleaned = []; window.aborted = [];
const chart = { id: 'chart', title: 'Chart', mount(element, { instance, signal, worldState }) {
  window.worldStateMethods = Object.keys(worldState).sort();
  mounted.push(instance);
  element.textContent = 'Chart ' + instance;
  signal.addEventListener('abort', () => window.aborted.push(instance));
  return () => window.cleaned.push(instance);
} };
window.application = await startApp({ id: 'workspace-test', panels: ['stage', chart], workspaces: {
  default: { title: 'Editing', layout: { type: 'split', direction: 'horizontal', children: [
    { panel: 'stage', size: 0.25 }, { panel: 'chart', instance: 'left', size: 0.75 },
  ] } },
  inspection: { title: 'Inspection', layout: { type: 'tabs', panels: [
    { panel: 'chart', instance: 'right' }, { panel: 'chart', instance: 'other' },
  ] } },
} });
`;

test('browser switches, persists, resets, and releases registered panel instances', { timeout: 60_000 }, async (t) => {
  const server = createServer(async (request, response) => {
    try {
      if (request.url === '/fixture.js') {
        response.setHeader('content-type', 'text/javascript');
        response.end(fixture);
        return;
      }
      const name = request.url === '/' ? 'index.html' : present(request.url).slice(1);
      if (name.includes('..')) {
        response.writeHead(403).end();
        return;
      }
      let data = await readFile(new URL(name, renderer), 'utf8');
      if (name === 'index.html') data = data.replace('src="boot.js"', 'src="fixture.js"');
      response.setHeader(
        'content-type',
        name.endsWith('.js') ? 'text/javascript' : name.endsWith('.css') ? 'text/css' : 'text/html',
      );
      response.end(data);
    } catch {
      response.writeHead(404).end();
    }
  });
  await new Promise<void>((resolve) => server.listen(0, '127.0.0.1', resolve));
  t.after(() => new Promise<void>((resolve, reject) => server.close((error) => (error ? reject(error) : resolve()))));
  const browser = await chromium.launch({ headless: true });
  t.after(() => browser.close());
  const page = await browser.newPage({ viewport: { width: 1200, height: 800 } });
  const openWindow = () => page.getByRole('button', { name: 'Window', exact: true }).click();
  const openLayouts = async () => {
    await openWindow();
    await page.getByRole('menuitem', { name: 'Layouts', exact: true }).click();
  };
  const selectLayout = async (name: string) => {
    await openLayouts();
    await page.getByRole('menuitemradio', { name, exact: true }).click();
  };
  const resetLayout = async () => {
    await openWindow();
    await page.getByRole('menuitem', { name: 'Reset Layout', exact: true }).click();
  };
  const errors: string[] = [];
  page.on('pageerror', (error) => errors.push(error.message));
  const address = server.address();
  assert.ok(address && typeof address !== 'string');
  await page.goto(`http://127.0.0.1:${address.port}`);
  await page.waitForFunction(() => Boolean(window.application));
  assert.deepEqual(await page.evaluate(() => window.worldStateMethods), [
    'describe',
    'read',
    'readSimulationTime',
    'write',
  ]);
  assert.deepEqual(await page.evaluate(() => window.mounted), ['left']);
  assert.equal(await page.locator('#menubar select, .workspace-controls').count(), 0);
  assert.equal(
    await page.evaluate(() => {
      try {
        window.application.switchWorkspace('missing');
        return false;
      } catch {
        return true;
      }
    }),
    true,
    'an invalid workspace leaves the current layout intact',
  );
  await openLayouts();
  assert.equal(await page.getByRole('menuitemradio', { name: 'Editing', exact: true }).isChecked(), true);
  assert.equal(await page.getByRole('menuitemradio', { name: 'Inspection', exact: true }).isChecked(), false);
  await page.keyboard.press('Escape');
  assert.equal(await page.locator('[data-panel="chart@left"]').isVisible(), true);
  assert.deepEqual(await page.evaluate(() => window.cleaned), []);
  const bounds = await page.locator('[data-panel="chart@left"]').boundingBox();
  assert.ok(present(bounds).width > 800, 'declared 75% width reaches the rendered dock');
  await selectLayout('Inspection');
  assert.deepEqual(await page.evaluate(() => window.cleaned), ['left']);
  assert.deepEqual(await page.evaluate(() => window.aborted), ['left']);
  assert.equal(await page.locator('[data-panel="chart@other"]').isVisible(), false);
  await page.getByRole('tab', { name: /Chart/ }).nth(1).click();
  assert.equal(await page.locator('[data-panel="chart@other"]').isVisible(), true);
  await page.reload();
  await page.waitForFunction(() => Boolean(window.application));
  await openLayouts();
  assert.equal(await page.getByRole('menuitemradio', { name: 'Inspection', exact: true }).isChecked(), true);
  await page.keyboard.press('Escape');
  assert.equal(await page.locator('[data-panel="chart@other"]').isVisible(), true);
  await resetLayout();
  assert.equal(await page.locator('[data-panel="chart@right"]').isVisible(), true);
  await page.evaluate(() => window.application.closePanel('chart@right'));
  assert.deepEqual(await page.evaluate(() => window.cleaned), ['right']);
  await page.evaluate(() => window.application.openPanel('chart@right'));
  assert.equal(await page.locator('[data-panel="chart@right"]').isVisible(), true);
  await page.evaluate(() => window.application.switchWorkspace('default'));
  await openLayouts();
  assert.equal(await page.getByRole('menuitemradio', { name: 'Editing', exact: true }).isChecked(), true);
  assert.equal(await page.getByRole('menuitemradio', { name: 'Inspection', exact: true }).isChecked(), false);
  await page.keyboard.press('Escape');
  assert.equal(
    await page.locator('#stage-pane').isVisible(),
    true,
    'built-in panel survives being absent from a workspace',
  );
  await page.evaluate(() => {
    const element = document.getElementById('stage-pane');
    if (!element) throw new Error('Stage pane is missing');
    element.dataset.retained = 'yes';
    window.application.closePanel('stage');
  });
  assert.equal(await page.locator('#stage-pane').isVisible(), false);
  await openWindow();
  await page.getByRole('menuitem', { name: 'Panels', exact: true }).click();
  await page.getByRole('menuitem', { name: 'Stage', exact: true }).click();
  assert.equal(await page.locator('#stage-pane').getAttribute('data-retained'), 'yes');
  assert.equal(await page.locator('#stage-pane').count(), 1, 'retained built-in mounts once');
  assert.equal(
    await page.evaluate(() => {
      try {
        window.application.openPanel('stage@duplicate');
        return false;
      } catch {
        return true;
      }
    }),
    true,
    'built-in singleton uses the registry instance policy',
  );
  await page.evaluate(async () => {
    const controller = ((await import('/' + 'dock.js')) as typeof import('../../dist/renderer/dock.js')).dock();
    if (!controller) throw new Error('Dock is missing');
    controller.move('chart@left', 'stage', 'centre');
  });
  await page.reload();
  await page.waitForFunction(() => Boolean(window.application));
  assert.equal(await page.locator('.dock-leaf').count(), 1, 'tabbed arrangement survives reload');
  await resetLayout();
  assert.equal(await page.locator('.dock-leaf').count(), 2);
  await page.evaluate(() => {
    window.application.closePanel('stage');
    window.application.closePanel('chart@left');
    window.application.openPanel('chart@left');
  });
  assert.equal(await page.locator('[data-panel="chart@left"]').isVisible(), true, 'can reopen an empty dock');
  // Exercise late viewport arrival and visibility independently of a GPU or host.
  const result = await page.evaluate(async () => {
    const dock = (await import('/' + 'dock.js')) as typeof import('../../dist/renderer/dock.js');
    const model = (await import('/' + 'dock-model.js')) as typeof import('../../dist/renderer/dock-model.js');
    const { compileLayout } = (await import(
      '/' + 'workspaces.js'
    )) as typeof import('../../dist/renderer/workspaces.js');
    const { setNamespace } = (await import('/' + 'storage.js')) as typeof import('../../dist/renderer/storage.js');
    setNamespace('viewport-layout-test');
    const elements = new Map<number, HTMLElement>();
    const visibility: [number, boolean][] = [];
    dock.registerViewports({
      element: (slot) => elements.get(slot) ?? null,
      slots: () => [...elements.keys()],
      setVisible: (slot, visible) => visibility.push([slot, visible]),
      close: (slot) => {
        elements.delete(slot);
        dock.closePane(slot);
      },
    });
    const layout = compileLayout(
      {
        type: 'split',
        direction: 'horizontal',
        children: [
          { panel: 'stage', size: 0.2 },
          {
            type: 'split',
            direction: 'vertical',
            size: 0.8,
            children: [
              { panel: 'viewport:0', size: 0.7 },
              { panel: 'viewport:1', size: 0.3 },
            ],
          },
        ],
      },
      () => true,
    );
    const { createPanelRegistry } = (await import(
      '/' + 'panel-registry.js'
    )) as typeof import('../../dist/renderer/panel-registry.js');
    const api = (await import('/' + 'api.js')) as typeof import('../../dist/renderer/api.js');
    const state = (await import('/' + 'state.js')) as typeof import('../../dist/renderer/state.js');
    const selection = (await import('/' + 'selection.js')) as typeof import('../../dist/renderer/selection.js');
    const commands = (await import('/' + 'commands.js')) as typeof import('../../dist/renderer/commands.js');
    const panels = createPanelRegistry([{ id: 'stage', title: 'Stage', mount() {} }], {
      document,
      services: {
        api,
        worldState: api.worldState,
        stage: api.stage,
        properties: api.properties,
        errors: state,
        state,
        selection,
        commands,
        openPanel() {},
        closePanel() {},
      },
    });
    dock.initDock(document, {
      panels,
      viewports: true,
      workspaces: {
        default: layout,
        tree: model.leaf('stage'),
      },
    });
    for (const slot of [0, 1]) {
      const element = document.createElement('section');
      element.textContent = 'Viewport ' + slot;
      elements.set(slot, element);
      dock.openPane(slot);
    }
    const controller = dock.dock();
    if (!controller) throw new Error('Dock is missing');
    const restored = controller.get();
    dock.switchWorkspace('tree');
    const reachable = model.panes(controller.get());
    dock.switchWorkspace('default');
    const visible = visibility.slice(-2);
    const storage = (await import('/' + 'storage.js')) as typeof import('../../dist/renderer/storage.js');
    const key = (
      (await import('/' + 'workspaces.js')) as typeof import('../../dist/renderer/workspaces.js')
    ).workspaceKey(storage.DOCK_KEY, 'default');
    const before = storage.read(key, null);
    dock.disposePanels();
    const after = storage.read(key, null);
    return { restored, layout, reachable, visible, before, after, remaining: elements.size };
  });
  assert.deepEqual(result.restored, result.layout, 'late viewports retain the declared nested proportions');
  assert.ok(result.reachable.includes('viewport:0') && result.reachable.includes('viewport:1'));
  assert.deepEqual(result.after, result.before, 'shutdown does not overwrite the saved viewport layout');
  assert.equal(result.remaining, 0, 'shutdown still releases viewports');
  assert.deepEqual(result.visible, [
    [0, true],
    [1, true],
  ]);
  assert.deepEqual(errors, []);
});
