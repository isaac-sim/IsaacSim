// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import { present } from '../helpers/assertions.ts';
import test from 'node:test';
import assert from 'node:assert/strict';
import { createServer } from 'node:http';
import { readFile } from 'node:fs/promises';
import { chromium } from 'playwright';

const renderer = new URL('../../dist/renderer/', import.meta.url);
const fixture = (layoutEditing: boolean) => `
import { startApp } from '@isaacsim/application/renderer';
window.simHost = { menus: async () => null, onMenuCommand() {}, onStatus() {}, url: () => new Promise(() => {}) };
const panel = (id) => ({ id, title: id, mount(element) { element.textContent = id; } });
window.application = await startApp({
  id: 'fixed-layout-test',
  panels: [panel('left'), panel('right')],
  layoutEditing: ${layoutEditing},
  workspace: 'split',
  workspaces: {
    split: { title: 'Split', layout: { type: 'split', direction: 'horizontal', children: [{ panel: 'left' }, { panel: 'right' }] } },
    single: { title: 'Single', layout: { panel: 'left' } },
  },
});
`;

test('a fixed layout ignores saved arrangements and offers no editing controls', { timeout: 60_000 }, async (t) => {
  let layoutEditing = true;
  const server = createServer(async (request, response) => {
    try {
      if (request.url === '/fixture.js') {
        response.setHeader('content-type', 'text/javascript');
        response.end(fixture(layoutEditing));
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
  const errors: string[] = [];
  page.on('pageerror', (error) => errors.push(error.message));
  const address = server.address();
  assert.ok(address && typeof address !== 'string');
  const load = async () => {
    await page.goto(`http://127.0.0.1:${address.port}`);
    await page.waitForFunction(() => Boolean(window.application));
  };

  // An editable session saves a tabbed arrangement and then selects another workspace.
  await load();
  assert.equal(await page.getByRole('button', { name: 'Close left' }).count(), 1);
  await page.evaluate(async () => {
    const controller = ((await import('/' + 'dock.js')) as typeof import('../../dist/renderer/dock.js')).dock();
    if (!controller) throw new Error('Dock is missing');
    controller.move('left', 'right', 'centre');
  });
  await selectLayout('Single');
  const saved = () =>
    page.evaluate(() =>
      ['fixed-layout-test.layout.dock.workspace.split', 'fixed-layout-test.layout.dock.active'].map((key) =>
        localStorage.getItem(key),
      ),
    );
  const editable = await saved();
  assert.ok(editable.every(Boolean));

  layoutEditing = false;
  await load();
  await openLayouts();
  assert.equal(
    await page.getByRole('menuitemradio', { name: 'Split', exact: true }).isChecked(),
    true,
    'the declared workspace replaces the saved selection',
  );
  assert.equal(await page.getByRole('menuitem', { name: 'Reset Layout' }).count(), 0);
  assert.equal(await page.getByRole('menuitem', { name: 'Panels', exact: true }).count(), 0);
  await page.keyboard.press('Escape');
  assert.equal(await page.locator('.dock-leaf').count(), 2, 'the declared layout replaces the saved arrangement');
  assert.equal(await page.locator('.dock-tab-close').count(), 0);
  const splitter = page.locator('.dock-splitter');
  assert.equal(await splitter.getAttribute('class'), 'splitter dock-splitter vertical fixed');
  assert.equal(await splitter.getAttribute('title'), null);

  const left = present(await page.locator('[data-panel="left"]').boundingBox());
  const box = present(await splitter.boundingBox());
  await page.mouse.move(box.x + box.width / 2, box.y + box.height / 2);
  await page.mouse.down();
  await page.mouse.move(box.x + 300, box.y + box.height / 2, { steps: 5 });
  await page.mouse.up();
  assert.equal(present(await page.locator('[data-panel="left"]').boundingBox()).width, left.width, 'no resize');

  const tab = page.getByRole('tab', { name: 'left' });
  const target = present(await page.locator('[data-panel="right"]').boundingBox());
  const grip = present(await tab.boundingBox());
  await page.mouse.move(grip.x + grip.width / 2, grip.y + grip.height / 2);
  await page.mouse.down();
  await page.mouse.move(target.x + target.width / 2, target.y + target.height / 2, { steps: 5 });
  await page.mouse.up();
  assert.equal(await page.locator('.dock-leaf').count(), 2, 'no drag to dock');
  await tab.click({ button: 'right' });
  assert.equal(await page.locator('.context-menu').count(), 0, 'no move menu');
  await selectLayout('Single');
  assert.equal(await page.locator('.dock-leaf').count(), 1, 'switching workspaces still works');
  // End on a workspace other than the saved one, so a write from this session would show.
  await selectLayout('Split');

  assert.deepEqual(await saved(), editable, 'a fixed layout leaves the editable arrangement saved');
  assert.deepEqual(errors, []);
});
