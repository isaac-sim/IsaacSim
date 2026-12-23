// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import assert from 'node:assert/strict';
import test from 'node:test';
import { createServer } from 'node:http';
import { readFile } from 'node:fs/promises';
import { chromium } from 'playwright';

test('nested menus support pointer and keyboard actions, dismissal, and viewport edges', { timeout: 60_000 }, async t => {
  const renderer = new URL('../../dist/renderer/', import.meta.url);
  const server = createServer(async (request, response) => {
    if (request.url === '/') {
      response.setHeader('content-type', 'text/html');
      response.end('<link rel="stylesheet" href="/style.css"><button id="outside">Outside</button>');
      return;
    }
    const name = request.url.slice(1);
    if (name.includes('..')) { response.writeHead(403).end(); return; }
    try {
      response.setHeader('content-type', name.endsWith('.js') ? 'text/javascript' : 'text/css');
      response.end(await readFile(new URL(name, renderer)));
    } catch { response.writeHead(404).end(); }
  });
  await new Promise(resolve => server.listen(0, '127.0.0.1', resolve));
  t.after(() => new Promise(resolve => server.close(resolve)));
  const browser = await chromium.launch({ headless: true });
  t.after(() => browser.close());
  const page = await browser.newPage({ viewport: { width: 640, height: 400 } });
  await page.goto(`http://127.0.0.1:${server.address().port}`);
  const open = () => page.evaluate(async () => {
    const { openContextMenu } = await import('/context-menu.js');
    window.menuClosedCount = 0;
    window.actions = [];
    openContextMenu({ x: 600, y: 360, onClose: () => { window.menuClosedCount++; }, items: [
      { label: 'Layouts', submenu: [
        { label: 'Editing', checked: true, run: () => window.actions.push('editing') },
        { label: 'Unavailable', enabled: false },
        { label: 'Inspection', checked: false, run: () => window.actions.push('inspection') },
      ] },
      { label: 'Panels', submenu: [{ label: 'Stage', run: () => window.actions.push('stage') }] },
      { label: 'Reset Layout', run: () => window.actions.push('reset') },
    ] });
  });
  const layouts = page.getByRole('menuitem', { name: 'Layouts', exact: true });
  await open();
  assert.equal(await layouts.getAttribute('aria-expanded'), 'false');
  await page.keyboard.press('ArrowRight');
  assert.equal(await layouts.getAttribute('aria-expanded'), 'true');
  assert.equal(await page.getByRole('menuitemradio', { name: 'Editing' }).getAttribute('aria-checked'), 'true');
  await page.keyboard.press('ArrowDown');
  assert.equal(await page.evaluate(() => window.document.activeElement.textContent), 'Inspection');
  await page.keyboard.press('ArrowLeft');
  assert.equal(await page.getByRole('menu').count(), 1);
  assert.equal(await layouts.getAttribute('aria-expanded'), 'false');
  assert.equal(await page.evaluate(() => window.document.activeElement.textContent), 'Layouts');
  await page.keyboard.press('ArrowRight');
  await page.keyboard.press('ArrowDown');
  await page.keyboard.press('Enter');
  assert.deepEqual(await page.evaluate(() => window.actions), ['inspection']);
  assert.equal(await page.evaluate(() => window.menuClosedCount), 1);
  assert.equal(await page.getByRole('menu').count(), 0);

  await open();
  await layouts.hover();
  assert.equal(await page.getByRole('menu').count(), 2);
  const bounds = await page.getByRole('menu').evaluateAll(menus => menus.map(menu => {
    const box = menu.getBoundingClientRect();
    return { left: box.left, right: box.right, top: box.top, bottom: box.bottom };
  }));
  assert.ok(bounds.every(box => box.left >= 0 && box.right <= 640 && box.top >= 0 && box.bottom <= 400));
  assert.ok(bounds[1].left < bounds[0].left, 'submenu flips to the left at the right viewport edge');
  await page.getByRole('menuitem', { name: 'Panels', exact: true }).hover();
  assert.equal(await page.getByRole('menuitemradio', { name: 'Editing' }).count(), 0);
  await page.getByRole('menuitem', { name: 'Stage', exact: true }).click();
  assert.deepEqual(await page.evaluate(() => window.actions), ['stage']);
  assert.equal(await page.evaluate(() => window.menuClosedCount), 1);

  await open();
  await layouts.click();
  await page.keyboard.press('Escape');
  assert.equal(await page.getByRole('menu').count(), 0);
  assert.equal(await page.evaluate(() => window.menuClosedCount), 1);
  await open();
  await layouts.hover();
  await page.getByRole('button', { name: 'Outside' }).click();
  assert.equal(await page.getByRole('menu').count(), 0);
  assert.equal(await page.evaluate(() => window.menuClosedCount), 1);
});
