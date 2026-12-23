// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import test from 'node:test';
import assert from 'node:assert/strict';
import { createServer } from 'node:http';
import { execFile } from 'node:child_process';
import { promisify } from 'node:util';
import { mkdtemp, rm, writeFile } from 'node:fs/promises';
import { createRequire } from 'node:module';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { fileURLToPath } from 'node:url';
import { _electron as electron } from 'playwright';
import { capabilities, connection, simulation } from '../helpers/host-fixtures.ts';

const require = createRequire(import.meta.url);
const fixture = `
import { startApp } from '@isaacsim/application/renderer';
window.menuActions = 0;
window.application = await startApp({
  id: 'desktop-menu-test',
  panels: [{ id: 'test', title: 'Test', mount(element) { element.textContent = 'Menu test'; } }],
  workspaces: {
    default: { title: 'Editing', layout: { panel: 'test' } },
    inspection: { title: 'Inspection', layout: { panel: 'test' } },
  },
  menus: [{ label: 'File', items: [{ label: 'Increment', verb: 'increment' }] }],
  commands: { increment() { window.menuActions += 1; } },
});
`;

// Electron needs a display even though this test does not render a simulation.
// Run under the local desktop or xvfb-run; the other browser suites are headless.
test('Desktop uses in-page menus and keeps commands available when the bar is hidden', {
  timeout: 60_000,
  skip: process.platform === 'linux' && !process.env.DISPLAY,
}, async t => {
  const temporary = await mkdtemp(join(tmpdir(), 'isaac-desktop-menus-'));
  await writeFile(join(temporary, 'index.js'), fixture);
  const server = createServer(async (request, response) => {
    for await (const _chunk of request) { /* Drain request bodies before reusing the connection. */ }
    response.setHeader('content-type', 'application/json');
    const pathname = new URL(request.url, 'http://127.0.0.1').pathname;
    if (pathname === '/connect') response.end(JSON.stringify(connection()));
    else if (pathname === '/capabilities') response.end(JSON.stringify(capabilities()));
    else if (pathname === '/state') response.end(JSON.stringify(simulation()));
    else if (pathname === '/disconnect') response.end('{}');
    else response.writeHead(404).end('{}');
  });
  let app;
  t.after(async () => {
    try {
      await app?.close();
    } finally {
      server.closeAllConnections();
      await new Promise(resolve => server.close(resolve));
      await rm(temporary, { recursive: true, force: true });
    }
  });
  await new Promise(resolve => server.listen(0, '127.0.0.1', resolve));
  const address = server.address();
  assert.ok(address && typeof address !== 'string');
  const env = {
    ...process.env,
    MENU_TEST_ATTACH_URL: `http://127.0.0.1:${address.port}`,
    MENU_TEST_ATTACH_TOKEN: 'menu-test',
    ISAACSIM_APPLICATION_MANIFEST: JSON.stringify({
      title: 'Desktop menu test',
      envPrefix: 'MENU_TEST',
      rendererDir: temporary,
      menus: [{ label: 'File', items: [
        { label: 'Increment', verb: 'increment', accelerator: 'CmdOrCtrl+Shift+K' },
        { label: 'Save As…', verb: 'save-as' },
      ] }],
    }),
  };
  delete env.ELECTRON_RUN_AS_NODE;
  app = await electron.launch({
    executablePath: process.env.ISAACSIM_ELECTRON_EXECUTABLE || require('@isaacsim/application-runtime').executable(),
    args: ['--no-sandbox', '--disable-gpu', `--user-data-dir=${join(temporary, 'profile')}`,
      fileURLToPath(new URL('../../dist/electron/desktop-main.cjs', import.meta.url))],
    env,
  });
  const page = await app.firstWindow();
  const errors = [];
  page.on('pageerror', error => errors.push(error.message));
  await page.waitForFunction(() => Boolean(window.application));
  const nativeState = () => app.evaluate(({ Menu, BrowserWindow }) => ({
    menu: Menu.getApplicationMenu() === null,
    bar: process.platform === 'darwin' ? false : BrowserWindow.getAllWindows()[0].isMenuBarVisible(),
  }));
  assert.deepEqual(await nativeState(), { menu: true, bar: false });
  // Playwright's CDP keyboard injection bypasses Electron's before-input-event.
  // Dispatch through WebContents to exercise the same main-process shortcut path as OS input.
  const shortcut = (keyCode, modifiers = []) => app.evaluate(({ BrowserWindow }, input) => {
    const contents = BrowserWindow.getAllWindows()[0].webContents;
    contents.sendInputEvent({ type: 'keyDown', ...input });
    contents.sendInputEvent({ type: 'keyUp', ...input });
  }, { keyCode, modifiers });
  const commandModifier = process.platform === 'darwin' ? 'meta' : 'control';
  const bar = page.locator('#menubar');
  const open = async label => {
    await bar.getByRole('button', { name: label, exact: true }).click();
    await page.locator('.context-menu').waitFor();
  };
  for (const label of ['File', 'View', 'Help', 'Window']) {
    await open(label);
    assert.ok(await page.getByRole('menuitem').count(), `${label} opens a real in-page menu`);
    await page.keyboard.press('Escape');
  }

  await open('Window');
  await page.getByRole('menuitem', { name: 'Layouts', exact: true }).focus();
  await page.keyboard.press('ArrowRight');
  const editing = page.getByRole('menuitemradio', { name: 'Editing', exact: true });
  assert.equal(await editing.isChecked(), true);
  assert.equal(await editing.evaluate(button => button === window.document.activeElement), true);
  await page.keyboard.press('ArrowDown');
  await page.keyboard.press('Enter');
  await open('Window');
  await page.getByRole('menuitem', { name: 'Layouts', exact: true }).click();
  assert.equal(await page.getByRole('menuitemradio', { name: 'Inspection', exact: true }).isChecked(), true);
  await page.keyboard.press('ArrowLeft');
  assert.equal(await page.getByRole('menuitem', { name: 'Layouts', exact: true })
    .evaluate(button => button === window.document.activeElement), true);
  await page.keyboard.press('Escape');

  await page.evaluate(() => window.application.closePanel('test'));
  await open('Window');
  await page.getByRole('menuitem', { name: 'Panels', exact: true }).click();
  await page.getByRole('menuitem', { name: 'Test', exact: true }).click();
  assert.equal(await page.locator('[data-panel="test"]').isVisible(), true);
  await page.evaluate(() => window.application.closePanel('test'));
  await open('Window');
  await page.getByRole('menuitem', { name: 'Reset Layout', exact: true }).click();
  assert.equal(await page.locator('[data-panel="test"]').isVisible(), true);

  await open('File');
  await page.getByRole('menuitem', { name: /^Increment(?: \(|$)/ }).click();
  await page.waitForFunction(() => window.menuActions === 1);
  await shortcut('K', [commandModifier, 'shift']);
  await page.waitForFunction(() => window.menuActions === 2);

  await open('File');
  assert.equal(await page.getByRole('menuitem', { name: 'Save As…', exact: true }).isEnabled(), false);
  await page.keyboard.press('Escape');
  const saveId = await page.evaluate(async () => {
    window.simHost.reportAuthoring(true);
    return (await window.simHost.menus()).flatMap(menu => menu.items)
      .find(item => item.type !== 'separator' && item.label === 'Save As…').id;
  });
  await page.evaluate(() => window.simHost.reportAuthoring(false));
  await page.waitForFunction(async id => (await window.simHost.menus()).flatMap(menu => menu.items)
    .some(item => item.type !== 'separator' && item.id === id && !item.enabled), saveId);
  assert.equal(await page.evaluate(async id => {
    try { await window.simHost.runMenuCommand(id); return false; } catch { return true; }
  }, saveId), true, 'a previously fetched item cannot bypass current availability');
  assert.equal(await page.evaluate(async () => {
    try { await window.simHost.runMenuCommand('missing'); return false; } catch { return true; }
  }), true, 'unknown commands are rejected');

  await open('View');
  await page.getByRole('menuitem', { name: /^Zoom In(?: \(|$)/ }).click();
  assert.ok(await app.evaluate(({ BrowserWindow }) => BrowserWindow.getAllWindows()[0].webContents.getZoomLevel()) > 0);
  await shortcut('0', [commandModifier]);
  assert.equal(await app.evaluate(({ BrowserWindow }) => BrowserWindow.getAllWindows()[0].webContents.getZoomLevel()), 0);

  await open('View');
  await page.getByRole('menuitem', { name: /Toggle Menu Bar/ }).click();
  await bar.waitFor({ state: 'hidden' });
  await page.reload();
  await page.waitForFunction(() => Boolean(window.application));
  assert.equal(await bar.isVisible(), false, 'hidden preference survives reload');
  await shortcut('M', [commandModifier, 'shift']);
  await bar.waitFor({ state: 'visible' });
  await shortcut('M', [commandModifier, 'shift']);
  await bar.waitFor({ state: 'hidden' });
  await shortcut('K', [commandModifier, 'shift']);
  await page.waitForFunction(() => window.menuActions === 1);
  for (const [key, modifiers] of [['Alt', []], ['f', ['alt']]]) {
    await shortcut(key, modifiers);
    assert.deepEqual(await nativeState(), { menu: true, bar: false }, `${key} cannot reopen a native menu`);
  }
  await shortcut('F10');
  await bar.waitFor({ state: 'visible' });
  const fileButton = bar.getByRole('button', { name: 'File', exact: true });
  assert.equal(await fileButton.evaluate(button => button === window.document.activeElement), true);
  await page.keyboard.press('ArrowDown');
  await page.locator('.context-menu').waitFor();
  assert.equal(await fileButton.getAttribute('aria-expanded'), 'true');
  await page.keyboard.press('Escape');
  assert.equal(await fileButton.getAttribute('aria-expanded'), 'false');
  assert.deepEqual(await nativeState(), { menu: true, bar: false }, 'F10 only opens the in-app controls');
  assert.deepEqual(errors, []);
});


test('conflicting menu shortcuts fail synchronously before Electron startup', {
  timeout: 30_000,
  skip: process.platform === 'linux' && !process.env.DISPLAY,
}, async t => {
  const temporary = await mkdtemp(join(tmpdir(), 'isaac-menu-conflict-'));
  t.after(() => rm(temporary, { recursive: true, force: true }));
  const main = require.resolve('@isaacsim/application/electron');
  const entry = join(temporary, 'main.cjs');
  await writeFile(entry, `
const { app } = require('electron');
const { startMain } = require(${JSON.stringify(main)});
try {
  require('node:assert/strict').throws(() => startMain({
    title: 'Conflict test', envPrefix: 'MENU_TEST', rendererDir: ${JSON.stringify(temporary)},
    menus: [{ label: 'Tools', items: [{ label: 'Run', verb: 'run', accelerator: 'CmdOrCtrl+R' }] }],
  }), /conflicts with/);
  console.log('Rejected before startup');
  app.exit(0);
} catch (error) {
  console.error(error);
  app.exit(1);
}
`);
  const env = { ...process.env };
  delete env.ELECTRON_RUN_AS_NODE;
  const { stdout } = await promisify(execFile)(
    process.env.ISAACSIM_ELECTRON_EXECUTABLE || require('@isaacsim/application-runtime').executable(),
    ['--no-sandbox', '--disable-gpu', `--user-data-dir=${join(temporary, 'profile')}`, entry],
    { env, timeout: 20_000 },
  );
  assert.match(stdout, /Rejected before startup/);
});
