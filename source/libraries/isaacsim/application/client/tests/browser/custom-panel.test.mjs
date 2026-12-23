// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

import test from 'node:test';
import assert from 'node:assert/strict';
import { createServer } from 'node:http';
import { readFile } from 'node:fs/promises';
import { chromium } from 'playwright';

const example = new URL('../../../../../../examples/libraries/isaacsim_application/custom_panel/renderer/index.js', import.meta.url);
const fixture = `
export async function startViewer({ panels }) {
  window.visible = true;
  window.recover = false;
  window.stateRequests = 0;
  window.actions = 0;
  window.failAction = false;
  window.abort = new AbortController();
  const root = document.createElement('section');
  document.body.append(root);
  window.cleanup = panels[0].mount(root, {
    signal: abort.signal,
    isVisible: () => window.visible,
    api: {
      session: () => 'test-session',
      async request(path) {
        if (path.startsWith('/example/state?')) {
          window.stateRequests++;
          if (!window.recover) throw new Error('Temporary timeout');
          return { message: 'Count: 0' };
        }
        window.actions++;
        if (window.failAction) throw new Error('Action refused');
        return { queued: true };
      },
    },
  });
}
`;

test('custom panel clears recovered errors and pauses requests while hidden', { timeout: 30_000 }, async t => {
  // The real shell, with the SDK import map pointing at the fixture and the example as the app entry.
  const dist = new URL('../../dist/renderer/', import.meta.url);
  const routes = {
    '/': ['text/html', () => readFile(new URL('index.html', dist))],
    '/style.css': ['text/css', () => readFile(new URL('style.css', dist))],
    '/panels.css': ['text/css', () => readFile(new URL('panels.css', dist))],
    '/boot.js': ['text/javascript', () => readFile(new URL('boot.js', dist))],
    '/index.js': ['text/javascript', () => fixture],
    '/app/index.js': ['text/javascript', () => readFile(example)],
  };
  const errors = [];
  let failRouting;
  const routingFailed = new Promise((_, reject) => { failRouting = reject; });
  routingFailed.catch(() => {});
  const server = createServer(async (request, response) => {
    const pathname = new URL(request.url, 'http://127.0.0.1').pathname;
    const route = routes[pathname];
    if (!route) {
      // boot.js reports a failed entry import only to the console, so fail fast here.
      errors.push(`unexpected request ${pathname}`);
      failRouting(new Error(`unexpected request ${pathname}`));
      response.writeHead(404).end();
      return;
    }
    response.setHeader('Content-Type', route[0]);
    response.end(await route[1]());
  });
  let browser;
  t.after(async () => {
    try {
      await browser?.close();
    } finally {
      server.closeAllConnections();
      await new Promise(resolve => server.close(resolve));
    }
  });
  await new Promise(resolve => server.listen(0, '127.0.0.1', resolve));
  browser = await chromium.launch({ headless: true });
  const page = await browser.newPage();
  page.on('pageerror', error => errors.push(error.message));
  page.on('console', message => { if (message.type() === 'error') errors.push(message.text()); });
  await page.goto(`http://127.0.0.1:${server.address().port}`);
  await Promise.race([
    routingFailed,
    page.waitForFunction(() => window.document.querySelector('[role="alert"]')?.textContent === 'Temporary timeout'),
  ]);
  assert.equal(await page.getByRole('button', { name: 'Increment', exact: true }).isDisabled(), true);
  await page.evaluate(() => { window.recover = true; });
  await page.waitForFunction(() => window.document.querySelector('output')?.textContent === 'Count: 0');
  assert.equal(await page.getByRole('alert').textContent(), '');
  assert.equal(await page.getByRole('button', { name: 'Increment', exact: true }).isDisabled(), false);
  await page.evaluate(() => { window.visible = false; });
  await page.waitForTimeout(300);
  const hiddenRequests = await page.evaluate(() => window.stateRequests);
  await page.waitForTimeout(600);
  assert.equal(await page.evaluate(() => window.stateRequests), hiddenRequests);
  await page.getByRole('button', { name: 'Increment', exact: true }).evaluate(button => button.click());
  assert.equal(await page.evaluate(() => window.actions), 0);
  await page.evaluate(() => { window.visible = true; });
  await page.waitForFunction(count => window.stateRequests > count, hiddenRequests);
  await page.getByRole('button', { name: 'Increment', exact: true }).click();
  await page.waitForFunction(() => window.actions === 1);
  await page.evaluate(() => { window.failAction = true; });
  await page.getByRole('button', { name: 'Increment', exact: true }).click();
  await page.waitForFunction(() => window.document.querySelector('[role="alert"]').textContent === 'Action refused');
  const afterFailure = await page.evaluate(() => window.stateRequests);
  await page.waitForFunction(count => window.stateRequests >= count + 2, afterFailure);
  assert.equal(await page.getByRole('alert').textContent(), 'Action refused');
  await page.evaluate(() => { window.failAction = false; });
  await page.getByRole('button', { name: 'Increment', exact: true }).click();
  await page.waitForFunction(() => window.actions === 3 && window.document.querySelector('[role="alert"]').textContent === '');
  await page.evaluate(() => { window.abort.abort(); window.cleanup(); });
  const closedRequests = await page.evaluate(() => window.stateRequests);
  await page.waitForTimeout(600);
  assert.equal(await page.evaluate(() => window.stateRequests), closedRequests);
  assert.deepEqual(errors, []);
});
