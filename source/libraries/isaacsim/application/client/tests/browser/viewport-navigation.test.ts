// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import test from 'node:test';
import assert from 'node:assert/strict';
import { createServer } from 'node:http';
import { readFile } from 'node:fs/promises';
import { chromium } from 'playwright';

const renderer = new URL('../../dist/renderer/', import.meta.url);

test('camera gestures capture through gizmo handles without starting a transform', { timeout: 30_000 }, async (t) => {
  const operations: Record<string, unknown>[] = [];
  let picks = 0;
  const server = createServer(async (request, response) => {
    const url = new URL(request.url ?? '/', 'http://fixture.test');
    try {
      if (url.pathname === '/camera') {
        let body = '';
        for await (const chunk of request) body += String(chunk);
        operations.push(JSON.parse(body) as Record<string, unknown>);
        response.setHeader('content-type', 'application/json');
        response.end(JSON.stringify({ locked: false, lockable: false }));
        return;
      }
      if (url.pathname === '/pick') {
        picks++;
        response.setHeader('content-type', 'application/json');
        response.end(JSON.stringify({ hits: [] }));
        return;
      }
      if (url.pathname === '/') {
        response.setHeader('content-type', 'text/html');
        response.end(`<link rel="stylesheet" href="/style.css">
          <div id="viewport" style="position:relative;width:640px;height:360px">
            <canvas id="surface" width="640" height="360"></canvas>
            <div class="transform-gizmo"><svg><rect class="gizmo-handle" x="100" y="100"
              width="100" height="100" fill="red" /></svg></div>
          </div><button id="lock"></button>
          <script type="module">
            import { createCamera } from '/panes/viewport-camera.js';
            const element = document.querySelector('#viewport');
            const handle = document.querySelector('.gizmo-handle');
            handle.addEventListener('pointerdown', event => {
              element.dataset.transforms = String(Number(element.dataset.transforms || 0) + 1);
              event.stopPropagation();
            });
            const camera = createCamera({ index: 0, element,
              imageCanvas: document.querySelector('#surface'), lockButton: document.querySelector('#lock'),
              navigation: {
                camera: body => fetch('/camera', { method: 'POST', body: JSON.stringify(body) }).then(r => r.json()),
                cameraState: async () => ({ locked: false, lockable: false }),
                pick: () => fetch('/pick').then(r => r.json()),
              },
            });
            element.addEventListener('contextmenu', event => {
              if (!event.defaultPrevented) element.dataset.nativeMenu = 'true';
            });
            camera.setEnabled(true, { picking: true, region: true });
            element.dataset.ready = 'true';
          </script>`);
        return;
      }
      const name = url.pathname.slice(1);
      if (name.includes('..')) return void response.writeHead(403).end();
      response.setHeader('content-type', name.endsWith('.css') ? 'text/css' : 'text/javascript');
      response.end(await readFile(new URL(name, renderer)));
    } catch {
      response.writeHead(500).end();
    }
  });
  await new Promise<void>((resolve) => server.listen(0, '127.0.0.1', resolve));
  t.after(() => new Promise<void>((resolve, reject) => server.close((error) => (error ? reject(error) : resolve()))));
  const browser = await chromium.launch({ headless: true });
  t.after(() => browser.close());
  const page = await browser.newPage();
  page.setDefaultTimeout(5000);
  const errors: string[] = [];
  page.on('pageerror', (error) => errors.push(error.message));
  const address = server.address();
  assert.ok(address && typeof address !== 'string');
  await page.goto(`http://127.0.0.1:${address.port}`);
  const viewport = page.locator('#viewport');
  await page.locator('#viewport[data-ready="true"]').waitFor();
  const handle = page.locator('.gizmo-handle');
  const box = await handle.boundingBox();
  assert.ok(box);
  const x = box.x + box.width / 2,
    y = box.y + box.height / 2;
  for (const [button, alt, operation] of [
    ['left', true, 'orbit'],
    ['middle', false, 'pan'],
    ['right', true, 'dolly'],
    ['right', false, 'look'],
  ] as const) {
    operations.length = 0;
    const applied = page.waitForResponse(
      (response) => response.url().endsWith('/camera') && operation in response.request().postDataJSON(),
    );
    await page.mouse.move(x, y);
    if (alt) await page.keyboard.down('Alt');
    await page.mouse.down({ button });
    // Move off the handle: real pointer capture must keep routing to the camera.
    await page.mouse.move(x + 120, y + 80);
    await page.mouse.up({ button });
    if (alt) await page.keyboard.up('Alt');
    await (await applied).finished();
    await t.test(operation, async () => {
      await new Promise<void>((resolve, reject) => {
        const deadline = Date.now() + 5000;
        const check = () =>
          operations.length
            ? resolve()
            : Date.now() >= deadline
              ? reject(new Error(`No ${operation}`))
              : setTimeout(check, 10);
        check();
      });
      assert.ok(operations.every((body) => Object.keys(body).length === 1 && operation in body));
      assert.equal(await viewport.getAttribute('data-transforms'), null);
      assert.equal(picks, 0);
    });
  }
  operations.length = 0;
  await page.mouse.move(x, y);
  const dolly = page.waitForResponse((response) => response.url().endsWith('/camera'));
  await page.mouse.wheel(0, 20);
  await dolly;
  assert.equal(operations.length, 1);
  assert.deepEqual(Object.keys(operations[0]!), ['dolly']);
  assert.equal(await viewport.getAttribute('data-native-menu'), null, 'right gestures suppress the browser menu');
  assert.equal(picks, 0);
  await handle.click();
  assert.equal(await viewport.getAttribute('data-transforms'), '1', 'plain left still belongs to the handle');
  assert.deepEqual(errors, []);
});
