// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import { record, text as string } from '../../dist/renderer/protocol.js';
import { simulation, capabilities as capabilityFixture, connection } from '../helpers/host-fixtures.ts';
import { present } from '../helpers/assertions.ts';

import test from 'node:test';
import assert from 'node:assert/strict';
import { createServer } from 'node:http';
import { readFile } from 'node:fs/promises';
import { chromium } from 'playwright';

const renderer = new URL('../../dist/renderer/', import.meta.url);
const image = Buffer.from(
  '/9j/4AAQSkZJRgABAQAAAQABAAD/2wBDAAMCAgMCAgMDAwMEAwMEBQgFBQQEBQoHBwYIDAoMDAsKCwsNDhIQDQ4RDgsLEBYQERMUFRUVDA8XGBYUGBIUFRT/2wBDAQMEBAUEBQkFBQkUDQsNFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBT/wAARCAABAAEDAREAAhEBAxEB/8QAHwAAAQUBAQEBAQEAAAAAAAAAAAECAwQFBgcICQoL/8QAtRAAAgEDAwIEAwUFBAQAAAF9AQIDAAQRBRIhMUEGE1FhByJxFDKBkaEII0KxwRVS0fAkM2JyggkKFhcYGRolJicoKSo0NTY3ODk6Q0RFRkdISUpTVFVWV1hZWmNkZWZnaGlqc3R1dnd4eXqDhIWGh4iJipKTlJWWl5iZmqKjpKWmp6ipqrKztLW2t7i5usLDxMXGx8jJytLT1NXW19jZ2uHi4+Tl5ufo6erx8vP09fb3+Pn6/8QAHwEAAwEBAQEBAQEBAQAAAAAAAAECAwQFBgcICQoL/8QAtREAAgECBAQDBAcFBAQAAQJ3AAECAxEEBSExBhJBUQdhcRMiMoEIFEKRobHBCSMzUvAVYnLRChYkNOEl8RcYGRomJygpKjU2Nzg5OkNERUZHSElKU1RVVldYWVpjZGVmZ2hpanN0dXZ3eHl6goOEhYaHiImKkpOUlZaXmJmaoqOkpaanqKmqsrO0tba3uLm6wsPExcbHyMnK0tPU1dbX2Nna4uPk5ebn6Onq8vP09fb3+Pn6/9oADAMBAAIRAxEAPwD9U6AP/9k=',
  'base64',
);

for (const nativeFallback of [false, true])
  test(
    `attached viewer draws, navigates and mounts panels (native fallback: ${nativeFallback})`,
    { timeout: 60_000 },
    async (t) => {
      let controls = false;
      const observed: { pane?: { id: string; source: string }; navigation?: Record<string, unknown> } = {};
      let presented = false;
      const capabilities = capabilityFixture({
        viewport_sources: [{ id: 'cube', label: 'Cube' }],
        view_capacity: 0,
        renderer: null,
        view_streams: [],
        verbs: [],
      });
      const server = createServer(async (request, response) => {
        const url = new URL(present(request.url), 'http://127.0.0.1');
        let text = '';
        for await (const chunk of request) text += chunk;
        const body = text ? record(JSON.parse(text), 'request body') : {};
        const json = (value: unknown) => {
          response.setHeader('content-type', 'application/json');
          response.end(JSON.stringify(value));
        };
        if (url.pathname === '/viewer/config')
          return json({
            id: 'attached-test',
            title: 'Attached test',
            panels: controls ? ['viewports', 'toolbar', 'metrics', 'custom-tools'] : ['viewports', 'metrics'],
            initialSources: ['cube'],
            layout: {
              type: 'split',
              direction: 'horizontal',
              children: [{ panel: 'viewport:0' }, { panel: 'metrics' }],
            },
            layoutEditing: true,
          });
        if (url.pathname === '/connect') return json(connection({ session_id: 'client', capabilities }));
        if (url.pathname === '/capabilities') return json(capabilities);
        if (url.pathname === '/state') return json({ viewport_sources: capabilities.viewport_sources });
        if (url.pathname === '/managed-viewports/open') {
          observed.pane = { id: string(body.id, 'pane.id'), source: string(body.source, 'pane.source') };
          return json(body);
        }
        if (url.pathname === '/managed-viewports/update' || url.pathname === '/disconnect') return json({});
        if (url.pathname === '/managed-viewports')
          return json({
            viewports: observed.pane
              ? [
                  {
                    ...observed.pane,
                    phase: 'ready',
                    error: null,
                    presentation: {
                      type: 'managed-image',
                      id: observed.pane.id,
                      navigation: true,
                      ...(nativeFallback ? { gpu_view: 0 } : {}),
                    },
                  },
                ]
              : [],
          });
        if (url.pathname === '/managed-frame') {
          response.setHeader('content-type', 'image/jpeg');
          response.setHeader('X-Frame-capture', '1');
          response.end(image);
          return;
        }
        if (url.pathname === '/managed-frame/presented') {
          presented = true;
          return json({ ready: true });
        }
        if (url.pathname === '/managed-camera') {
          if (request.method === 'POST') observed.navigation = body;
          return json({ locked: false, lockable: false });
        }
        if (url.pathname === '/app/index.js') {
          response.setHeader('content-type', 'text/javascript');
          response.end(`import { startViewer } from '@isaacsim/application/renderer';
        window.viewer = await startViewer({ panels: [{ id: 'metrics', title: 'Metrics',
          mount(element) { element.textContent = 'Producer metrics'; } },
          { id: 'custom-tools', title: 'Custom tools', placement: 'right',
            mount(element, { signal }) {
              element.textContent = 'Custom controls';
              signal.addEventListener('abort', () => { window.customAborted = true; });
              return () => { window.customDisposed = true; };
            } }] });`);
          return;
        }
        try {
          const name = url.pathname === '/' ? 'index.html' : url.pathname.slice(1);
          if (name.includes('..')) {
            response.writeHead(403).end();
            return;
          }
          response.setHeader(
            'content-type',
            name.endsWith('.js') ? 'text/javascript' : name.endsWith('.css') ? 'text/css' : 'text/html',
          );
          response.end(await readFile(new URL(name, renderer)));
        } catch {
          response.writeHead(404).end();
        }
      });
      await new Promise<void>((resolve) => server.listen(0, '127.0.0.1', resolve));
      const browser = await chromium.launch({ headless: true });
      t.after(async () => {
        await browser.close();
        await new Promise<void>((resolve, reject) => server.close((error) => (error ? reject(error) : resolve())));
      });
      const page = await browser.newPage();
      const errors: string[] = [];
      const loadedModules = new Set();
      page.on('request', (request) => loadedModules.add(new URL(request.url()).pathname));
      page.on('pageerror', (error) => errors.push(error.message));
      const address = server.address();
      assert.ok(address && typeof address !== 'string');
      await page.goto(`http://127.0.0.1:${address.port}`);
      await page.waitForFunction(() => Boolean(window.viewer));
      assert.equal(await page.getByText('Producer metrics', { exact: true }).isVisible(), true);
      await page
        .waitForFunction(() => document.querySelector('canvas')?.width === 1, null, { timeout: 5000 })
        .catch(async (error) => {
          throw new Error(`${error.message}\n${await page.locator('body').innerText()}\n${errors}`);
        });
      await new Promise((resolve) => setTimeout(resolve, 100));
      assert.equal(presented, true);
      const transport = page.locator('#transport-chip');
      assert.equal(await transport.getAttribute('aria-disabled'), 'true');
      assert.equal(await transport.getAttribute('disabled'), null);
      await transport.focus();
      assert.equal(await transport.evaluate((element) => document.activeElement === element), true);
      assert.equal(await transport.evaluate((element) => getComputedStyle(element).opacity), '1');
      assert.match(present(await transport.getAttribute('title')), /Active transport/);
      await transport.evaluate((element) => (element as HTMLButtonElement).click());
      assert.equal(await page.getByRole('menu', { name: 'Viewport presentation preference' }).count(), 0);
      assert.doesNotMatch(await page.locator('body').innerText(), /NaN|undefined/);
      assert.equal(present(observed.pane).source, 'cube');
      assert.equal(await page.locator('[data-panel-region=left]').isVisible(), false);
      for (const name of ['stage', 'property', 'content', 'toolbar', 'viewport']) {
        assert.equal(loadedModules.has(`/panes/${name}.js`), false, `unused ${name} stays unloaded`);
      }
      const mainBounds = await page.locator('main').boundingBox();
      const dockBounds = await page.locator('#dock-root').boundingBox();
      assert.ok(
        Math.abs(present(mainBounds).width - present(dockBounds).width) <= 2,
        'hidden toolbar leaves no empty column',
      );
      await page.locator('canvas:not([hidden])').hover();
      await page.mouse.wheel(0, 100);
      await page.waitForTimeout(200);
      assert.ok(record(present(observed.navigation).operations, 'operations').dolly);
      assert.equal(present(observed.navigation).id, present(observed.pane).id);
      controls = true;
      await page.reload();
      await page.waitForFunction(() => Boolean(window.viewer));
      assert.equal(await page.locator('[data-panel-region=left] [data-panel=toolbar]').isVisible(), true);
      assert.equal(await page.locator('[data-panel-region=right]').innerText(), 'Custom controls');
      assert.equal(await page.locator('#playpause').isDisabled(), true, 'image host has no simulation commands');
      await page.evaluate(
        async ({ capabilities, sim }) => {
          const state = (await import('/' + 'state.js')) as typeof import('../../dist/renderer/state.js');
          state.set('capabilities', capabilities);
          state.set('host', { ...state.get('host'), status: 'ready' });
          state.set('sim', sim);
        },
        {
          capabilities: capabilityFixture({ verbs: ['play', 'pause', 'step', 'stop'] }),
          sim: simulation({ run_state: 'stopped', sim_time_ns: 1000000000, step_count: 2 }),
        },
      );
      assert.equal(await page.locator('#playpause').isEnabled(), true);
      assert.equal(await page.locator('#sim-time').innerText(), '1.000 s');
      await page.evaluate(() => window.dispatchEvent(new window.PageTransitionEvent('pagehide', { persisted: false })));
      assert.equal(await page.locator('[data-panel=toolbar]').count(), 0);
      assert.equal(await page.evaluate(() => window.customAborted && window.customDisposed), true);
      assert.deepEqual(errors, []);
    },
  );
