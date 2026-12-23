// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

import test from 'node:test';
import assert from 'node:assert/strict';
import { createServer } from 'node:http';
import { readFile } from 'node:fs/promises';
import { chromium } from 'playwright';
import { attribute, capabilities, connection, primMetadata, simulation, simulations } from '../helpers/host-fixtures.ts';

const example = new URL('../../../../../../examples/libraries/isaacsim_application/scene_inspector/renderer/index.js', import.meta.url);
const renderer = new URL('../../dist/renderer/', import.meta.url);
const blue = '/World/BlueCube', orange = '/World/OrangeCube';
const hierarchy = new Map([['/', ['/World']], ['/World', [blue, orange]], [blue, []], [orange, []]]);

// The Python example test checks main.py's actual policy and write rejection. This test checks
// the other boundary: real shell startup -> injected services -> host protocol -> mounted panels.
// Only the HTTP host is a fixture; no SDK module, startApp, or panel service is substituted.
test('scene inspector uses the real shell services for selection, read-only policy, errors, and disposal', { timeout: 30_000 }, async t => {
  const advertised = capabilities({ renderer: 'lite.gl', stage_writes: false, viewport_sources: [{ id: 'lite.gl', label: 'OpenGL' }] });
  const errors = [], inspected = [], writes = [], selections = [], opened = [];
  let malformedMetadata = false;
  const server = createServer(async (request, response) => {
    const url = new URL(request.url, 'http://fixture.test');
    const json = value => {
      response.setHeader('content-type', 'application/json');
      response.end(JSON.stringify(value));
    };
    try {
      let text = '';
      for await (const chunk of request) text += String(chunk);
      const body = text ? JSON.parse(text) : null;
      if (url.pathname === '/favicon.ico') return void response.writeHead(204).end();
      if (url.pathname === '/connect') {
        assert.equal(body.token, 'example-launch');
        return json(connection({ capabilities: advertised }));
      }
      if (url.pathname === '/disconnect') return json({});
      if (url.pathname === '/capabilities') return json(advertised);
      if (url.pathname === '/state') return json(simulation({ viewport_sources: advertised.viewport_sources }));
      if (url.pathname === '/simulations') return json(simulations('one'));
      if (url.pathname === '/selection') {
        selections.push({ paths: body.paths, session: url.searchParams.get('session') });
        return json({});
      }
      if (url.pathname.startsWith('/managed-viewports/')) {
        assert.equal(url.searchParams.get('session'), 'test', request.url);
        if (url.pathname.endsWith('/open')) opened.push(body);
        return json({});
      }
      if (url.pathname === '/managed-viewports') {
        // Rendering is covered by the example's Python test; hold the source at startup here.
        return json({ viewports: opened.map(({ id }) => ({ id, phase: 'starting', presentation: null, error: null })) });
      }
      if (url.pathname === '/prim/metadata') {
        const paths = url.searchParams.getAll('path');
        inspected.push(paths);
        return json(primMetadata({ paths, attributes: malformedMetadata ? null : [attribute({
          name: 'size', display_name: 'Size', type_name: 'double', writable: false,
          write_reason: 'This host serves the stage read-only',
        })] }));
      }
      if (url.pathname.endsWith(':read')) {
        const { select, filter } = body.read;
        const paths = filter.predicates[0].values.packed_string.values;
        const columns = {
          'usd-path': { packed_string: { values: paths } },
          'usd-children': { packed_string_array: { values: paths.map(path => hierarchy.get(path)) } },
          'usd-prim-type': { packed_string: { values: paths.map(path => path.endsWith('Cube') ? 'Cube' : 'Xform') } },
          visibility: { packed_string: { values: paths.map(() => 'inherited') } },
          size: { packed_double: { values: paths.map(path => path === blue ? 1 : 2) } },
        };
        return json({ read_watermark_ns: 1, result_sets: [{ simulation_time_ns: 1, attributes: select, columns: select.map(name => columns[name]) }] });
      }
      if (url.pathname.endsWith(':write')) {
        writes.push(body);
        return json({});
      }
      const asset = url.pathname === '/' ? 'index.html' : url.pathname.slice(1);
      if (asset.includes('..') || !/\.(?:html|css|js)$/.test(asset)) throw new Error(`Unexpected request: ${url.pathname}`);
      response.setHeader('content-type', asset.endsWith('.css') ? 'text/css' : asset.endsWith('.html') ? 'text/html' : 'text/javascript');
      response.end(await readFile(url.pathname === '/app/index.js' ? example : new URL(asset, renderer)));
    } catch (error) {
      errors.push(String(error));
      response.writeHead(500).end();
    }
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
  const page = await browser.newPage({ viewport: { width: 1100, height: 800 } });
  page.setDefaultTimeout(5000);
  page.on('pageerror', error => errors.push(error.message));
  page.on('console', message => { if (message.type() === 'error') errors.push(message.text()); });
  await page.goto(`http://127.0.0.1:${server.address().port}/?token=example-launch`);
  const panel = page.locator('.application-panel[data-panel="scene-inspector"]');
  const cube = path => panel.locator(`[data-panel="stage"] li[data-path="${path}"] .prim-name`);
  const size = panel.locator('[data-panel="property"] [data-attribute-name="size"] .attr-inline');
  await cube(blue).waitFor();
  assert.equal(await page.title(), 'Scene inspector');
  assert.equal(await panel.getByRole('heading', { name: 'Stage hierarchy', exact: true }).isVisible(), true);
  assert.equal(await panel.getByRole('heading', { name: 'Property inspector', exact: true }).isVisible(), true);
  assert.deepEqual(inspected, []);
  await cube(blue).click();
  await size.waitFor();
  assert.equal(await size.innerText(), '1');
  assert.deepEqual(inspected, [[blue]]);
  assert.deepEqual(selections.at(-1), { paths: [blue], session: 'test' });
  assert.ok(opened.some(view => view.source === 'lite.gl'), 'The real shell opens the example viewport source');
  await size.dblclick();
  assert.equal(await panel.locator('input.attr-typing, [data-edit-name]').count(), 0);
  const visibility = panel.locator(`[data-eye="${blue}"]`);
  assert.equal(await visibility.isDisabled(), true);
  await visibility.dispatchEvent('click');
  assert.deepEqual(writes, []);

  // A selection supplied by another component must reach both mounted panels through the shell.
  await page.evaluate(async path => (await import('/selection.js')).set([path]), orange);
  await page.waitForFunction(() => window.document.querySelector('.property-panel [data-attribute-name="size"] .attr-inline')?.textContent === '2');
  assert.equal(await panel.locator(`li[data-path="${orange}"].selected`).count(), 1);
  assert.deepEqual(inspected.at(-1), [orange]);

  // Exercise the injected error service and recovery, not just the successful read path.
  malformedMetadata = true;
  await cube(blue).click();
  await page.waitForFunction(() => window.document.getElementById('error-chip').textContent.includes('/prim/metadata'));
  malformedMetadata = false;
  await cube(orange).click();
  await size.waitFor();
  await page.waitForFunction(() => window.document.getElementById('error-chip').textContent === '');
  assert.equal(await size.innerText(), '2');
  assert.deepEqual(writes, []);
  assert.deepEqual(errors, []);

  // Let the actual shell dispose its custom panels, then change selection again.
  await page.evaluate(() => window.dispatchEvent(new window.PageTransitionEvent('pagehide', { persisted: false })));
  assert.equal(await page.locator('.stage-panel, .property-panel').count(), 0);
  const readsAtClose = inspected.length;
  await page.evaluate(async path => (await import('/selection.js')).set([path]), blue);
  await page.waitForTimeout(300);
  assert.equal(inspected.length, readsAtClose);
  assert.deepEqual(writes, []);
  assert.deepEqual(errors, []);
});
