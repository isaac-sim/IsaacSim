// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import test from 'node:test';
import assert from 'node:assert/strict';
import { createServer } from 'node:http';
import { readFile } from 'node:fs/promises';
import { chromium } from 'playwright';
import { capabilities, connection, simulation, simulations } from '../helpers/host-fixtures.ts';
import type * as Selection from '../../dist/renderer/selection.js';
import type * as State from '../../dist/renderer/state.js';

const renderer = new URL('../../dist/renderer/', import.meta.url);
const item = (index: number) => `/World/Item_${String(index).padStart(2, '0')}`;
const children = Array.from({ length: 50 }, (_, index) => item(index));
children.splice(3, 0, '/World/Item_02_Group');
const tree = new Map([
  ['/', ['/World']],
  ['/World', children],
  ['/World/Item_02_Group', ['/World/Item_02_Group/Child']],
]);

test('Stage browser selects contiguous ranges in displayed row order', { timeout: 30_000 }, async (t) => {
  const server = createServer(async (request, response) => {
    const url = new URL(request.url ?? '/', 'http://fixture.test');
    const json = (value: unknown) => {
      response.setHeader('content-type', 'application/json');
      response.end(JSON.stringify(value));
    };
    try {
      if (url.pathname === '/connect') return json(connection());
      if (url.pathname === '/capabilities') return json(capabilities());
      if (url.pathname === '/simulations') return json(simulations());
      if (url.pathname === '/state') return json(simulation());
      if (url.pathname.endsWith(':read')) {
        let body = '';
        for await (const chunk of request) body += String(chunk);
        const command = JSON.parse(body) as {
          read: { filter: { predicates: { values: { packed_string: { values: string[] } } }[] } };
        };
        const paths = command.read.filter.predicates[0]!.values.packed_string.values;
        return json({
          read_watermark_ns: 1,
          result_sets: [
            {
              simulation_time_ns: 1,
              attributes: ['usd-path', 'usd-children', 'usd-prim-type'],
              columns: [
                { packed_string: { values: paths } },
                { packed_string_array: { values: paths.map((path) => tree.get(path) ?? []) } },
                { packed_string: { values: paths.map((path) => (/Item_\d{2}$/.test(path) ? 'Cube' : 'Xform')) } },
              ],
            },
          ],
        });
      }
      if (url.pathname === '/') {
        response.setHeader('content-type', 'text/html');
        response.end(`<link rel="stylesheet" href="/style.css"><div id="stage-pane">
          <input id="stage-filter"><ul id="body-list" style="height:224px;overflow:auto;flex:none"></ul></div>
          <script type="module">
            import * as api from '/api.js';
            import * as state from '/state.js';
            import * as selection from '/selection.js';
            import { mount } from '/panes/stage.js';
            api.configure(location.origin);
            state.set('session', (await api.connect()).session);
            mount(document, { stage: api.stage, state, selection, errors: state });
            state.set('sim', ${JSON.stringify(simulation())});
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
  const reset = async () => {
    await page.goto(`http://127.0.0.1:${address.port}`);
    await page.locator(`li[data-path="${item(0)}"]`).waitFor();
  };
  const row = (path: string) => page.locator(`li[data-path="${path}"] .prim-name`);
  const selected = () =>
    page.evaluate(async () => [...((await import('/' + 'selection.js')) as typeof Selection).get()]);

  await t.test('Shift selects a range and keeps its anchor when shrinking or reversing', async () => {
    await reset();
    await row(item(5)).click();
    await row(item(1)).click({ modifiers: ['Shift'] });
    assert.deepEqual(await selected(), [item(5), item(4), item(3), '/World/Item_02_Group', item(2), item(1)]);
    await row(item(3)).click({ modifiers: ['Shift'] });
    assert.deepEqual(await selected(), [item(5), item(4), item(3)]);
    assert.equal(await page.evaluate(() => window.getSelection()?.toString()), '');
    await row(item(7)).click({ modifiers: ['Shift'] });
    assert.deepEqual(await selected(), [item(5), item(6), item(7)]);
  });

  for (const modifier of ['Control', 'Meta'] as const) {
    await t.test(`${modifier}-click toggles rows and ${modifier}-Shift adds a range`, async () => {
      await reset();
      await row(item(0)).click();
      await row(item(5)).click({ modifiers: [modifier] });
      assert.deepEqual(await selected(), [item(0), item(5)]);
      await row(item(3)).click({ modifiers: [modifier, 'Shift'] });
      assert.deepEqual(await selected(), [item(0), item(5), item(4), item(3)]);
      await row(item(4)).click({ modifiers: [modifier] });
      assert.deepEqual(await selected(), [item(0), item(5), item(3)]);
    });
  }

  await t.test('ranges cross virtualized rows without selecting collapsed descendants', async () => {
    await reset();
    await row(item(1)).click();
    await page.locator('#body-list').evaluate((list) => {
      list.scrollTop = list.scrollHeight;
    });
    await row(item(49)).waitFor();
    assert.equal(await row(item(1)).count(), 0, 'the anchor is outside the DOM window');
    await row(item(49)).click({ modifiers: ['Shift'] });
    assert.deepEqual(await selected(), children.slice(1));
  });

  await t.test('expanded children participate in ranges and twisties preserve the anchor', async () => {
    await reset();
    await row(item(1)).click();
    await page.locator('li[data-path="/World/Item_02_Group"] .twisty').click();
    await row('/World/Item_02_Group/Child').waitFor();
    await row(item(4)).click({ modifiers: ['Shift'] });
    assert.deepEqual(await selected(), [
      item(1),
      item(2),
      '/World/Item_02_Group',
      '/World/Item_02_Group/Child',
      item(3),
      item(4),
    ]);
  });

  await t.test('ranges follow filters and a filtered-out anchor starts a new range', async () => {
    await reset();
    await row(item(1)).click();
    await page.locator('#stage-filter').fill('Cube');
    await row(item(5)).click({ modifiers: ['Shift'] });
    assert.deepEqual(await selected(), [item(1), item(2), item(3), item(4), item(5)]);
    await page.locator('#stage-filter').fill('Item_04');
    await row(item(4)).click({ modifiers: ['Shift'] });
    assert.deepEqual(await selected(), [item(4)]);
  });

  await t.test('external selection and scene resets update the range anchor', async () => {
    await reset();
    await row(item(0)).click();
    await page.evaluate(async (path) => {
      ((await import('/' + 'selection.js')) as typeof Selection).set([path]);
    }, item(2));
    await row(item(4)).click({ modifiers: ['Shift'] });
    assert.deepEqual(await selected(), [item(2), '/World/Item_02_Group', item(3), item(4)]);
    await page.evaluate(async () => {
      const state = (await import('/' + 'state.js')) as typeof State;
      const sim = state.get('sim');
      if (!sim) throw new Error('Missing simulation state');
      state.set('sim', { ...sim, generation: sim.generation + 1, scene: { ...sim.scene, path: 'another.usda' } });
    });
    await row(item(0)).waitFor();
    assert.deepEqual(await selected(), []);
    await row(item(4)).click({ modifiers: ['Shift'] });
    assert.deepEqual(await selected(), [item(4)]);
  });
  assert.deepEqual(errors, []);
});
