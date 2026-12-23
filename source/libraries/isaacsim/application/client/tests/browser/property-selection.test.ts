// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import test from 'node:test';
import assert from 'node:assert/strict';
import { createServer } from 'node:http';
import { readFile } from 'node:fs/promises';
import { chromium } from 'playwright';
import { attribute, connection, primMetadata, simulation, simulations } from '../helpers/host-fixtures.ts';
import { record } from '../../dist/renderer/protocol.js';

const renderer = new URL('../../dist/renderer/', import.meta.url);

for (const paths of [['/A'], ['/A', '/B']]) {
  test(`browser edits ${paths.length} selected prims through the same component command`, async (t) => {
    const positions = [
      [1, 2, 3],
      [1, 5, 8],
    ].slice(0, paths.length);
    const enabled = paths.map(() => false);
    const writes: Record<string, unknown>[] = [];
    let inspectionTime = 1;
    let inspections = 0;
    let velocity = -3;
    const transforms = paths.map((_, index) => ({
      matrix: [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 1, 2, 3 + index, 1],
      position: [1, 2, 3 + index],
      rotation: [0, 0, 0],
      scale: [1, 1, 1],
    }));
    const metadata = primMetadata({
      paths,
      attributes: [
        attribute({ name: 'orientation', type_name: 'quatf', lanes: 4 }),
        attribute({ name: 'tint', type_name: 'color3f', lanes: 3 }),
        attribute({ name: 'rgba', type_name: 'color4f', lanes: 4 }),
        attribute({ name: 'clippingRange', type_name: 'float2', lanes: 2 }),
        attribute({ name: 'points', display_name: 'Points', type_name: 'point3f[]', lanes: 3, is_array: true }),
        attribute({ name: 'enabled', type_name: 'bool', value_type: 'boolean', lanes: 1 }),
        attribute({ name: 'physics:velocity', display_name: 'Velocity', type_name: 'vector3f', lanes: 3 }),
        attribute({ name: 'xformOp:translate', display_name: 'Translate', type_name: 'double3', lanes: 3 }),
        attribute({
          name: 'position',
          type_name: 'float3',
          lanes: 3,
        }),
      ],
    });
    const server = createServer(async (request, response) => {
      const url = new URL(request.url ?? '/', 'http://fixture.test');
      const json = (value: unknown) => {
        response.setHeader('content-type', 'application/json');
        response.end(JSON.stringify(value));
      };
      try {
        if (url.pathname === '/connect') return json(connection());
        if (url.pathname === '/state') return json(simulation());
        if (url.pathname === '/simulations') return json(simulations('one'));
        if (url.pathname === '/prim/metadata') return json(metadata);
        if (url.pathname === '/prim/inspection') {
          inspections++;
          return json({
            generation: 0,
            state: 'ready',
            time_ns: String(inspectionTime),
            objects: Object.fromEntries(
              paths.map((path, index) => [
                path,
                {
                  pose: null,
                  transform: transforms[index],
                  values: { 'physics:velocity': [0, 0, velocity] },
                },
              ]),
            ),
          });
        }
        if (url.pathname.endsWith(':read'))
          return json({
            read_watermark_ns: 1,
            result_sets: [
              {
                simulation_time_ns: 1,
                attributes: [
                  'usd-path',
                  'position',
                  'xformOp:translate',
                  'physics:velocity',
                  'enabled',
                  'points',
                  'orientation',
                  'tint',
                  'rgba',
                  'clippingRange',
                ],
                columns: [
                  { packed_string: { values: paths } },
                  { packed_float3: { values: positions } },
                  { packed_double3: { values: paths.map(() => [4, 5, 6]) } },
                  { packed_float3: { values: paths.map(() => [0, 0, 0]) } },
                  { packed_bool: { values: enabled } },
                  {
                    packed_float3_array: {
                      values: paths.map(() => [
                        [1, 2, 3],
                        [4, 5, 6],
                      ]),
                    },
                  },
                  { packed_quatf: { values: paths.map((_, i) => [1, i, 0, 0]) } },
                  { packed_float3: { values: paths.map((_, i) => [1, i, 0]) } },
                  { packed_float4: { values: paths.map((_, i) => [1, i, 0, 1]) } },
                  { packed_float2: { values: paths.map((_, i) => [1, 100 + i]) } },
                ],
              },
            ],
          });
        if (url.pathname.endsWith('/world-state:write')) {
          let body = '';
          for await (const chunk of request) body += String(chunk);
          const command = record(JSON.parse(body), 'command');
          const component = Number(url.searchParams.get('component'));
          const update = (command.write as { update: { columns: { packed_float3: { values: number[][] } }[] } }[])[0]!
            .update;
          writes.push({ ...command, component });
          positions.forEach((position, i) => {
            position[component] = update.columns[0]!.packed_float3.values[i]![component]!;
          });
          return json({});
        }
        if (url.pathname === '/') {
          response.setHeader('content-type', 'text/html');
          response.end(`<link rel="stylesheet" href="/style.css"><div id="property-pane"><div id="property-body"></div></div>
            <script type="module">
              import * as api from '/api.js';
              import * as state from '/state.js';
              import * as selection from '/selection.js';
              import { mount } from '/panes/property.js';
              api.configure(location.origin);
              const { session } = await api.connect();
              state.set('session', session);
              state.set('sim', ${JSON.stringify(simulation())});
              selection.set(${JSON.stringify(paths)});
              mount(document, {
                properties: api.properties, state, selection, errors: state,
                signal: new AbortController().signal,
              });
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
    const errors: string[] = [];
    page.on('pageerror', (error) => errors.push(error.message));
    const address = server.address();
    assert.ok(address && typeof address !== 'string');
    await page.goto(`http://127.0.0.1:${address.port}`);
    const checkBooleanRefresh = async () => {
      if (paths.length !== 2) return;
      const checkbox = page.locator('[data-attribute-name="enabled"] input');
      for (const values of [
        [false, true],
        [true, true],
        [true, false],
        [false, false],
      ]) {
        enabled.splice(0, enabled.length, ...values);
        inspectionTime++;
        const mixed = values[0] !== values[1];
        const checked = !mixed && values[0];
        await page.waitForFunction(
          ({ mixed, checked }) => {
            const input = document.querySelector<HTMLInputElement>('[data-attribute-name="enabled"] input');
            return input && input.hasAttribute('data-mixed') === mixed && input.checked === checked;
          },
          { mixed, checked },
          { timeout: 5000 },
        );
        assert.equal(await checkbox.evaluate((input: HTMLInputElement) => input.indeterminate), mixed);
        assert.equal(await checkbox.isDisabled(), true);
        assert.equal(await checkbox.getAttribute('aria-checked'), mixed ? 'mixed' : null);
      }
    };
    const lane = page.locator('[data-edit-name="position"] [data-lane="1"]');
    try {
      await lane.waitFor({ timeout: 5000 });
    } catch (error) {
      throw new Error((await page.locator('body').innerText()) + '\n' + errors.join('\n'), { cause: error });
    }
    const checkLabels = async () => {
      for (const [name, labels] of [
        ['orientation', ['W', 'X', 'Y', 'Z']],
        ['tint', ['R', 'G', 'B']],
        ['rgba', ['R', 'G', 'B', 'A']],
        ['clippingRange', ['near', 'far']],
      ] as const) {
        const row = page.locator(`[data-attribute-name="${name}"]`);
        if (paths.length === 1) assert.deepEqual(await row.locator('.vlabel').allTextContents(), labels);
        else {
          const cells = await row.locator('[data-lane]').allTextContents();
          assert.deepEqual(
            cells.map((text) => text.split(':')[0]),
            labels,
          );
          assert.equal(cells[1], `${labels[1]}: mixed`);
        }
      }
    };
    const checkArrays = async () => {
      const row = page.locator('[data-attribute-name="points"]');
      assert.match(await row.innerText(), /Points/);
      assert.equal(await row.getAttribute('data-edit-name'), null);
      if (paths.length > 1) {
        assert.match(await row.innerText(), /Not visualized for multiple selections/);
        assert.doesNotMatch(await row.innerText(), /unreadable|mixed/);
        assert.equal(await row.locator('.cell').count(), 0);
      } else {
        assert.doesNotMatch(await row.innerText(), /Not visualized/);
        assert.ok((await row.locator('.cell').count()) > 0);
      }
    };
    await checkArrays();
    await checkLabels();
    assert.match(await lane.innerText(), paths.length === 1 ? /2/ : /mixed/);
    assert.equal(await page.locator('h3[data-group="Authored transform"]').count(), 1);
    assert.equal(await page.locator('.simulation-properties').count(), 0);
    // Blurring an untouched mixed field must not replace it with zero or a representative value.
    await lane.dblclick();
    await page.locator('input.attr-typing').press('Tab');
    assert.equal(writes.length, 0);
    await lane.dblclick();
    await page.locator('input.attr-typing').fill('9');
    await page.locator('input.attr-typing').press('Enter');
    await page.waitForFunction(() =>
      document.querySelector('[data-edit-name="position"] [data-lane="1"]')?.textContent?.includes('9'),
    );
    assert.equal(writes.length, 1);
    assert.equal(writes[0]?.component, 1);
    assert.deepEqual(writes[0]?.write, [
      {
        update: {
          keys: { packed_string: { values: paths } },
          attributes: ['position'],
          columns: [
            {
              packed_float3: {
                values: [
                  [1, 9, 3],
                  [1, 9, 8],
                ].slice(0, paths.length),
              },
            },
          ],
        },
      },
    ]);
    assert.deepEqual(
      positions,
      [
        [1, 9, 3],
        [1, 9, 8],
      ].slice(0, paths.length),
    );
    assert.deepEqual(errors, []);
    assert.equal(await page.locator('[data-live-pose], .live-pose').count(), 0);
    for (const attribute of metadata.attributes) attribute.writable = false;
    await page.evaluate(async () => {
      const state = (await import('/' + 'state.js')) as typeof import('../../dist/renderer/state.js');
      const sim = state.get('sim');
      if (!sim) throw new Error('Missing simulation state');
      state.set('sim', { ...sim, run_state: 'playing' });
    });
    await page.waitForFunction(() => document.querySelector('.attr.locked') !== null);
    // Change data after the playing-state render: only inspection polling can update these rows.
    for (const position of positions) position[1] = 12;
    inspectionTime++;
    await page.waitForFunction(() =>
      [...document.querySelectorAll('.attr')].some(
        (row) =>
          row.querySelector('.attr-name')?.getAttribute('title') === 'position' &&
          row.querySelector('[data-lane="1"]')?.textContent?.includes('12'),
      ),
    );
    assert.ok(inspections > 0);
    await checkBooleanRefresh();

    await checkArrays();
    await checkLabels();
    if (paths.length === 2) {
      const positionRow = page.locator('[data-attribute-name="position"]');
      // Keep the first value and overall ambiguity unchanged while the mixed axis moves.
      positions[1] = [1, 5, 3];
      inspectionTime++;
      await page.waitForFunction(
        () => document.querySelector('[data-attribute-name="position"] [data-lane="1"]')?.textContent === 'Y: mixed',
        undefined,
        { timeout: 5000 },
      );
      assert.equal(await positionRow.locator('[data-lane="2"]').innerText(), 'Z: 3');
      positions[1] = [1, 12, 8];
      inspectionTime++;
      await page.waitForFunction(
        () => document.querySelector('[data-attribute-name="position"] [data-lane="1"]')?.textContent === 'Y: 12',
        undefined,
        { timeout: 5000 },
      );
      assert.equal(await positionRow.locator('[data-lane="2"]').innerText(), 'Z: mixed');
    }
    const velocityRow = page.locator('.attr').filter({ has: page.locator('.attr-name[title="physics:velocity"]') });
    assert.match(await velocityRow.innerText(), /-3/);
    assert.equal(await page.locator('[data-live-pose], .live-pose').count(), 0);
    const transformRow = (name: string) => page.locator(`[data-simulation-field="${name}"]`);
    assert.equal(await page.locator('.attr-group h3').first().getAttribute('data-group'), 'Simulation');
    assert.match(await transformRow('position').innerText(), paths.length === 1 ? /3/ : /mixed/);
    assert.match(await transformRow('linear-velocity').innerText(), /-3/);
    assert.equal(await page.locator('.attr-name[title="xformOp:translate"]').count(), 1);
    assert.match(
      await page.locator('.attr-name[title="xformOp:translate"]').locator('..').locator('..').innerText(),
      /6/,
    );
    // A poll between pointerdown and pointerup must not replace the clicked heading.
    for (const group of ['Authored transform', 'Simulation']) {
      const heading = page.locator(`h3[data-group="${group}"]`);
      await heading.scrollIntoViewIfNeeded();
      const bounds = await heading.boundingBox();
      assert.ok(bounds);
      await page.mouse.move(bounds.x + 30, bounds.y + bounds.height / 2);
      await page.mouse.down();
      velocity--;
      inspectionTime++;
      await page.waitForFunction(
        (expected) =>
          document.querySelector('[data-simulation-field="linear-velocity"]')?.textContent?.includes(String(expected)),
        velocity,
      );
      await page.mouse.up();
      assert.equal(
        await heading
          .locator('..')
          .locator(group === 'Simulation' ? '.simulation-content' : '.attr-rows')
          .count(),
        0,
      );
      await heading.click();
      assert.equal(
        await heading
          .locator('..')
          .locator(group === 'Simulation' ? '.simulation-content' : '.attr-rows')
          .count(),
        1,
      );
    }
    await page.locator('[data-raw-transform] summary').click();
    assert.equal(await page.locator('[data-raw-transform]').getAttribute('open'), '');
    for (const transform of transforms) transform.position[2] = 20;
    inspectionTime++;
    await page.waitForFunction(() =>
      document.querySelector('[data-simulation-field="position"]')?.textContent?.includes('20'),
    );
    await page.evaluate(async () => {
      const state = (await import('/' + 'state.js')) as typeof import('../../dist/renderer/state.js');
      state.set('sim', { ...state.get('sim')!, run_state: 'paused' });
    });
    for (const transform of transforms) {
      transform.position[2] = 25;
      transform.rotation[1] = 45;
      transform.scale[0] = 2;
    }
    velocity = -7;
    inspectionTime++;
    await page.waitForFunction(() =>
      document.querySelector('[data-simulation-field="position"]')?.textContent?.includes('25'),
    );
    assert.match(await transformRow('rotation').innerText(), /45/);
    assert.match(await transformRow('scale').innerText(), /2/);
    assert.match(await velocityRow.innerText(), /-7/);
    assert.match(await transformRow('linear-velocity').innerText(), /-7/);
    assert.equal(await page.locator('[data-raw-transform]').getAttribute('open'), '');
    await checkBooleanRefresh();
    await checkArrays();
    await checkLabels();
    for (const attribute of metadata.attributes) attribute.writable = true;
    await page.evaluate(async () => {
      const state = (await import('/' + 'state.js')) as typeof import('../../dist/renderer/state.js');
      state.set('sim', { ...state.get('sim')!, run_state: 'stopped' });
    });
    await page.locator('[data-edit-name="xformOp:translate"]').waitFor();
    assert.match(await page.locator('[data-edit-name="xformOp:translate"]').innerText(), /6/);
    assert.equal(await page.locator('.simulation-properties').count(), 0);
    assert.doesNotMatch(await velocityRow.innerText(), /-7/);
    // The server keeps ordinary runtime properties editable during playback.
    metadata.attributes.find((attribute) => attribute.name === 'position')!.writable = true;
    await page.evaluate(async () => {
      const state = await import('/' + 'state.js');
      const sim = state.get('sim');
      state.set('sim', { ...sim, run_state: 'paused' });
    });
    await lane.dblclick();
    await page.locator('input.attr-typing').fill('15');
    inspectionTime++;
    await page.waitForTimeout(150);
    await page.locator('input.attr-typing').press('Enter');
    await page.waitForFunction(() =>
      document.querySelector('[data-edit-name="position"] [data-lane="1"]')?.textContent?.includes('15'),
    );
    assert.equal(writes.length, 2);
    assert.ok(positions.every((position) => position[1] === 15));
    assert.deepEqual(errors, []);
  });
}
