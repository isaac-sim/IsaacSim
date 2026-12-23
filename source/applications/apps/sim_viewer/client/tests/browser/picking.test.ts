// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import type { API, Selection, State } from '../framework.ts';
import { closeAfterTest, firstFrameTimeout, installBrowserAssertions, waitForFirstFrame } from './assertions.ts';

import test from 'node:test';
import assert from 'node:assert/strict';
import { chromium } from 'playwright';

const timeout = 180_000 + firstFrameTimeout;

test('live OVRTX canvas clicks select the cube and empty space clears selection', { timeout }, async (t) => {
  const url = process.env.SIM_VIEWER_TEST_URL;
  assert.ok(url, 'Set SIM_VIEWER_TEST_URL to the client URL printed by a dedicated OVRTX sample-scene host');
  const browser = await chromium.launch();
  closeAfterTest(
    t,
    'picking',
    () => page,
    () => browser.close(),
  );
  const page = await browser.newPage({ viewport: { width: 1280, height: 800 } });
  await installBrowserAssertions(page);
  page.setDefaultTimeout(30_000);
  const errors: string[] = [];
  page.on('pageerror', (error) => errors.push(error.message));
  await page.goto(url);
  await waitForFirstFrame(page);
  await page.waitForFunction(async () => Boolean(((await import('/' + 'api.js')) as typeof API).session()));
  const renderer = await page.evaluate(async () => (await (await fetch('/capabilities')).json()).renderer);
  assert.equal(renderer, 'full.rtx', 'This test requires the real OVRTX renderer');

  const pane = page.locator('.viewport-pane[data-view="0"]');
  const canvas = pane.locator('canvas.viewport-image:not([hidden])');
  await canvas.waitFor();
  assert.equal(
    await pane.locator('img.viewport-image').isVisible(),
    false,
    'Exercise the HTTP canvas path, with the legacy image hidden',
  );

  const before = await canvas.evaluate(
    (element: HTMLCanvasElement) => window.testPresent(element.frameMetadata).capture.capture_id,
  );
  await page.evaluate(async () => {
    const api = (await import('/' + 'api.js')) as typeof API;
    await api.submit('pause');
    await api.camera({ frame: ['/World/Cube'] }, 0);
    ((await import('/' + 'selection.js')) as typeof Selection).clear();
  });
  await page.waitForFunction((previous) => {
    const surface = document.querySelector<HTMLCanvasElement>('.viewport-pane[data-view="0"] canvas:not([hidden])');
    return surface?.frameMetadata && surface.frameMetadata.capture.capture_id !== previous;
  }, before);

  // Inspect the delivered JPEG pixels, so a successful /selection response alone cannot pass this test.
  await page.evaluate(() => {
    window.orangeOutlinePixels = () => {
      const surface = document.querySelector<HTMLCanvasElement>('.viewport-pane[data-view="0"] canvas:not([hidden])');
      const pixels = window
        .testPresent(window.testPresent(surface).getContext('2d'))
        .getImageData(0, 0, window.testPresent(surface).width, window.testPresent(surface).height).data;
      let count = 0;
      for (let index = 0; index < pixels.length; index += 4) {
        const [red, green, blue] = pixels.subarray(index, index + 3);
        if (
          window.testPresent(red) > 180 &&
          window.testPresent(green) > 70 &&
          window.testPresent(green) < 210 &&
          window.testPresent(blue) < 85 &&
          window.testPresent(red) > window.testPresent(green) * 1.25
        )
          count++;
      }
      return count;
    };
  });
  const unselectedPixels = await page.evaluate(() => window.orangeOutlinePixels());

  async function clickFrame(x: number, y: number) {
    const point = await canvas.evaluate(
      (surface: HTMLCanvasElement, coordinates) => {
        const rect = surface.getBoundingClientRect();
        const scale = Math.min(rect.width / surface.width, rect.height / surface.height);
        const width = surface.width * scale,
          height = surface.height * scale;
        return {
          x: rect.left + (rect.width - width) / 2 + coordinates.x * width,
          y: rect.top + (rect.height - height) / 2 + coordinates.y * height,
        };
      },
      { x, y },
    );
    const [response] = await Promise.all([
      page.waitForResponse(
        (response) => new URL(response.url()).pathname === '/pick' && response.request().method() === 'POST',
      ),
      page.mouse.click(point.x, point.y),
    ]);
    assert.equal(response.status(), 200, await response.text());
    return response.json();
  }

  for (const mode of ['paused', 'playing']) {
    await t.test(`picking while ${mode}`, async () => {
      await page.evaluate(
        async (mode) => ((await import('/' + 'api.js')) as typeof API).submit(mode === 'playing' ? 'play' : 'pause'),
        mode,
      );
      await page.waitForFunction(
        async (mode) => ((await import('/' + 'state.js')) as typeof State).get('sim')?.run_state === mode,
        mode,
      );
      const timeBefore = await page.evaluate(async () => (await (await fetch('/state')).json()).sim_time_ns);
      const hit = await clickFrame(0.5, 0.5);
      assert.equal(hit.hits[0]?.prim_path, '/World/Cube');
      await page.locator('#body-list li.selected[data-path="/World/Cube"]').waitFor();
      await page.waitForFunction(
        () => document.querySelector<HTMLElement>('#property-body .hint.mono')?.textContent === '/World/Cube',
      );
      assert.deepEqual(
        await page.evaluate(async () => ((await import('/' + 'selection.js')) as typeof Selection).get()),
        ['/World/Cube'],
      );
      await page.waitForFunction((baseline) => window.orangeOutlinePixels() > baseline + 20, unselectedPixels);

      const miss = await clickFrame(0.01, 0.01);
      assert.deepEqual(miss.hits, []);
      await page.waitForFunction(
        async () => ((await import('/' + 'selection.js')) as typeof Selection).get().length === 0,
      );
      assert.equal(await page.locator('#body-list li.selected').count(), 0);
      await page.waitForFunction((baseline) => window.orangeOutlinePixels() <= baseline + 5, unselectedPixels);
      if (mode === 'paused') {
        assert.equal(
          await page.evaluate(async () => (await (await fetch('/state')).json()).sim_time_ns),
          timeBefore,
          'Picking must not advance paused simulation time',
        );
      }
    });
  }
  async function stopAndWaitForReset() {
    const generation = await page.evaluate(async () => (await (await fetch('/state')).json()).generation);
    await page.evaluate(async () => ((await import('/' + 'api.js')) as typeof API).submit('stop'));
    await page.waitForFunction(async (previous) => {
      const state = await (await fetch('/state')).json();
      return state.generation > previous && state.presentation_time_ns > 0 && state.run_state === 'stopped';
    }, generation);
    await page.waitForFunction((previous) => {
      const surface = document.querySelector<HTMLCanvasElement>('.viewport-pane[data-view="0"] canvas:not([hidden])');
      const generation = surface?.frameMetadata?.capture.generation;
      return generation !== undefined && BigInt(generation) > BigInt(previous);
    }, generation);
  }

  // The playing case can leave the falling cube below the camera's center ray.
  // Wait for the original pose in a rendered frame before testing selection persistence.
  await stopAndWaitForReset();
  await t.test('selection outline survives a same-scene reset', async () => {
    assert.equal((await clickFrame(0.5, 0.5)).hits[0]?.prim_path, '/World/Cube');
    await page.waitForFunction((baseline) => window.orangeOutlinePixels() > baseline + 20, unselectedPixels);
    await stopAndWaitForReset();
    await page.waitForFunction((baseline) => window.orangeOutlinePixels() > baseline + 20, unselectedPixels);
    assert.deepEqual(
      await page.evaluate(async () => ((await import('/' + 'selection.js')) as typeof Selection).get()),
      ['/World/Cube'],
    );
    assert.deepEqual((await clickFrame(0.01, 0.01)).hits, []);
    await page.waitForFunction((baseline) => window.orangeOutlinePixels() <= baseline + 5, unselectedPixels);
  });
  assert.deepEqual(errors, []);
});
