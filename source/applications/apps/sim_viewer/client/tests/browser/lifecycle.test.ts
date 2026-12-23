// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import type { Capture, Selection, API } from '../framework.ts';
import { closeAfterTest, firstFrameTimeout, installBrowserAssertions, waitForFirstFrame } from './assertions.ts';
import { browserAPI, simulationState } from './api.ts';

import test from 'node:test';
import assert from 'node:assert/strict';
import { fileURLToPath } from 'node:url';
import { chromium } from 'playwright';

test(
  'Viewer survives repeated reset, scene replacement, selection, and browser reconnect',
  { timeout: 300_000 + firstFrameTimeout },
  async (t) => {
    const url = process.env.SIM_VIEWER_TEST_URL;
    assert.ok(url, 'Use a dedicated viewer host; this test replaces its scene');
    const browser = await chromium.launch();
    closeAfterTest(
      t,
      'lifecycle',
      () => page,
      () => browser.close(),
    );
    const page = await browser.newPage({ viewport: { width: 1440, height: 900 } });
    await installBrowserAssertions(page);
    const errors: string[] = [];
    page.on('pageerror', (error) => errors.push(error.message));
    const call = browserAPI(page);
    const wait = async (predicate: () => Promise<unknown>) => {
      const deadline = Date.now() + 30_000;
      while (Date.now() < deadline) {
        if (await predicate()) return;
        await page.waitForTimeout(50);
      }
      assert.fail(`Timed out: ${predicate.toString()}`);
    };
    const state = () => simulationState(page);
    const ready = (expected: string) =>
      wait(async () => {
        const sim = await state();
        return sim.run_state === expected && !sim.resetting && !sim.scene.loading;
      });
    const capture = () =>
      page.evaluate(
        () =>
          [
            ...document.querySelectorAll<HTMLCanvasElement | HTMLVideoElement | HTMLImageElement>('.viewport-image'),
          ].find((node) => !node.hidden && node.frameMetadata?.capture)?.frameMetadata?.capture,
      );
    const freshFrame = async (previous: Capture | undefined, generation?: number) =>
      wait(async () => {
        const next = await capture();
        return (
          next &&
          (generation === undefined || next.generation === String(generation)) &&
          next.capture_id !== previous?.capture_id
        );
      });
    const presentation = async () => {
      if (process.env.SIM_VIEWER_TEST_PRESENTATION !== 'webrtc') return;
      await wait(() =>
        page.evaluate(() =>
          [...document.querySelectorAll<HTMLVideoElement>('video.viewport-image')].some(
            (node) => !node.hidden && node.readyState >= 2 && node.frameMetadata?.capture,
          ),
        ),
      );
    };
    const select = (path: string) =>
      page.evaluate(async (value) => ((await import('/' + 'selection.js')) as typeof Selection).set([value]), path);
    await page.goto(url);
    await waitForFirstFrame(page);
    await wait(() => page.evaluate(async () => Boolean(((await import('/' + 'api.js')) as typeof API).session())));
    await ready('stopped');
    for (let cycle = 0; cycle < 3; cycle++) {
      for (const scene of ['pyramid', 'falling_cube']) {
        const path = fileURLToPath(new URL(`../../../host/scenes/${scene}.usda`, import.meta.url));
        await call('openScene', path);
        await ready('stopped');
        const before = await capture();
        await call('submit', 'play');
        await ready('playing');
        await freshFrame(before);
        await presentation();
        for (const prim of ['/World', '/World/Ground', scene === 'pyramid' ? '/World/Projectile' : '/World/Cube']) {
          await select(prim);
        }
        await call('submit', 'pause');
        await ready('paused');
        await call('submit', 'play');
        await ready('playing');
        await page.waitForTimeout(500);
        const generation = (await state()).generation;
        const started = Date.now();
        await page.locator('[title="Stop (Ctrl+.)"]').click();
        await select('/World/Ground');
        await ready('stopped');
        const reset = await state();
        assert.ok(reset.generation > generation, 'Stop must replace the simulated world');
        t.diagnostic(`${scene} reset ${cycle + 1}: ${Date.now() - started} ms`);
        assert.equal(reset.sim_time_ns, 0, 'Play must start from the reset world');
        await page.locator('[title="Play (Space)"]').click();
        await ready('playing');
        await wait(async () => {
          const sim = await state();
          return (
            sim.run_state === 'playing' && sim.generation === reset.generation && sim.sim_time_ns > reset.sim_time_ns
          );
        });
        // A delayed stopped frame can arrive after Play. Require another capture on the active surface.
        await freshFrame(await capture(), reset.generation);
        await freshFrame(await capture(), reset.generation);
        const restarted = await state();
        assert.equal(restarted.generation, reset.generation, 'Play must resume the world created by Stop');
        assert.equal(restarted.run_state, 'playing');
        await call('submit', 'pause');
        await call('submit', 'stop');
        await ready('stopped');
        await call('submit', 'play');
        await ready('playing');
        const running = await capture();
        await freshFrame(running);
        // Replace a running scene, then reconnect while playing in the replacement.
        await call('openScene', path);
        await ready('stopped');
        await call('submit', 'play');
        await ready('playing');
        await page.reload();
        await wait(() => page.evaluate(async () => Boolean(((await import('/' + 'api.js')) as typeof API).session())));
        await ready('playing');
        await freshFrame(undefined);
        await presentation();
        await call('submit', 'pause');
        await ready('paused');
        await call('openScene', path);
        await ready('stopped');
      }
    }
    assert.deepEqual(errors, []);
  },
);
