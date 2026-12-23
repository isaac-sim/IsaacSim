// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import type { TestContext } from 'node:test';
import { join } from 'node:path';
import type { Page } from 'playwright';
export async function installBrowserAssertions(page: Page) {
  const install = () => {
    window.testPresent = <T>(value: T): NonNullable<T> => {
      if (value === null || value === undefined) throw new Error('Expected a value in browser test');
      return value;
    };
  };
  await page.addInitScript(install);
  await page.evaluate(install);
}

// The pinned Node 26 runtime exposes the outcome in after hooks. Its Node 24 types omit this property.
export function closeAfterTest(t: TestContext, name: string, page: () => Page, close: () => Promise<void>) {
  let saved = false;
  const captureFailure = async (context: TestContext) => {
    const directory = process.env.SIM_VIEWER_TEST_FAILURE_DIR;
    if (!saved && directory && 'passed' in context && !context.passed) {
      try {
        await page().screenshot({ path: join(directory, name + '.png'), timeout: 5_000 });
        saved = true;
      } catch {
        t.diagnostic('No screenshot available for this failure');
      }
    }
  };
  // Node reports failed subtests separately from the parent in after hooks.
  t.afterEach(captureFailure);
  t.after(async () => {
    await captureFailure(t);
    await close();
  });
}

// SERVICE_READY only announces the listener. Allow the first viewport to compile RTX shaders.
export const firstFrameTimeout = process.env.SIM_VIEWER_TEST_MANAGED === '1' ? 240_000 : 0;
export async function waitForFirstFrame(page: Page) {
  if (!firstFrameTimeout) return;
  await page.waitForFunction(
    () =>
      Boolean(
        document.querySelector<HTMLCanvasElement>('.viewport-pane[data-view="0"] canvas.viewport-image:not([hidden])')
          ?.frameMetadata?.capture,
      ),
    undefined,
    { timeout: firstFrameTimeout },
  );
}
