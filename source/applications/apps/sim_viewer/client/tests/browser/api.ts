// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import type { HostProtocol, API } from '../framework.ts';
import type { Page } from 'playwright';
type Methods = Pick<typeof API, 'openScene' | 'submit' | 'editing' | 'writeProperty' | 'manipulate'>;
type Call = <K extends keyof Methods>(
  method: K,
  ...args: Parameters<Methods[K]>
) => Promise<Awaited<ReturnType<Methods[K]>>>;
export function browserAPI(page: Page): Call {
  // Playwright serializes this transport; the public signature ties each API method to its arguments and result.
  return (async (method: keyof Methods, ...args: unknown[]) => {
    for (let attempt = 0; ; attempt++) {
      try {
        return await page.evaluate(
          async ({ method, args }) => {
            const api = (await import('/' + 'api.js')) as typeof API;
            const invoke = api[method] as (...args: unknown[]) => Promise<unknown>;
            return invoke(...args);
          },
          { method, args },
        );
      } catch (error) {
        if (
          method !== 'editing' ||
          !(error instanceof Error) ||
          !error.message.includes('world is loading') ||
          attempt >= 100
        )
          throw error;
        await page.waitForTimeout(30);
      }
    }
  }) as Call;
}
/** Read the property inspection of `paths` through the page's own API module. */
export async function inspectPrims(page: Page, paths: readonly string[]) {
  return page.evaluate(async (paths) => {
    const api = (await import('/' + 'api.js')) as typeof API;
    return api.properties.inspect(paths);
  }, paths);
}
export async function simulationState(page: Page) {
  return page.evaluate(async () => {
    const api = (await import('/' + 'api.js')) as typeof API;
    const { simulationState } = (await import('/' + 'host-protocol.js')) as typeof HostProtocol;
    return simulationState(await api.state(), 'simulation state');
  });
}
