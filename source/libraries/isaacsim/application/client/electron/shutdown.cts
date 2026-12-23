// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import { createInterface } from 'node:readline';
export type LifecycleApp = Electron.App & { isQuitting?: boolean };

/**
 * Dismiss the window immediately, then wait for host teardown before exiting.
 * Desktop entry points must use launch.cts: its separate process bounds native
 * Chromium teardown, which can block this process and prevent timers from firing.
 */
function registerShutdown(
  app: LifecycleApp,
  signals: NodeJS.Process,
  getWindow: () => Electron.BrowserWindow | null,
  stopHost: () => Promise<string>,
  reportError: (...values: unknown[]) => void = console.error,
) {
  let started = false;
  const finish = (code: number) => {
    // Let Chromium release its GPU process as part of normal exit. The outer
    // launcher bounds this call and drains the process group if teardown stalls.
    app.exit(code);
  };
  const shutdown = () => {
    if (started) return;
    started = true;
    app.isQuitting = true;
    // Window close needs the same outer deadline as terminal cancellation, even
    // when native presentation cleanup or app.exit stops making progress.
    if (signals.connected) signals.send?.({ type: 'shutdown-started' }, () => {});
    const window = getWindow();
    if (window && !window.isDestroyed()) {
      window.hide();
      // Destroying a window can itself stall in Chromium GPU teardown. Keep it
      // hidden until host cleanup finishes, then app.exit closes it without unload.
    }
    Promise.resolve()
      .then(stopHost)
      .then(
        (outcome) => finish(outcome === 'survived' ? 1 : 0),
        (error) => {
          reportError('[host] shutdown failed', error);
          return finish(1);
        },
      );
  };
  app.on('before-quit', (event) => {
    event.preventDefault();
    shutdown();
  });
  app.on('window-all-closed', shutdown);
  if (signals.platform === 'win32') {
    const onCommand = (message: unknown) => {
      if (message === 'shutdown') shutdown();
    };
    signals.on('message', onCommand);
    if (signals.stdin) createInterface({ input: signals.stdin }).on('line', onCommand);
  }
  for (const signal of ['SIGINT', 'SIGTERM', 'SIGHUP']) signals.on(signal, shutdown);
  // A killed launcher cannot forward a signal; loss of its private IPC channel
  // still tells this desktop to release its host and GPU resources.
  signals.on('disconnect', shutdown);
  return shutdown;
}

export { registerShutdown };
