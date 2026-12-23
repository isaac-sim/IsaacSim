// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import { createInterface } from 'node:readline';

import { spawn } from 'node:child_process';
import { configureElectronSystemBus } from './dbus-launch.cjs';
import { graphicsLaunch } from './graphics-launch.cjs';
import { GRACE_MS, KILL_GRACE_MS, stopProcessTree } from './host-teardown.cjs';

// Host shutdown gets both grace periods, followed by one second for Chromium exit.
// Forced cleanup then needs at most GRACE_MS + 1000, keeping the total (14 s)
// below the Python owner and Pixi launcher's 15 s deadlines.
const SHUTDOWN_TIMEOUT_MS = GRACE_MS + KILL_GRACE_MS + 1000;

const launch = graphicsLaunch({ args: process.argv.slice(2) });
configureElectronSystemBus(launch.env);
delete launch.env.ELECTRON_RUN_AS_NODE;
// Let Electron finish host teardown before its Chromium children receive terminal signals.
const executable = process.env.ISAACSIM_ELECTRON_EXECUTABLE || require('@isaacsim/application-runtime').executable();
const child = spawn(executable, launch.args, {
  env: launch.env,
  stdio: [
    process.platform === 'win32' ? 'pipe' : 'inherit',
    'inherit',
    process.platform === 'linux' ? 'pipe' : 'inherit',
    'ipc',
  ],
  detached: process.platform !== 'win32',
});
// The GUI owns detached host groups. Retain their identities outside that process
// so a crash cannot leave a host listening after its window has disappeared.
const hosts = new Set<number>();
child.on('message', (message: unknown) => {
  if (!message || typeof message !== 'object') return;
  const { type, pid } = message as { type?: string; pid?: number };
  if (type === 'shutdown-started') {
    startWatchdog();
    return;
  }
  if (!Number.isSafeInteger(pid) || !pid || pid <= 0) return;
  if (type === 'host-started') hosts.add(pid);
  if (type === 'host-stopped') hosts.delete(pid);
});
let stopping = false;
let watchdog: NodeJS.Timeout | undefined;
let cleanup: Promise<void> | undefined;
const cleanChildren = (forced = false) => {
  if (cleanup) return cleanup;
  cleanup = (async () => {
    const options = forced ? { graceMs: 0, killGraceMs: 1000 } : {};
    // A stuck GUI may never have asked its host to stop. Give that host its
    // normal grace period even when the GUI itself has exhausted its deadline.
    const hostOptions = forced ? { killGraceMs: 1000 } : {};
    const outcomes = await Promise.all([
      stopProcessTree(child, options),
      ...[...hosts].map((pid) => stopProcessTree(pid, hostOptions)),
    ]);
    if (outcomes.includes('survived')) throw new Error('Desktop processes survived shutdown');
  })().catch((error: unknown) => {
    console.error('[electron] process cleanup failed', error);
    process.exitCode = 1;
  });
  return cleanup;
};
// Keep Chromium's original diagnostic and add setup guidance only for a sandbox failure.
let sandboxFailure = false;
let stderrTail = '';
if (child.stderr) {
  child.stderr.pipe(process.stderr, { end: false });
  child.stderr.on('data', (chunk) => {
    const text = stderrTail + chunk.toString();
    sandboxFailure ||=
      /The SUID sandbox helper binary was found, but is not configured correctly|No usable sandbox!|Failed to move to new namespace/.test(
        text,
      );
    stderrTail = text.slice(-8192);
  });
}
function startWatchdog() {
  if (stopping) return;
  stopping = true;
  watchdog = setTimeout(() => void cleanChildren(true), SHUTDOWN_TIMEOUT_MS);
  watchdog.unref();
}
const stop = (signal: NodeJS.Signals = 'SIGTERM') => {
  if (stopping) return;
  startWatchdog();
  if (process.platform === 'win32') {
    // A Windows GUI process can have no readable stdin. Use the existing private IPC
    // channel too, keeping stdin for application entry points that only read the pipe.
    if (child.connected) child.send('shutdown', () => {});
    child.stdin?.write('shutdown\n');
  } else child.kill(signal);
};
for (const signal of ['SIGINT', 'SIGTERM', 'SIGHUP'] as const) process.on(signal, () => stop(signal));
if (process.platform === 'win32') {
  const lines = createInterface({ input: process.stdin });
  lines.on('line', (line) => {
    if (line === 'shutdown') stop();
  });
  child.stdin?.on('error', (error) => {
    if ((error as NodeJS.ErrnoException).code !== 'EPIPE') console.error(error);
  });
  child.on('exit', () => lines.close());
}
child.on('error', (error) => {
  console.error(error.message);
  process.exitCode = 1;
});
// `close` waits for inherited pipes. A surviving Chromium helper may keep stderr
// open indefinitely, so begin cleanup on `exit` instead.
child.on('exit', () => {
  if (watchdog) clearTimeout(watchdog);
  void cleanChildren();
});
// Wait for stderr to drain so the hint also works when the fatal message arrives at exit.
child.on('close', async (code, signal) => {
  await cleanup;
  if (code !== 0 && sandboxFailure) {
    console.error(
      [
        '\nIsaac Sim: Electron could not initialize its Linux sandbox.',
        'On Ubuntu 24.04+, AppArmor may require a one-time administrator setup to allow user namespaces.',
        `Electron executable: ${executable}`,
        'Ask an administrator to install an AppArmor profile granting userns for this exact executable path.',
        'See "Set up the Electron runtime" in the Isaac Sim application runtime documentation.',
        'Background: https://chromium.googlesource.com/chromium/src/+/main/docs/security/apparmor-userns-restrictions.md',
        'For the Sim Viewer, browser mode avoids Electron: select --ui-backend web.',
      ].join('\n'),
    );
  }
  process.exitCode ||= code === null ? (signal === 'SIGINT' ? 130 : 143) : code < 0 ? 1 : code;
});
