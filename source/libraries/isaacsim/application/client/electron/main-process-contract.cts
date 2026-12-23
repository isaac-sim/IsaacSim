// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

import path = require('node:path');
import { ENABLED } from './graphics-launch.cjs';

/** Return the exact BrowserWindow contract used by the desktop client. */
function browserWindowOptions(
  clientDirectory: string,
  title: string,
  env: NodeJS.ProcessEnv = process.env,
): Electron.BrowserWindowConstructorOptions {
  return {
    width: 1400,
    height: 860,
    title,
    backgroundColor: '#1b1d21',
    // An alpha-capable X11 visual is required by NVIDIA EGL window surfaces.
    ...(env[ENABLED] === '1' ? { transparent: true } : {}),
    webPreferences: {
      preload: path.join(clientDirectory, 'preload.cjs'),
      contextIsolation: true,
      nodeIntegration: false,
      sandbox: true,
    },
  };
}

/** Only the configured shell document may use privileged main-process IPC. */
function isTrustedRenderer(
  event: Electron.IpcMainEvent | Electron.IpcMainInvokeEvent,
  contents: Electron.WebContents | null | undefined,
  rendererUrl: string,
) {
  if (
    !contents ||
    contents.isDestroyed() ||
    event.sender !== contents ||
    !event.senderFrame ||
    event.senderFrame !== contents.mainFrame
  )
    return false;
  return isShellUrl(event.senderFrame.url, rendererUrl);
}

function isShellUrl(candidate: string, rendererUrl: string) {
  try {
    const actual = new URL(candidate);
    const expected = new URL(rendererUrl);
    actual.hash = '';
    expected.hash = '';
    return actual.href === expected.href;
  } catch {
    return false;
  }
}

/** Keep the main frame on the app shell; embedded visualizers may navigate their own frames. */
function guardNavigation(contents: Electron.WebContents, rendererUrl: string) {
  contents.on('will-navigate', (event) => {
    if (!isShellUrl(event.url, rendererUrl)) event.preventDefault();
  });
  contents.on('will-redirect', (event) => {
    if (event.isMainFrame && !isShellUrl(event.url, rendererUrl)) event.preventDefault();
  });
  contents.setWindowOpenHandler(() => ({ action: 'deny' }));
}

/** Register host queries, rejecting frames outside the trusted application shell. */
function registerHostHandlers(
  ipcMain: Electron.IpcMain,
  hostUrl: string,
  readHostStatus: () => string,
  hostToken: string | null,
  isTrusted: (event: Electron.IpcMainInvokeEvent) => boolean,
) {
  for (const [channel, read] of [
    ['host:url', () => hostUrl],
    ['host:token', () => hostToken],
    ['host:status', readHostStatus],
  ] as const) {
    ipcMain.handle(channel, (event) => {
      if (!isTrusted(event)) throw new Error('Untrusted renderer frame');
      return read();
    });
  }
}

/** Make one host authoritative: an attached client never starts a second one. */
async function ensureHostReady(attachedUrl: string | null, startHost: () => Promise<void>, markReady: () => void) {
  if (attachedUrl) {
    markReady();
    return 'attached';
  }
  await startHost();
  return 'started';
}

export { browserWindowOptions, ensureHostReady, registerHostHandlers, guardNavigation, isTrustedRenderer };
