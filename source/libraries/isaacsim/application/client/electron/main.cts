// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import type { MainManifest, HostStatus } from '../renderer/desktop-contracts.js';
import type { Readable } from 'node:stream';
import type { LifecycleApp } from './shutdown.cjs';
//
// Electron main process, shared by every app built on this framework.
//
// An app does not copy this file: its own main.cts calls `startMain(manifest)`, and the
// manifest (see app-manifest.cts) supplies everything app-specific -- the window title,
// how to start its host, its renderer entry and its application menus.
//
// The job Electron is actually here to do is SUPERVISION. Running this stack by hand
// means starting a producer, waiting for it, starting a bridge, then starting a client --
// in order, with the right environment, and noticing when one of them dies. That is four
// terminals and a lot of tribal knowledge. Here it is one click: the main process spawns
// the app's host, waits for its readiness line, opens the window, surfaces a real error
// dialog if it dies, and tears it down on quit.
//
// Everything else Electron gives us is ordinary desktop integration: file dialogs, desktop commands,
// and paths rather than uploads.
//
// The renderer holds NO engine handle. It talks to the host over HTTP exactly as a browser
// would, which is what keeps the browser and Electron clients peers rather than one being
// a degraded copy of the other.

import {
  app as electronApp,
  BrowserWindow,
  Menu,
  dialog,
  ipcMain,
  net,
  protocol,
  shell,
  sharedTexture,
} from 'electron';
import { spawn } from 'node:child_process';
import { randomBytes } from 'node:crypto';
import path = require('node:path');
import { pathToFileURL } from 'node:url';
import { stopProcessTree } from './host-teardown.cjs';
import { registerShutdown } from './shutdown.cjs';
import { hostArgs, hostEnvironment } from './host-args.cjs';
import { menuTemplate, normalizeManifest, rendererFile, rendererHtml } from './app-manifest.cjs';
import {
  browserWindowOptions,
  ensureHostReady,
  registerHostHandlers,
  guardNavigation,
  isTrustedRenderer,
} from './main-process-contract.cjs';
import { startupLabel } from './startup-phase.cjs';
import { registerGpuPresentation } from './gpu-presentation.cjs';
import { desktopMenus, dispatchMenuAccelerator, isBareAlt, runMenuCommand } from './desktop-menu.cjs';

//: The framework's renderer shell. The app's own renderer modules are served beneath it
//: at `app/`, so both share one origin. The shell maps the public renderer SDK import.
const app: LifecycleApp = electronApp;

const RENDERER_DIR = path.join(__dirname, '../renderer');

// The host prints this once it is serving. Waiting for it -- rather than sleeping and
// hoping -- is why the window never opens onto a dead backend.
const READY_LINE = 'SERVICE_READY';
const READY_TIMEOUT_MS = 180_000; // cold start compiles shaders; be generous.

//: Set once by startMain.
let manifest: ReturnType<typeof normalizeManifest>;
let rendererUrl = '';
let HOST_PORT = 0;
let ATTACHED_URL: string | null = null;
let HOST_URL = '';
//: Launch token the host requires for the authoring role: generated for a host this window
//: starts, or supplied with the attach URL by whoever started the host.
let HOST_TOKEN: string | null = null;

let mainWindow: BrowserWindow | null = null;
let hostProcess: import('node:child_process').ChildProcessByStdio<null, Readable, Readable> | null = null;
let hostCleanup: Promise<string> | null = null;
let hostStatus: HostStatus = 'stopped';
let hostLog: string[] = [];

/** Keep the launcher's cleanup ownership in step while its IPC channel is open. */
function notifyHost(type: 'host-started' | 'host-stopped', pid: number | undefined) {
  if (process.connected && pid) process.send?.({ type, pid }, () => {});
}

function setStatus(status: HostStatus, detail = '') {
  hostStatus = status;
  if (mainWindow && !mainWindow.isDestroyed()) {
    mainWindow.webContents.send('host:status-changed', { status, detail });
  }
}

/** Spawn the app's host and resolve when it reports ready. */
function startHost() {
  return new Promise<void>((resolve, reject) => {
    setStatus('starting', 'Starting the host…');
    hostLog = [];

    const { host } = manifest;
    if (!host || !HOST_TOKEN) throw new Error('No host launch configured');
    const args = hostArgs({ launcher: host.launcher, port: HOST_PORT, extra: host.extraArgs });
    hostProcess = spawn(host.command, args, {
      cwd: host.cwd ?? undefined,
      env: { ...hostEnvironment(process.env, host.env, HOST_TOKEN), ISAACSIM_HOST_PROCESS_GROUP: '1' },
      stdio: ['ignore', 'pipe', 'pipe'],
      // Its own process group, so teardown can signal the whole tree. A launcher that
      // starts the real host as a further child and does not forward signals would
      // otherwise leak a host still holding the port on every quit -- see host-teardown.cts.
      // Deliberately not unref()'d: we still want its pipes and its exit event.
      detached: process.platform !== 'win32',
    });
    notifyHost('host-started', hostProcess.pid);

    let settled = false;
    const timer = setTimeout(() => {
      if (!settled) {
        settled = true;
        reject(new Error(`host did not report ${READY_LINE} within ${READY_TIMEOUT_MS / 1000}s`));
      }
    }, READY_TIMEOUT_MS);

    const watch = (stream: Readable) => {
      stream.setEncoding('utf8');
      // A pipe read splits wherever it likes, so a chunk is not a line. Without this
      // carry-over, SERVICE_READY arriving as "...SERVICE_RE" + "ADY\n" is never matched:
      // the host is up and serving, and 180 s later the launcher declares it dead. The
      // STARTUP markers are anchored with ^...$, so a split drops them silently too.
      let carry = '';
      stream.on('data', (chunk: string) => {
        hostLog.push(chunk);
        if (hostLog.length > 400) hostLog.shift();
        process.stdout.write(`[host] ${chunk}`);
        // Startup phases, so the window can say what it is waiting for instead of sitting
        // blank for eleven seconds. Parsed per line because a chunk may carry several.
        // `settled` matters here: the host keeps printing after it is up, and a startup
        // label applied then walks the status back from ready to starting, which the
        // renderer reads as the host going away. See startupLabel.
        const lines = (carry + chunk).split('\n');
        // The tail is whatever follows the last newline: a partial line, or '' when the
        // chunk ended cleanly. It waits here for the rest of itself.
        carry = lines.pop() ?? '';
        for (const line of lines) {
          const label = startupLabel(line, settled);
          if (label) setStatus('starting', label);
        }
        if (!settled && lines.some((line) => line.includes(READY_LINE))) {
          settled = true;
          clearTimeout(timer);
          setStatus('ready');
          resolve();
        }
      });
    };
    watch(hostProcess.stdout);
    watch(hostProcess.stderr);

    hostProcess.on('exit', (code, signal) => {
      // Retain group ownership after the direct child exits: a wrapper may leave
      // descendants behind. `stopHost` releases it only after draining the group.
      if (!app.isQuitting) {
        void stopHost().catch((error: unknown) => console.error('[host] cleanup after exit failed', error));
      }
      // A clean exit during shutdown is expected; anything else the user must see.
      const expected = app.isQuitting || (code === 0 && signal === null);
      setStatus(expected ? 'stopped' : 'failed', `exit=${code} signal=${signal}`);
      if (!settled) {
        settled = true;
        clearTimeout(timer);
        reject(new Error(`host exited before it was ready (code=${code} signal=${signal})`));
      } else if (!expected && mainWindow && !mainWindow.isDestroyed()) {
        dialog.showErrorBox(
          `${manifest.title}: host stopped`,
          `The host exited unexpectedly (code=${code}, signal=${signal}).\n\n` +
            `Last output:\n${hostLog.slice(-12).join('')}`,
        );
      }
    });

    hostProcess.on('error', (error) => {
      if (!settled) {
        settled = true;
        clearTimeout(timer);
        reject(error);
      }
    });
  });
}

/**
 * Tear the host tree down, resolving only once it is actually gone.
 *
 * Awaited rather than fired and forgotten: the previous version signalled and returned, so
 * `app.quit()` took the escalation timer away with it before a slow host had left. It also
 * escalated on `child.killed`, which Node sets whenever a signal is *sent*, not when the
 * process dies -- so the SIGKILL fallback could never fire.
 */
function stopHost() {
  if (hostCleanup) return hostCleanup;
  if (!hostProcess) return Promise.resolve('already-gone');
  const child = hostProcess;
  hostCleanup = stopProcessTree(child)
    .then((outcome) => {
      if (outcome === 'survived') {
        // Do not report a clean shutdown we did not get. The next launch will fail on the
        // bound port and the user needs to know why.
        console.error(`[host] pid ${child.pid} survived SIGKILL; it may still hold ${HOST_URL}`);
      } else {
        notifyHost('host-stopped', child.pid);
        if (hostProcess === child) hostProcess = null;
      }
      return outcome;
    })
    .finally(() => {
      hostCleanup = null;
    });
  return hostCleanup;
}

//: What the renderer last said about viewport capacity. The application menu is built
//: once and rebuilt when this changes, because Electron gives no "about to open" hook for
//: it on every platform -- so the state has to be current before the user looks.
let viewportCapacity = { canOpen: true, reason: '' };
let authoringExportAvailable = false;
let applicationMenu: Menu | null = null;

function currentMenuTemplate() {
  const send = (verb: string) => () => {
    if (mainWindow && !mainWindow.isDestroyed()) {
      mainWindow.webContents.send('menu:command', verb);
    }
  };
  // Build one command model for both in-page menu clicks and desktop shortcuts.
  return menuTemplate(manifest, {
    send,
    openHostApi: () => shell.openExternal(`${HOST_URL}/capabilities`),
    availability: (verb) =>
      verb === 'save-as' ? { canOpen: authoringExportAvailable } : verb === 'viewport' ? viewportCapacity : null,
  });
}

function buildMenu(template = currentMenuTemplate()) {
  // Keep Electron's command model unattached: the shared renderer draws the menus.
  applicationMenu = Menu.buildFromTemplate(template);
}

/** Serve the renderer under app://renderer/, refusing anything that escapes it. */
function registerRendererProtocol() {
  protocol.handle('app', async (request) => {
    const filePath = rendererFile(request.url, { shellDir: RENDERER_DIR, appDir: manifest.rendererDir });
    if (!filePath) return new Response('forbidden', { status: 403 });
    const response = await net.fetch(pathToFileURL(filePath).toString());
    // The assets are local files with no network cost, and Chromium otherwise serves a
    // cached renderer after the files on disk have changed -- a reload appears to work
    // while running the previous code, which is a genuinely confusing way to lose time.
    const headers = new Headers(response.headers);
    headers.set('Cache-Control', 'no-store');
    const body =
      filePath === path.join(RENDERER_DIR, 'index.html')
        ? rendererHtml(await response.text(), HOST_URL)
        : response.body;
    return new Response(body, { status: response.status, headers });
  });
}

function createWindow(shutdown: () => void) {
  mainWindow = new BrowserWindow(browserWindowOptions(__dirname, manifest.title));
  guardNavigation(mainWindow.webContents, rendererUrl);
  // Forward renderer console output to the host log. Without this the renderer's errors
  // are invisible unless someone opens devtools -- and this process exists to make
  // failures visible, so swallowing half of them defeats the point. Warnings and errors
  // only; info and debug would drown the host output.
  mainWindow.webContents.on('console-message', (_event, level, message, line, source) => {
    if (level < 2) return; // 0 debug, 1 info, 2 warning, 3 error
    const where = source ? ` (${source.split('/').pop()}:${line})` : '';
    process.stdout.write(`[renderer] ${level === 3 ? 'ERROR' : 'WARN'} ${message}${where}\n`);
  });

  // Bare Alt belongs to camera navigation; modified keys retain their shortcuts.
  // F10 restores keyboard access to the in-page menu even when the bar is hidden.
  mainWindow.webContents.on('before-input-event', (event, input) => {
    if (
      applicationMenu &&
      mainWindow &&
      dispatchMenuAccelerator(applicationMenu, input, mainWindow, () => app.quit())
    ) {
      event.preventDefault();
      return;
    }
    if (
      input.type === 'keyDown' &&
      input.key === 'F10' &&
      !input.control &&
      !input.meta &&
      !input.shift &&
      !input.alt
    ) {
      if (!input.isAutoRepeat) mainWindow?.webContents.send('menu:command', 'menu-bar-focus');
      event.preventDefault();
      return;
    }
    if (isBareAlt(input)) {
      event.preventDefault();
    }
  });

  // index.html is the shell's; it imports the app module named here.
  mainWindow.loadURL(rendererUrl);
  mainWindow.on('close', (event) => {
    event.preventDefault();
    shutdown();
  });
  mainWindow.on('closed', () => {
    mainWindow = null;
  });
}

/**
 * Run the Electron main process for one app.
 *
 * Call once, synchronously from the app's main.cts: the `app:` scheme has to be
 * registered before Electron is ready.
 *
 * @param appManifest See app-manifest.cts for the schema.
 */
function startMain(appManifest: MainManifest) {
  // Suppress Electron's default native menu before ready, including on macOS.
  Menu.setApplicationMenu(null);
  if (manifest) throw new Error('startMain has already been called');
  manifest = normalizeManifest(appManifest);
  // Reject conflicting or unsupported shortcuts synchronously, before app.ready.
  const initialMenuTemplate = currentMenuTemplate();
  rendererUrl = `app://renderer/index.html?entry=${encodeURIComponent(manifest.rendererEntry)}`;
  const env = (name: string) => process.env[`${manifest.envPrefix}_${name}`];
  HOST_PORT = Number(env('PORT') || manifest.defaultPort);
  if (!Number.isInteger(HOST_PORT) || HOST_PORT < 1 || HOST_PORT > 65535) {
    throw new Error(`${manifest.envPrefix}_PORT is not a port: ${env('PORT')}`);
  }
  // A host this process did NOT start, handed over by whoever did.
  //
  // Electron's job here is supervision -- spawn the host, wait for it, tear it down -- and
  // that is exactly what must NOT happen when the host is the thing that launched us. Two
  // supervisors means two hosts, and the second one loses a fight over the port before the
  // window ever opens.
  ATTACHED_URL = env('ATTACH_URL') || null;
  HOST_URL = ATTACHED_URL || `http://${env('HOST') || '127.0.0.1'}:${HOST_PORT}`;
  HOST_TOKEN = ATTACHED_URL ? env('ATTACH_TOKEN') || null : randomBytes(24).toString('hex');

  // The renderer is ES modules, and Chromium refuses to import them over file://. Serving
  // the same directory under a registered scheme is the supported way to keep real module
  // boundaries. Registered as standard+secure so it gets a normal origin and CSP 'self'
  // works.
  protocol.registerSchemesAsPrivileged([
    { scheme: 'app', privileges: { standard: true, secure: true, supportFetchAPI: true } },
  ]);

  const trusted = (event: Electron.IpcMainEvent | Electron.IpcMainInvokeEvent) =>
    isTrustedRenderer(event, mainWindow?.webContents, rendererUrl);
  registerHostHandlers(ipcMain, HOST_URL, () => hostStatus, HOST_TOKEN, trusted);
  ipcMain.handle('menu:list', (event) => {
    if (!trusted(event)) throw new Error('Untrusted menu request');
    return applicationMenu ? desktopMenus(applicationMenu) : [];
  });
  ipcMain.handle('menu:run', (event, id: unknown) => {
    if (!trusted(event)) throw new Error('Untrusted menu request');
    if (!applicationMenu || !mainWindow || mainWindow.isDestroyed()) {
      throw new Error('In-page menus are unavailable');
    }
    runMenuCommand(applicationMenu, id, mainWindow, () => app.quit());
  });

  // Rebuild command availability only when it changes, not on every viewport report.
  ipcMain.on('viewport:capacity', (event, canOpen, reason) => {
    if (!trusted(event)) return;
    const next = { canOpen: Boolean(canOpen), reason: String(reason ?? '') };
    if (next.canOpen === viewportCapacity.canOpen && next.reason === viewportCapacity.reason) {
      return;
    }
    viewportCapacity = next;
    buildMenu();
  });
  ipcMain.on('authoring:export', (event, canSave) => {
    if (!trusted(event)) return;
    const next = Boolean(canSave);
    if (next === authoringExportAvailable) return;
    authoringExportAvailable = next;
    buildMenu();
  });

  const stopPresentation = registerGpuPresentation({
    ipcMain,
    sharedTexture,
    getHostUrl: () => HOST_URL,
    getWindow: () => mainWindow,
  });
  app.on('child-process-gone', (_event, details) => {
    if (details.type === 'GPU' && !app.isQuitting) void stopPresentation();
  });
  const shutdown = registerShutdown(
    app,
    process,
    () => mainWindow,
    async () => {
      // A presentation failure must not skip releasing the host's listening socket.
      let outcome = 'already-gone';
      try {
        await stopPresentation();
      } finally {
        outcome = await stopHost();
      }
      return outcome;
    },
  );

  app.whenReady().then(async () => {
    if (app.isQuitting) return;
    registerRendererProtocol();
    buildMenu(initialMenuTemplate);
    createWindow(shutdown);
    try {
      // Whoever supplies ATTACHED_URL has already waited for SERVICE_READY. In that mode
      // this process owns only the window: it must not spawn or tear down a second host.
      if (!ATTACHED_URL && !manifest.host) {
        throw new Error(`${manifest.title} has no host to start; set ${manifest.envPrefix}_ATTACH_URL`);
      }
      await ensureHostReady(ATTACHED_URL, startHost, () => setStatus('ready'));
    } catch (error) {
      // Closing during startup intentionally terminates the pending host. Do not open
      // a blocking error dialog while the window and its host are shutting down.
      if (app.isQuitting) return;
      // The window is already up, so the failure lands in the UI as well as this dialog --
      // the user sees a reason, not a blank viewport.
      setStatus('failed', String(error instanceof Error ? error.message : String(error)));
      dialog.showErrorBox(
        `${manifest.title}: could not start the host`,
        `${error instanceof Error ? error.message : String(error)}\n\nLast output:\n${hostLog.slice(-12).join('')}`,
      );
    }
  });
}

export { startMain };
