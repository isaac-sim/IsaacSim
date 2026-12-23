// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import type { MainManifest } from '../renderer/desktop-contracts.js';
import type { MenuItemConstructorOptions } from 'electron';
import { validateMenuAccelerators } from './desktop-menu.cjs';
//
// The main-process half of an app manifest: who the app is, how its host starts, and what
// its native menus offer.
//
// Its own file so the rules are testable: main.cts pulls in Electron, so anything decided
// inside it can only be checked by reading it.
//
// Schema (everything the framework main process reads):
//
//   title          string     window title and the name used in error dialogs
//   rendererDir    string     absolute path of the app's renderer modules, served under
//                             app://renderer/app/
//   rendererEntry  string     module in rendererDir that calls startApp(); default index.js
//   envPrefix      string     prefix for <P>_PORT and <P>_ATTACH_URL; default APP
//   defaultPort    number     host port when <P>_PORT is unset; default 8214
//   host           object?    how to start a host; omit for an attach-only app
//     command      string     executable, e.g. a Python interpreter
//     launcher     string[]   leading arguments, e.g. [script, 'run', name, '--']
//     cwd          string?    working directory
//     env          object?    extra environment for the host process
//     extraArgs    string[]?  app-specific host arguments, appended after the shared ones
//   menus          object[]   [{label, items: [{label, verb, accelerator?}]}]

import path = require('node:path');

//: Where the app's renderer modules are served, beside the framework's shell.
const APP_MOUNT = '/app/';

/**
 * Validate a manifest and fill in its defaults.
 *
 * Throws on anything the main process would otherwise trip over later -- a missing title
 * or renderer, a relative path, or an accelerator that uses Alt, which the main process
 * swallows so that Alt can steer the camera (see main.cts).
 *
 * @returns A frozen, normalized copy.
 */
function normalizeManifest(manifest: MainManifest) {
  if (!manifest || typeof manifest !== 'object') throw new TypeError('manifest must be an object');
  const { title } = manifest;
  if (typeof title !== 'string' || !title) throw new TypeError('manifest.title is required');
  if (typeof manifest.rendererDir !== 'string' || !path.isAbsolute(manifest.rendererDir)) {
    throw new TypeError('manifest.rendererDir must be an absolute path');
  }
  // Resolved, so a trailing separator cannot defeat the traversal check in rendererFile.
  const rendererDir = path.resolve(manifest.rendererDir);
  const defaultPort = manifest.defaultPort ?? 8214;
  if (!Number.isInteger(defaultPort) || defaultPort < 1 || defaultPort > 65535) {
    throw new TypeError(`manifest.defaultPort is not a port: ${defaultPort}`);
  }
  const rendererEntry = manifest.rendererEntry ?? 'index.js';
  if (!/^[\w.-]+(\/[\w.-]+)*\.js$/.test(rendererEntry) || rendererEntry.includes('..')) {
    throw new TypeError(`manifest.rendererEntry must be a relative .js path: ${rendererEntry}`);
  }
  const menus = (manifest.menus ?? []).map((menu) => {
    if (typeof menu?.label !== 'string' || !Array.isArray(menu.items)) {
      throw new TypeError('each manifest menu needs a label and an items array');
    }
    return Object.freeze({
      label: menu.label,
      items: Object.freeze(
        menu.items.map((item) => {
          if (typeof item?.label !== 'string' || typeof item.verb !== 'string') {
            throw new TypeError(`menu '${menu.label}': each item needs a label and a verb`);
          }
          if (item.accelerator && /\bAlt\b/i.test(item.accelerator)) {
            throw new TypeError(
              `menu item '${item.label}': ${item.accelerator} uses Alt, ` +
                'which the main process swallows for camera navigation',
            );
          }
          return Object.freeze({ ...item });
        }),
      ),
    });
  });
  let host: Readonly<{
    command: string;
    launcher: readonly string[];
    cwd: string | null;
    env: Readonly<Record<string, string>>;
    extraArgs: readonly string[];
  }> | null = null;
  if (manifest.host) {
    const { command, launcher, cwd = null, env = {}, extraArgs = [] } = manifest.host;
    if (typeof command !== 'string' || !command) throw new TypeError('manifest.host.command is required');
    if (!Array.isArray(launcher) || launcher.length === 0) {
      throw new TypeError('manifest.host.launcher must be a non-empty array');
    }
    host = Object.freeze({
      command,
      launcher: Object.freeze([...launcher]),
      cwd,
      env: Object.freeze({ ...env }),
      extraArgs: Object.freeze([...extraArgs]),
    });
  }
  return Object.freeze({
    title,
    rendererDir,
    rendererEntry,
    envPrefix: manifest.envPrefix ?? 'APP',
    defaultPort,
    host,
    menus: Object.freeze(menus),
  });
}

/**
 * Build the native application menu template.
 *
 * The app's menus in its own order, with Quit appended to its File menu (or a File menu
 * of its own when the app has none), then the framework's View and Help menus.
 *
 * @param manifest A normalized manifest.
 * @param actions
 * @param actions.send (verb) => click handler forwarding the verb to the page.
 * @param actions.openHostApi Click handler for Help > Host API.
 * @param actions.availability (verb) => {canOpen, reason} | null, as the page
 *   last reported it. An unavailable item is disabled and says why in its label.
 * @returns An Electron menu template.
 */
function menuTemplate(
  manifest: ReturnType<typeof normalizeManifest>,
  {
    send,
    openHostApi,
    availability = () => null,
    platform = process.platform,
  }: {
    send(verb: string): () => void;
    openHostApi(): void;
    availability?(verb: string): { canOpen: boolean; reason?: string } | null;
    platform?: NodeJS.Platform;
  },
): MenuItemConstructorOptions[] {
  const appMenus: { label: string; submenu: MenuItemConstructorOptions[] }[] = manifest.menus.map((menu) => ({
    label: menu.label,
    submenu: menu.items.map((item) => {
      const state = availability(item.verb);
      const blocked = state && !state.canOpen;
      return {
        label: blocked && state.reason ? `${item.label} — ${state.reason}` : item.label,
        ...(item.accelerator ? { accelerator: item.accelerator } : {}),
        ...(blocked ? { enabled: false } : {}),
        click: send(item.verb),
      };
    }),
  }));
  const role = (
    name: NonNullable<MenuItemConstructorOptions['role']>,
    accelerator: string,
  ): MenuItemConstructorOptions => ({ role: name, accelerator });
  const file = appMenus.find((menu) => menu.label === 'File');
  if (file) file.submenu.push({ type: 'separator' }, role('quit', 'CmdOrCtrl+Q'));
  else appMenus.unshift({ label: 'File', submenu: [role('quit', 'CmdOrCtrl+Q')] });
  const template: MenuItemConstructorOptions[] = [
    ...appMenus,
    {
      label: 'View',
      submenu: [
        role('reload', 'CmdOrCtrl+R'),
        role('toggleDevTools', platform === 'darwin' ? 'Cmd+Alt+I' : 'Ctrl+Shift+I'),
        { type: 'separator' },
        role('resetZoom', 'CmdOrCtrl+0'),
        role('zoomIn', 'CmdOrCtrl+Plus'),
        role('zoomOut', 'CmdOrCtrl+-'),
        { type: 'separator' },
        role('togglefullscreen', platform === 'darwin' ? 'Ctrl+Cmd+F' : 'F11'),
        { type: 'separator' },
        { label: 'Toggle Menu Bar', accelerator: 'CmdOrCtrl+Shift+M', click: send('menu-bar-toggle') },
      ],
    },
    {
      label: 'Help',
      submenu: [{ label: 'Host API', click: openHostApi }],
    },
  ];
  validateMenuAccelerators(template, platform);
  return template;
}

/**
 * Map an `app://renderer/...` URL onto a file: the app's renderer under `/app/`, the
 * framework's shell otherwise. Returns null for any other host, a malformed escape, or a
 * path that escapes its directory -- this is the protocol handler's whole access check.
 *
 * @param url The requested URL.
 * @param roots Absolute, resolved directories.
 * @returns The file to serve, or null to refuse.
 */
function rendererFile(url: string, { shellDir, appDir }: { shellDir: string; appDir: string }) {
  let parsed;
  let decoded;
  try {
    parsed = new URL(url);
    decoded = decodeURIComponent(parsed.pathname);
  } catch {
    return null;
  }
  if (parsed.protocol !== 'app:' || parsed.host !== 'renderer') return null;
  const [root, relative] = decoded.startsWith(APP_MOUNT)
    ? [appDir, decoded.slice(APP_MOUNT.length)]
    : [shellDir, decoded];
  const filePath = path.join(root, relative);
  // path.join normalises '..' away, so this comparison is the traversal check.
  if (filePath !== root && !filePath.startsWith(root + path.sep)) return null;
  return filePath;
}

/** Allow only the explicitly configured host origin in the Electron page's connection/image policy. */
function rendererHtml(html: string, hostUrl: string) {
  const host = new URL(hostUrl);
  if (!['http:', 'https:'].includes(host.protocol) || /[\s'"<>;]/.test(host.origin)) {
    throw new Error('The application host must have an HTTP(S) origin');
  }
  return html.replace(
    /(<meta http-equiv="Content-Security-Policy"\s+content=")([^"]*)(")/,
    (_match: string, prefix: string, policy: string, suffix: string) =>
      prefix + policy.replace(/(connect-src|img-src) 'self'/g, (directive) => `${directive} ${host.origin}`) + suffix,
  );
}

export { normalizeManifest, menuTemplate, rendererFile, rendererHtml, APP_MOUNT };
