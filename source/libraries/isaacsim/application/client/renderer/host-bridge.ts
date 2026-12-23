// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// `window.simHost` when there is no Electron to provide it.
//
// The renderer is meant to be a peer of the browser client, not a privileged version of
// it -- main.cts says so, and everything real already goes over plain HTTP through
// api.ts. The one thing that is NOT portable is `window.simHost`: preload.cts publishes
// it over Electron's contextBridge, and app.ts dereferences it during module evaluation.
//
// Measured, in headless Chromium against the page served over plain HTTP:
//
//     Uncaught TypeError: Cannot read properties of undefined
//     (reading 'onMenuCommand')
//
// Note WHERE that lands, because it is worse than a blank page. The panes have already
// mounted by the time it throws, so the window looks entirely healthy -- tree, property pane,
// toolbar, all drawn. What dies is everything after it: the status subscription and the
// IIFE that configures api.ts and starts polling. So the host chip sits on `starting`
// forever, no session is ever opened, and nothing says why. A blank page would at least
// be an obvious failure; this is a viewer that renders and never connects.
//
// So this fills the four in, and only when they are missing. Under Electron the real
// bridge wins and this file does nothing at all.
//
// What the four are actually for, and why a browser can answer them itself:
//
//   url()            which host to talk to. Electron knows because it SPAWNED it. A
//                    browser is talking to whoever served the page, so: this origin.
//   status()         supervision state. Electron watches the process; a browser has no
//                    process to watch, so it reports `ready` and lets the ordinary
//                    request path discover whether the host is actually there.
//   onStatus()       supervision changes. Nothing supervises here, so nothing fires.
//   onMenuCommand()  the native menu. There is no native menu in a browser -- and File >
//                    Open Scene already routes to the in-app content browser rather than
//                    a native dialog, precisely so that this is not a loss.
//
// The honest limitation: `status()` returning `ready` is a claim this file cannot back
// up. It is the correct answer anyway. The alternative is refusing to poll a host that
// may be perfectly healthy, and the poll loop already reports a host that is not.

import type { HostBridge } from './contracts.js';

declare global {
  var simHost: HostBridge;
  interface Window {
    simHost: HostBridge;
  }
}

/**
 * The origin that served this page, which is the host when it served the page itself.
 *
 * `host.py --serve-client` makes that the ordinary case, and it is the one worth having:
 * same-origin needs no CORS allowlist entry, no `?host=`, and no img-src exception for
 * the viewport frame.
 *
 * `?host=` covers the split deployment -- page from a static server, simulation
 * elsewhere. It is not free: that host must allowlist this page's origin in its CORS
 * configuration, and the page's own CSP must name
 * the host in `connect-src` AND `img-src`, or the viewport silently stays blank.
 *
 * Trailing slashes are stripped because api.ts builds `${baseUrl}${path}`, so one would
 * produce `//state` -- and the host compares paths exactly, so every route would 404.
 * `location.origin` never has one; a hand-typed `?host=` easily does.
 */
function hostUrl() {
  const override = new URLSearchParams(window.location.search).get('host');
  const url = override || window.location.origin;
  let end = url.length;
  while (end > 0 && url[end - 1] === '/') end--;
  return url.slice(0, end);
}

/** Install the fallback bridge unless a real one is already present. */
export function installHostBridge() {
  if (window.simHost) return false;
  window.simHost = {
    url: async () => hostUrl(),
    // The host prints its page URL with the launch token; without one the session cannot author.
    token: async () => new URLSearchParams(window.location.search).get('token'),
    status: async () => 'ready',
    // Both subscriptions return an unsubscribe function, because that is the contract
    // preload.cts publishes and app.ts is entitled to call it.
    onStatus: () => () => {},
    onMenuCommand: () => () => {},
    menus: async () => null,
    runMenuCommand: async () => {
      throw new Error('Desktop menu commands are unavailable');
    },
    //: No native menu here to enable or disable, so this does nothing -- but it has to
    //: EXIST, because app.ts calls it unconditionally and a missing method would throw
    //: partway through startup. In this file's own words that is worse than a blank
    //: page: the panes are already mounted and the window looks entirely healthy.
    reportViewports: () => {},
    reportAuthoring: () => {},
    gpuOpen: async () => false,
    gpuFrame: async () => null,
    gpuClose: async () => {},
  };
  return true;
}
