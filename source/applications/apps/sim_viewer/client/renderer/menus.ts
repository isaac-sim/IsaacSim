// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// The menus this app adds, written once. The desktop menu (main-manifest.cts) registers the
// accelerators with the OS; the browser's in-page menu (manifest.ts) offers the same items
// without them. Every accelerator is CmdOrCtrl-based: the framework swallows the bare Alt
// key for camera navigation.
//
// Data and a pure helper, with no imports, so both the Electron main process and the page can load it.

export const MENUS = Object.freeze([
  {
    label: 'File',
    items: [
      // Reveals the in-app content browser rather than a native picker: the browser is
      // the app's own scene-open surface, served from the host, and works identically
      // for a plain browser client that has no native dialog.
      { label: 'Open Scene…', verb: 'browse', accelerator: 'CmdOrCtrl+O' },
      { label: 'Save As…', verb: 'save-as' },
    ],
  },
  {
    label: 'Viewport',
    items: [
      { label: 'New Viewport', verb: 'viewport' },
      { label: 'Viewport from source…', verb: 'viewport-source' },
    ],
  },
] as const);

/** The same menus without accelerators, which only the native menu can register. */
export function pageMenus() {
  return MENUS.map(({ label, items }) => ({
    label,
    items: items.map((item) => {
      const { accelerator: _accelerator, ...rest } = item as typeof item & { accelerator?: string };
      return rest;
    }),
  }));
}
