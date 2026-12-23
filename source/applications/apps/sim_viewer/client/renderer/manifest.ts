// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// The renderer manifest for the Isaac Sim Viewer: which framework panes it shows, its
// transport controls and its in-page menus. See the framework's
// renderer/app.js for the schema.
//
// Data only, with no imports from the framework, so the tests can load it in Node.

import type { RendererManifest } from '@isaacsim/application/renderer';

import { pageMenus } from './menus.js';

export default Object.freeze({
  // Stable namespace for this application's workspace preferences.
  id: 'sim-viewer',
  title: 'Isaac Sim Viewer',
  panels: Object.freeze(['toolbar', 'stage', 'property', 'content', 'viewports']),
  workspace: 'default',
  workspaces: {
    default: {
      title: 'Editing',
      layout: {
        type: 'split',
        direction: 'horizontal',
        children: [
          {
            type: 'split',
            direction: 'vertical',
            size: 0.8,
            children: [
              { panel: 'viewport:0', size: 0.73 },
              { panel: 'content', size: 0.27 },
            ],
          },
          {
            type: 'split',
            direction: 'vertical',
            size: 0.2,
            children: [
              { panel: 'stage', size: 0.62 },
              { panel: 'property', size: 0.38 },
            ],
          },
        ],
      },
    },
    inspection: {
      title: 'Inspection',
      layout: {
        type: 'split',
        direction: 'horizontal',
        children: [
          { panel: 'viewport:0', size: 0.75 },
          { type: 'tabs', panels: ['stage', 'property', 'content'], size: 0.25 },
        ],
      },
    },
  },
  // The native menu's items; accelerators are the native menu's to register with the OS.
  menus: Object.freeze(pageMenus()),
} satisfies RendererManifest);
