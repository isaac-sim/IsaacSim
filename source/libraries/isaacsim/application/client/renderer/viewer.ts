// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

import type { PanelDefinition, BuiltinPanel } from './contracts.js';
import { viewerConfiguration } from './viewer-protocol.js';
import * as api from './api.js';
import { PANES, startApp } from './app.js';
import { installHostBridge } from './host-bridge.js';

/** Start an attached viewer, resolving Python-selected IDs against trusted panel definitions. */
export async function startViewer({ panels = [] }: { panels?: readonly PanelDefinition[] } = {}) {
  installHostBridge();
  api.configure(await window.simHost.url(), await window.simHost.token());
  const configuration = viewerConfiguration(await api.request('/viewer/config'));
  const definitions = new Map(panels.map((panel) => [panel.id, panel]));
  return startApp({
    ...configuration,
    panels: configuration.panels.map((id) => {
      if (Object.hasOwn(PANES, id)) return id as BuiltinPanel;
      if (!definitions.has(id)) throw new Error(`Viewer panel '${id}' is not registered by this renderer`);
      return definitions.get(id)!;
    }),
  });
}
