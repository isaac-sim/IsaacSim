// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

/** Standalone panels. Importing this entry point does not start an application or open a connection. */
import { mount as mountStage } from './panes/stage.js';
import { mount as mountProperty } from './panes/property.js';
import type { StagePanelOptions, PropertyPanelOptions } from './panel-services.js';
import type { Unsubscribe } from './contracts.js';

export type {
  PanelReadOptions,
  StageService,
  PropertyService,
  PanelState,
  PanelStateValues,
  SelectionModel,
  PanelErrors,
  StagePanelServices,
  PropertyPanelServices,
  StagePanelOptions,
  PropertyPanelOptions,
} from './panel-services.js';
export type { TreeNode, PrimInspection, InspectionSnapshot, PropertyOperation, Attribute } from './api-contracts.js';

/** Mount a stage tree in an empty container; return cleanup for its content and subscriptions. */
export function mountStagePanel(container: HTMLElement, services: StagePanelOptions): Unsubscribe {
  if (services.signal?.aborted) return () => {};
  const panel = container.ownerDocument.createElement('section');
  panel.className = 'stage-panel';
  panel.innerHTML = `
    <input class="stage-filter" type="search" placeholder="Filter by name or type" autocomplete="off" spellcheck="false" />
    <ul class="stage-tree"><li class="muted">not connected</li></ul>
  `;
  container.append(panel);
  try {
    const cleanup = mountStage(
      {
        getElementById: (id) =>
          panel.querySelector<HTMLElement>(id === 'stage-filter' ? '.stage-filter' : '.stage-tree'),
      },
      services,
    );
    return ownPanel(panel, cleanup, services.signal);
  } catch (error) {
    panel.remove();
    throw error;
  }
}

/** Mount a property inspector with application-owned selection, state, and services. */
export function mountPropertyPanel(container: HTMLElement, services: PropertyPanelOptions): Unsubscribe {
  if (services.signal?.aborted) return () => {};
  const panel = container.ownerDocument.createElement('section');
  panel.className = 'property-panel';
  panel.innerHTML = '<div class="property-body"><p class="muted">not connected</p></div>';
  container.append(panel);
  try {
    const cleanup = mountProperty(
      { getElementById: () => panel.querySelector<HTMLElement>('.property-body') },
      services,
    );
    return ownPanel(panel, cleanup, services.signal);
  } catch (error) {
    panel.remove();
    throw error;
  }
}

function ownPanel(panel: HTMLElement, cleanup: Unsubscribe, signal?: AbortSignal): Unsubscribe {
  let disposed = false;
  const dispose = () => {
    if (disposed) return;
    disposed = true;
    signal?.removeEventListener('abort', dispose);
    try {
      cleanup();
    } finally {
      panel.remove();
    }
  };
  signal?.addEventListener('abort', dispose, { once: true });
  if (signal?.aborted) dispose();
  return dispose;
}
