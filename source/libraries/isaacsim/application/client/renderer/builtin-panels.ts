// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

import type { BuiltinPanel, PanelDefinition } from './contracts.js';
import { required } from './dom.js';
type MountedBuiltin = Exclude<BuiltinPanel, 'viewports'>;
const modules: {
  toolbar?: typeof import('./panes/toolbar.js');
  stage?: typeof import('./panes/stage.js');
  property?: typeof import('./panes/property.js');
  content?: typeof import('./panes/content.js');
} = {};
const loaders = {
  toolbar: async () => {
    modules.toolbar = await import('./panes/toolbar.js');
  },
  stage: async () => {
    modules.stage = await import('./panes/stage.js');
  },
  property: async () => {
    modules.property = await import('./panes/property.js');
  },
  content: async () => {
    modules.content = await import('./panes/content.js');
  },
};

// Built-ins are ordinary registry definitions. Their DOM and behavior have one owner.
const definitions: Record<MountedBuiltin, PanelDefinition> = {
  toolbar: {
    id: 'toolbar',
    title: 'Tools',
    singleton: true,
    placement: 'left',
    mount: (element) => required(modules.toolbar, 'loaded toolbar panel').mount(element),
  },
  content: {
    id: 'content',
    title: 'Content',
    singleton: true,
    retain: true,
    mount(element, services) {
      element.id = 'content-pane';
      element.innerHTML = `
        <div id="content-bar">
          <button id="content-back" title="Back" disabled></button>
          <button id="content-forward" title="Forward" disabled></button>
          <button id="content-up" title="Up" disabled></button>
          <nav id="content-crumbs"></nav>
          <button id="content-filter" title="Filter by type">All</button>
        </div>
        <!-- Two panes, as a file browser is expected to look: the folder tree on the left,
             the current directory's contents on the right. Either side navigates, and both
             stay in step because every route goes through one load(). This splitter is
             INTERNAL to the content browser and is wired by panes/content.js -- it divides
             one pane's contents, not two docked panes. -->
        <div id="content-body">
          <ul id="content-tree"></ul>
          <div class="splitter vertical" id="split-content-tree" title="Drag to resize"></div>
          <ul id="content-list"><li class="muted">not connected</li></ul>
        </div>
        <span id="content-status" class="content-status"></span>
      `;
      return required(modules.content, 'loaded content panel').mount(
        { getElementById: (id) => element.querySelector<HTMLElement>('#' + id) },
        services,
      );
    },
  },
  stage: {
    id: 'stage',
    title: 'Stage',
    singleton: true,
    retain: true,
    mount(element, services) {
      element.id = 'stage-pane';
      element.innerHTML = `
        <input id="stage-filter" type="search" placeholder="Filter by name or type"
               autocomplete="off" spellcheck="false" />
        <ul id="body-list"><li class="muted">not connected</li></ul>
      `;
      return required(modules.stage, 'loaded stage panel').mount(
        { getElementById: (id) => element.querySelector<HTMLElement>('#' + id) },
        services,
      );
    },
  },
  property: {
    id: 'property',
    title: 'Properties',
    singleton: true,
    retain: true,
    mount(element, services) {
      element.id = 'property-pane';
      element.innerHTML = `
        <div id="property-body"><p class="muted">not connected</p></div>
      `;
      return required(modules.property, 'loaded property panel').mount(
        { getElementById: (id) => element.querySelector<HTMLElement>('#' + id) },
        services,
      );
    },
  },
};
export const BUILTIN_PANELS = Object.freeze(definitions);
export async function builtinPanels(names: readonly BuiltinPanel[]) {
  const enabled = names.filter((name) => name !== 'viewports');
  await Promise.all(enabled.map((name) => loaders[name]()));
  return enabled.map((name) => definitions[name]);
}
export function revealContent() {
  required(modules.content, 'loaded content panel').reveal();
}
