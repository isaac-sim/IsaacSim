// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

import { startApp } from '@isaacsim/application/renderer';
import { mountStagePanel, mountPropertyPanel } from '@isaacsim/application/panels';

export const sceneInspector = {
  id: 'scene-inspector',
  title: 'Scene inspector',
  singleton: true,
  mount(container, { stage, properties, state, selection, errors, signal, isVisible }) {
    // The viewer shell already loads panels.css and owns the host connection and state polling.
    Object.assign(container.style, {
      display: 'grid', gridTemplateRows: 'minmax(0, 2fr) minmax(0, 3fr)', gap: '8px', minHeight: '0',
    });
    const tree = container.ownerDocument.createElement('div');
    const inspector = container.ownerDocument.createElement('div');
    tree.dataset.panel = 'stage';
    inspector.dataset.panel = 'property';
    tree.style.minHeight = inspector.style.minHeight = '0';
    // Panel mounts supply their contents; the embedding application supplies headings and boundaries.
    const sections = [['Stage hierarchy', tree], ['Property inspector', inspector]].map(([title, content]) => {
      const section = container.ownerDocument.createElement('section');
      const heading = container.ownerDocument.createElement('h2');
      section.setAttribute('aria-label', title);
      Object.assign(section.style, {
        display: 'grid', gridTemplateRows: 'auto minmax(0, 1fr)', minHeight: '0', minWidth: '0',
        overflow: 'hidden', border: '1px solid var(--line)',
      });
      heading.textContent = title;
      Object.assign(heading.style, {
        margin: '0', padding: '7px 12px', fontSize: '11px', fontWeight: '600',
        textTransform: 'uppercase', letterSpacing: '.8px', color: 'var(--text)',
        background: 'var(--bg)', borderBottom: '1px solid var(--line)',
      });
      section.append(heading, content);
      container.append(section);
      return section;
    });

    // One selection connects the hierarchy to the inspector and the built-in viewport.
    const closeTree = mountStagePanel(tree, { stage, state, selection, errors, signal });
    let closeInspector;
    try {
      closeInspector = mountPropertyPanel(inspector, {
        properties, state, selection, errors, signal, isVisible,
      });
    } catch (error) {
      closeTree();
      sections.forEach(section => section.remove());
      throw error;
    }
    return () => {
      closeInspector();
      closeTree();
      sections.forEach(section => section.remove());
    };
  },
};

await startApp({
  id: 'example-scene-inspector',
  title: 'Scene inspector',
  panels: ['viewports', sceneInspector],
  initialSources: ['lite.gl'],
  layoutEditing: false,
  layout: {
    type: 'split', direction: 'horizontal', children: [
      { panel: 'viewport:0', size: 0.65 },
      { panel: 'scene-inspector', size: 0.35 },
    ],
  },
});
