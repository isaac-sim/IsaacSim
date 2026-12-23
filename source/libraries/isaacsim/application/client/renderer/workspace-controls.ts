// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import type { PanelDefinition } from './contracts.js';
import type { ContextMenuItem } from './context-menu.js';
import type { LocalMenu } from './panes/menubar.js';

import * as state from './state.js';

/** Build shared workspace menus; fixed layouts offer only workspace switching. */
export function createWorkspaceMenu({
  titles,
  current,
  panels,
  switchWorkspace,
  resetLayout,
  openPanel,
  editable = true,
}: {
  editable?: boolean;
  titles: Readonly<Record<string, string>>;
  current: string;
  panels: readonly Pick<PanelDefinition, 'id' | 'title'>[];
  switchWorkspace(name: string): unknown;
  resetLayout(): unknown;
  openPanel(name: string): unknown;
}) {
  const run = (action: () => unknown) => () => {
    try {
      action();
    } catch (error) {
      state.fail('layout', error);
    }
  };
  const menus: LocalMenu[] = [];
  if (editable || Object.keys(titles).length > 1) {
    menus.push({
      label: 'Window',
      items: () => {
        const items: ContextMenuItem[] = [
          {
            label: 'Layouts',
            submenu: Object.entries(titles).map(([name, title]) => ({
              label: title,
              checked: name === current,
              run: run(() => {
                switchWorkspace(name);
                current = name;
              }),
            })),
          },
        ];
        if (editable) {
          if (panels.length) {
            items.push({
              label: 'Panels',
              submenu: panels.map((panel) => ({ label: panel.title, run: run(() => openPanel(panel.id)) })),
            });
          }
          items.push({ separator: true }, { label: 'Reset Layout', run: run(resetLayout) });
        }
        return items;
      },
    });
  }
  return {
    menus,
    update(name: string) {
      current = name;
    },
  };
}
