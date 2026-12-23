// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import type { ApplicationState } from '../contracts.js';
interface Tool {
  mode: ApplicationState['transformTool'];
  icon: string;
  key: string;
  label?: string;
}

import * as state from '../state.js';
import { icon } from '../icons.js';
import { openContextMenu } from '../context-menu.js';
import {
  type TransformSpace,
  activateTransformTool,
  canChangeSpace,
  setTransformSpace,
  transformSpace,
} from './transform-space.js';

export const TRANSFORM_TOOLS: readonly Tool[] = Object.freeze([
  { mode: 'Selection', icon: 'select', key: 'q' },
  { mode: 'Move', label: 'Translate', icon: 'translate', key: 'w' },
  { mode: 'Rotate', icon: 'rotate', key: 'e' },
  { mode: 'Scale', icon: 'scale', key: 'r' },
]);

function spaceIcon(tool: Tool, space: TransformSpace) {
  const mark = document.createElement('span');
  mark.className = 'transform-space-icon';
  mark.setAttribute('aria-hidden', 'true');
  const badge = document.createElement('span');
  badge.className = 'transform-space-badge';
  badge.textContent = space === 'Local' ? 'L' : 'W';
  mark.append(icon(tool.icon), badge);
  return mark;
}

/** Kit-style flyout on right-click, a 300 ms hold, or the keyboard's Right Arrow. */
function mountSpaceFlyout(button: HTMLButtonElement, tool: Tool) {
  let holdTimer: ReturnType<typeof setTimeout> | undefined;
  let held = false;
  const cancelHold = () => {
    clearTimeout(holdTimer);
    holdTimer = undefined;
  };
  const show = () => {
    cancelHold();
    const bounds = button.getBoundingClientRect();
    const spaces = ['Local', 'World'] as const;
    const menu = openContextMenu({
      x: bounds.right,
      y: bounds.top,
      items: spaces.map((space) => ({
        label: `${space} (${tool.key.toUpperCase()})`,
        run: () => {
          setTransformSpace(tool.mode, space);
          state.set('transformTool', tool.mode);
          button.focus();
        },
      })),
    });
    menu.setAttribute('aria-label', `${tool.label || tool.mode} space`);
    menu.querySelectorAll('button').forEach((item, i) => {
      item.setAttribute('role', 'menuitemradio');
      item.setAttribute('aria-checked', String(transformSpace(tool.mode) === spaces[i]));
      item.prepend(spaceIcon(tool, spaces[i]!));
    });
  };
  button.setAttribute('aria-haspopup', 'menu');
  button.addEventListener('contextmenu', (event) => {
    event.preventDefault();
    show();
  });
  button.addEventListener('pointerdown', (event) => {
    cancelHold();
    held = false;
    if (event.button === 0)
      holdTimer = setTimeout(() => {
        held = true;
        show();
      }, 300);
  });
  for (const event of ['pointerup', 'pointercancel', 'pointerleave', 'blur'])
    button.addEventListener(event, cancelHold);
  button.addEventListener('keydown', (event) => {
    if (event.key !== 'ArrowRight' && event.key !== 'ArrowDown') return;
    event.preventDefault();
    show();
  });
  button.addEventListener('click', (event) => {
    cancelHold();
    // The release that opened a flyout must not also toggle the current space.
    if (held && event.detail !== 0) {
      held = false;
      return;
    }
    activateTransformTool(tool.mode);
  });
  const unsubscribeSpace = state.subscribe('transformSpaces', () => {
    const space = transformSpace(tool.mode),
      label = tool.label || tool.mode;
    button.replaceChildren(spaceIcon(tool, space));
    button.dataset.transformSpace = space;
    button.title = `${label} (${tool.key.toUpperCase()}) · ${space} — right-click or hold for spaces; repeat to switch`;
    button.setAttribute('aria-label', `${label} — ${space}`);
  });
  return () => {
    cancelHold();
    unsubscribeSpace();
  };
}

/** Kit-style mutually exclusive tools; mouse-look flight retains its WASD keys. */
export function mountTransformTools(container: HTMLElement) {
  const panel = document.createElement('div');
  panel.className = 'transform-tools';
  panel.setAttribute('role', 'group');
  panel.setAttribute('aria-label', 'Selection and transform tools');
  const disposeFlyouts: (() => void)[] = [];
  const buttons = TRANSFORM_TOOLS.map((tool) => {
    const button = document.createElement('button');
    const label = tool.label || tool.mode;
    button.dataset.transformTool = tool.mode;
    button.title = `${label} (${tool.key.toUpperCase()})`;
    button.setAttribute('aria-label', label);
    if (canChangeSpace(tool.mode)) disposeFlyouts.push(mountSpaceFlyout(button, tool));
    else {
      button.append(icon(tool.icon));
      button.addEventListener('click', () => activateTransformTool(tool.mode));
    }
    panel.append(button);
    return button;
  });
  container.append(panel);
  const unsubscribeTool = state.subscribe('transformTool', (mode) =>
    buttons.forEach((button, i) => {
      button.setAttribute('aria-pressed', String(mode === TRANSFORM_TOOLS[i]!.mode));
    }),
  );
  const unsubscribeSim = state.subscribe('sim', (sim) => {
    const stopped = sim?.run_state === 'stopped' && !sim.resetting;
    buttons[3]!.disabled = !stopped;
    buttons[3]!.title = stopped ? 'Scale (R)' : 'Scale — stop the simulation to author scale';
  });
  const onKeyDown = (event: KeyboardEvent) => {
    const target = event.target as HTMLElement;
    if (event.repeat || event.ctrlKey || event.metaKey || event.altKey || event.shiftKey || state.get('navigating'))
      return;
    if (target.closest('input, textarea, select, [contenteditable="true"]')) return;
    const viewportTab = target
      .closest('.dock-tab')
      ?.closest('.dock-leaf')
      ?.querySelector('.viewport-pane:not([hidden])');
    if (!target.closest('.viewport-pane, .transform-tools') && !viewportTab) return;
    const index = TRANSFORM_TOOLS.findIndex((tool) => tool.key === event.key.toLowerCase());
    if (index < 0 || buttons[index]!.disabled) return;
    event.preventDefault();
    event.stopImmediatePropagation();
    activateTransformTool(TRANSFORM_TOOLS[index]!.mode);
  };
  container.ownerDocument.addEventListener('keydown', onKeyDown, true);
  return () => {
    unsubscribeTool();
    unsubscribeSim();
    disposeFlyouts.forEach((dispose) => dispose());
    container.ownerDocument.removeEventListener('keydown', onKeyDown, true);
  };
}
