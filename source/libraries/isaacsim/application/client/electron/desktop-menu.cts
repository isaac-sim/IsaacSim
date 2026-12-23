// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import type { BrowserWindow, Input, Menu, MenuItem, MenuItemConstructorOptions } from 'electron';
import type { DesktopMenu, DesktopMenuItem } from '../renderer/desktop-contracts.js';

/** Serialize the current menu without exposing callbacks or Electron objects to the page. */
export function desktopMenus(menu: Menu): DesktopMenu[] {
  return menu.items.flatMap((group, groupIndex) => {
    if (!group.visible || !group.submenu) return [];
    const items: DesktopMenuItem[] = group.submenu.items.flatMap((item, itemIndex): DesktopMenuItem[] => {
      if (!item.visible) return [];
      if (item.type === 'separator') return [{ type: 'separator' }];
      if (item.type !== 'normal' || item.submenu) return [];
      return [
        {
          type: 'normal',
          id: `${groupIndex}:${itemIndex}`,
          label: item.label,
          enabled: group.enabled && item.enabled,
          ...(item.accelerator
            ? { accelerator: item.accelerator, shortcutLabel: shortcutLabel(item.accelerator) }
            : {}),
        },
      ];
    });
    return [{ label: group.label, items }];
  });
}

function command(menu: Menu, id: unknown): MenuItem {
  if (typeof id !== 'string' || !/^(0|[1-9]\d*):(0|[1-9]\d*)$/.test(id)) {
    throw new Error('Invalid menu command');
  }
  const [groupIndex, itemIndex] = id.split(':').map(Number);
  const group = menu.items[groupIndex!];
  const item = group?.submenu?.items[itemIndex!];
  if (!group?.visible || !group.enabled || !item?.visible || !item.enabled || item.type !== 'normal' || item.submenu) {
    throw new Error('Menu command is unavailable');
  }
  return item;
}

/** Use Electron's own role implementations and the app's original click callbacks. */
export function runMenuCommand(menu: Menu, id: unknown, window: BrowserWindow, quit: () => void) {
  const item = command(menu, id);
  // Electron delegates these roles to native menu handling on macOS. Our menu is
  // unattached, so invoke the public actions directly on every platform.
  if (item.role?.toLowerCase() === 'quit') quit();
  else if (item.role?.toLowerCase() === 'togglefullscreen') window.setFullScreen(!window.isFullScreen());
  else item.click({}, window, window.webContents);
}

const KEY_CODES: Readonly<Record<string, string>> = {
  space: 'Space',
  return: 'Enter',
  enter: 'Enter',
  esc: 'Escape',
  escape: 'Escape',
  up: 'ArrowUp',
  down: 'ArrowDown',
  left: 'ArrowLeft',
  right: 'ArrowRight',
  delete: 'Delete',
  del: 'Delete',
  insert: 'Insert',
  ins: 'Insert',
  tab: 'Tab',
  backspace: 'Backspace',
  home: 'Home',
  end: 'End',
  pageup: 'PageUp',
  pagedown: 'PageDown',
  printscreen: 'PrintScreen',
  volumeup: 'AudioVolumeUp',
  volumedown: 'AudioVolumeDown',
  volumemute: 'AudioVolumeMute',
  medianexttrack: 'MediaTrackNext',
  mediaprevioustrack: 'MediaTrackPrevious',
  mediastop: 'MediaStop',
  mediaplaypause: 'MediaPlayPause',
  numdec: 'NumpadDecimal',
  numadd: 'NumpadAdd',
  numsub: 'NumpadSubtract',
  nummult: 'NumpadMultiply',
  numdiv: 'NumpadDivide',
  '-': 'Minus',
  '=': 'Equal',
  '[': 'BracketLeft',
  ']': 'BracketRight',
  '\\': 'Backslash',
  ';': 'Semicolon',
  "'": 'Quote',
  '`': 'Backquote',
  ',': 'Comma',
  '.': 'Period',
  '/': 'Slash',
};
const SHIFTED_KEYS: Readonly<Record<string, string>> = {
  '~': '`',
  '!': '1',
  '@': '2',
  '#': '3',
  $: '4',
  '%': '5',
  '^': '6',
  '&': '7',
  '*': '8',
  '(': '9',
  ')': '0',
  _: '-',
  '{': '[',
  '}': ']',
  '|': '\\',
  ':': ';',
  '"': "'",
  '<': ',',
  '>': '.',
  '?': '/',
};
interface Shortcut {
  codes: readonly string[];
  control: boolean;
  meta: boolean;
  alt: boolean;
  shifts: readonly boolean[];
}

function parseAccelerator(accelerator: string, platform: NodeJS.Platform): Shortcut | null {
  const tokens = (accelerator === '+' ? 'Plus' : accelerator.replace(/\+\+$/, '+Plus')).split('+');
  let name = tokens.pop()?.toLowerCase();
  if (!name) return null;
  const expected = { control: false, meta: false, shift: false, alt: false };
  for (const modifier of tokens) {
    switch (modifier.toLowerCase()) {
      case 'cmdorctrl':
      case 'commandorcontrol':
        expected[platform === 'darwin' ? 'meta' : 'control'] = true;
        break;
      case 'ctrl':
      case 'control':
        expected.control = true;
        break;
      case 'cmd':
      case 'command':
      case 'super':
      case 'meta':
        expected.meta = true;
        break;
      case 'shift':
        expected.shift = true;
        break;
      case 'alt':
      case 'option':
        expected.alt = true;
        break;
      default:
        return null;
    }
  }
  // Electron's Plus shortcut accepts both the main keyboard and numeric keypad.
  // The main keyboard may require Shift; Ctrl+= also conventionally zooms in.
  if (name === 'plus') {
    return { ...expected, codes: ['Equal', 'NumpadAdd'], shifts: expected.shift ? [true] : [false, true] };
  }
  if (Object.hasOwn(SHIFTED_KEYS, name)) {
    name = SHIFTED_KEYS[name]!;
    expected.shift = true;
  }
  const code = /^[a-z]$/.test(name)
    ? `Key${name.toUpperCase()}`
    : /^\d$/.test(name)
      ? `Digit${name}`
      : /^f([1-9]|1\d|2[0-4])$/.test(name)
        ? name.toUpperCase()
        : /^num\d$/.test(name)
          ? `Numpad${name.slice(3)}`
          : Object.hasOwn(KEY_CODES, name)
            ? KEY_CODES[name]
            : undefined;
  return code ? { ...expected, codes: [code], shifts: [expected.shift] } : null;
}

/** Preserve Latin-layout shortcuts, using physical keys for shifted symbols and non-Latin input. */
export function matchesAccelerator(accelerator: string, input: Input, platform = process.platform) {
  if (input.type !== 'keyDown') return false;
  const shortcut = parseAccelerator(accelerator, platform);
  // AZERTY Ctrl+A has code KeyQ: matching that position would unexpectedly quit.
  // Cyrillic input and shifted punctuation still need their physical key code.
  const code = /^[a-z]$/i.test(input.key) ? `Key${input.key.toUpperCase()}` : input.code;
  return Boolean(
    shortcut &&
    shortcut.codes.includes(code) &&
    input.control === shortcut.control &&
    input.meta === shortcut.meta &&
    input.alt === shortcut.alt &&
    shortcut.shifts.includes(input.shift),
  );
}

/** Show desktop-appropriate shortcut names rather than Electron's manifest aliases. */
export function shortcutLabel(accelerator: string, platform = process.platform) {
  return accelerator
    .replace(/\b(?:CmdOrCtrl|CommandOrControl)\b/gi, platform === 'darwin' ? 'Cmd' : 'Ctrl')
    .replace(/\bControl\b/gi, 'Ctrl')
    .replace(/\bCommand\b/gi, 'Cmd')
    .replace(/\bPlus\b/gi, '+');
}

/** Keep the camera's unmodified Alt key away from native menu handling. */
export function isBareAlt(input: Input) {
  return input.key === 'Alt' && !input.control && !input.meta && !input.shift;
}

/** Refuse ambiguous bindings, including aliases that select the same physical key. */
export function validateMenuAccelerators(template: readonly MenuItemConstructorOptions[], platform = process.platform) {
  const bindings = new Map<string, string>();
  const record = (accelerator: string, label: string) => {
    const shortcut = parseAccelerator(accelerator, platform);
    if (!shortcut) throw new TypeError(`Unsupported menu accelerator '${accelerator}' for '${label}'`);
    for (const code of shortcut.codes) {
      for (const shift of shortcut.shifts) {
        const binding = JSON.stringify([code, shortcut.control, shortcut.meta, shortcut.alt, shift]);
        const previous = bindings.get(binding);
        if (previous)
          throw new TypeError(`Menu accelerator '${accelerator}' for '${label}' conflicts with '${previous}'`);
        bindings.set(binding, label);
      }
    }
  };
  record('F10', 'Focus Menu Bar');
  for (const group of template) {
    if (!Array.isArray(group.submenu)) continue;
    for (const item of group.submenu) {
      if (item.accelerator) record(item.accelerator, item.label ?? item.role ?? 'menu command');
    }
  }
}

/** Return whether a shortcut was consumed, so the page cannot also handle its key. */
export function dispatchMenuAccelerator(menu: Menu, input: Input, window: BrowserWindow, quit: () => void) {
  for (const [groupIndex, group] of menu.items.entries()) {
    if (!group.visible || !group.enabled || !group.submenu) continue;
    for (const [itemIndex, item] of group.submenu.items.entries()) {
      if (
        item.visible &&
        item.enabled &&
        item.type === 'normal' &&
        !item.submenu &&
        item.accelerator &&
        matchesAccelerator(item.accelerator, input)
      ) {
        // Holding a zoom shortcut should keep zooming, while toggles and app commands
        // must not repeatedly activate just because their key remains down.
        if (!input.isAutoRepeat || ['zoomin', 'zoomout'].includes(item.role?.toLowerCase() ?? '')) {
          runMenuCommand(menu, `${groupIndex}:${itemIndex}`, window, quit);
        }
        return true;
      }
    }
  }
  return false;
}
