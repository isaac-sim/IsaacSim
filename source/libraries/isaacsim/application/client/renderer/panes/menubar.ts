// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import type { MenuDefinition } from '../contracts.js';
import { element } from '../dom.js';
export interface Availability {
  canOpen: boolean;
  short?: string;
  hint?: string;
}
type Available = (verb: string) => Availability | null;
// Browsers use manifest commands; desktop windows use the same in-page
// controls with Electron's command definitions and role implementations.
import type { DesktopMenu, HostBridge } from '../desktop-contracts.js';
import type { ContextMenuItem } from '../context-menu.js';
import { closeMenu, handlesSubmenuNavigation, openContextMenu } from '../context-menu.js';
import * as state from '../state.js';
import * as storage from '../storage.js';

export interface LocalMenu {
  label: string;
  items(): readonly ContextMenuItem[];
}

/**
 * The items one menu should render, given what is currently available.
 *
 * Pure, and exported so the test drives THIS rather than a copy of it. That distinction
 * has bitten this app before: a test that reimplements the mapping it is checking passes
 * happily while the production code does something else.
 *
 * @param menu one menu of the manifest: {label, items: [{label, verb}]}
 * @param availability (verb) => { canOpen, short } | null
 */
export function itemsFor(menu: MenuDefinition, availability: Available, onCommand: (verb: string) => unknown) {
  return menu.items.map((item) => {
    const state = availability(item.verb);
    if (!state || state.canOpen) {
      return { label: item.label, run: () => onCommand(item.verb) };
    }
    //: The reason goes in the LABEL, not a tooltip: a disabled button suppresses pointer
    //: events, so its title never appears -- and a greyed item with no explanation reads
    //: as a bug, which is the same reasoning the + button's own hint text was written for.
    return { label: state.short ? `${item.label} — ${state.short}` : item.label, enabled: false };
  });
}

/** Build a browser menu bar from the application's commands. */
export function mount(
  {
    menus = [],
    onCommand,
    availability = () => null,
    localMenus = [],
  }: {
    menus?: readonly MenuDefinition[];
    onCommand(verb: string): unknown;
    availability?: Available;
    localMenus?: readonly LocalMenu[];
  },
  root = document,
) {
  mountButtons(
    [
      ...menus.map((menu) => ({ label: menu.label, items: () => itemsFor(menu, availability, onCommand) })),
      ...localMenus,
    ],
    (menu) => menu.items(),
    root,
  );
}

/** Manage desktop menus and visibility without depending on a native menu bar. */
export function createDesktopMenuBar(bridge: HostBridge, root = document) {
  const bar = element(root, 'menubar');
  const key = storage.MENUBAR_KEY;
  let hidden = storage.read(key, null)?.hidden === true;
  let controls: ReturnType<typeof mountButtons> | undefined;
  let focusWhenMounted = false;
  const setHidden = (value: boolean) => {
    hidden = value;
    controls?.close();
    if (controls) bar.hidden = hidden;
    storage.write(key, { hidden });
  };
  return {
    mount(menus: readonly DesktopMenu[], localMenus: readonly LocalMenu[] = []) {
      bar.hidden = hidden;
      const desktopMenus = menus.map((menu, index) => ({
        label: menu.label,
        items: async () => {
          const current = await bridge.menus();
          return (current?.[index]?.items ?? []).map((item): ContextMenuItem => {
            if (item.type === 'separator') return { separator: true };
            return {
              label: item.shortcutLabel ? `${item.label} (${item.shortcutLabel})` : item.label,
              enabled: item.enabled,
              run: () => {
                void bridge.runMenuCommand(item.id).catch((error) => state.fail('menu', error));
              },
            };
          });
        },
      }));
      const helpIndex = desktopMenus.findIndex((menu) => menu.label === 'Help');
      const insertion = helpIndex < 0 ? desktopMenus.length : helpIndex;
      controls = mountButtons(
        [...desktopMenus.slice(0, insertion), ...localMenus, ...desktopMenus.slice(insertion)],
        (menu) => menu.items(),
        root,
        false,
      );
      if (focusWhenMounted) controls.focus();
    },
    toggle() {
      focusWhenMounted = false;
      setHidden(!hidden);
    },
    focus() {
      setHidden(false);
      focusWhenMounted = true;
      controls?.focus();
    },
  };
}

function mountButtons<T extends { label: string }>(
  menus: readonly T[],
  items: (menu: T, index: number) => readonly ContextMenuItem[] | Promise<readonly ContextMenuItem[]>,
  root: Document,
  showBar = true,
) {
  const bar = element(root, 'menubar');
  if (showBar) bar.hidden = false;
  let request = 0;
  let active: HTMLButtonElement | null = null;
  let opening: HTMLButtonElement | null = null;
  const buttons: HTMLButtonElement[] = [];
  const cancel = () => {
    request++;
    opening = null;
  };
  const close = () => {
    cancel();
    if (active) closeMenu();
  };
  const open = (button: HTMLButtonElement, menu: T, index: number) => {
    close();
    closeMenu();
    const pending = request;
    opening = button;
    void Promise.resolve()
      .then(() => items(menu, index))
      .then((entries) => {
        if (pending !== request || bar.hidden || !button.isConnected) return;
        opening = null;
        const box = button.getBoundingClientRect();
        openContextMenu({
          x: box.left,
          y: box.bottom,
          items: entries,
          onClose: () => {
            button.setAttribute('aria-expanded', 'false');
            if (active === button) active = null;
          },
        });
        button.setAttribute('aria-expanded', 'true');
        active = button;
      })
      .catch((error) => {
        if (pending === request) opening = null;
        state.fail('menu', error);
      });
  };
  // A delayed IPC reply must not reopen a menu after dismissal, navigation or hiding.
  root.addEventListener('pointerdown', cancel, true);
  window.addEventListener('blur', close);
  root.addEventListener(
    'keydown',
    (event) => {
      if (event.key === 'Escape') {
        const button = active ?? opening;
        close();
        if (button) {
          event.preventDefault();
          event.stopPropagation();
          button.focus();
        }
        return;
      }
      const focused = buttons.find((button) => button === root.activeElement);
      const selected = active ?? focused;
      if (!selected || event.altKey || event.ctrlKey || event.metaKey) return;
      if (handlesSubmenuNavigation(event)) return;
      if (event.key === 'Tab') {
        if (active) {
          close();
          selected.focus();
        }
        cancel();
        return;
      }
      const at = buttons.indexOf(selected);
      if (event.key === 'ArrowLeft' || event.key === 'ArrowRight' || event.key === 'Home' || event.key === 'End') {
        event.preventDefault();
        event.stopPropagation();
        const wasOpen = active !== null;
        close();
        const next =
          event.key === 'Home'
            ? 0
            : event.key === 'End'
              ? buttons.length - 1
              : (at + (event.key === 'ArrowRight' ? 1 : -1) + buttons.length) % buttons.length;
        const button = buttons[next]!;
        button.focus();
        if (wasOpen) open(button, menus[next]!, next);
      } else if (focused && (event.key === 'ArrowDown' || event.key === 'ArrowUp')) {
        event.preventDefault();
        event.stopPropagation();
        open(selected, menus[at]!, at);
      }
    },
    true,
  );
  for (const [index, menu] of menus.entries()) {
    const button = root.createElement('button');
    button.type = 'button';
    button.className = 'menubar-item';
    button.textContent = menu.label;
    button.setAttribute('aria-haspopup', 'menu');
    button.setAttribute('aria-expanded', 'false');
    button.addEventListener('click', () => open(button, menu, index));
    buttons.push(button);
    bar.appendChild(button);
  }
  return { close, focus: () => buttons[0]?.focus() };
}
