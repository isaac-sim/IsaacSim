// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
export type ContextMenuItem =
  | { separator: true; label?: string; run?: never; enabled?: never }
  | {
      separator?: false;
      label: string;
      run?: () => unknown;
      enabled?: boolean;
      checked?: boolean;
      submenu?: readonly ContextMenuItem[];
    };
//
// One right-click menu, built in the page.
//
// NOT Electron's native `Menu`. The same client is served to a plain browser, so anything
// reachable only through `simHost` would make right-click work in the app and silently do
// nothing in the browser -- and this pane is the one place that most looks like it should
// behave like a file manager. A DOM menu behaves identically in both.
//
// Shared rather than per-pane because a menu is mostly dismissal rules -- outside click,
// Escape, scroll, resize, a second right-click -- and every pane that grows one would
// otherwise reimplement them, differently.

//: Space to leave when flipping a menu that would overflow the window.
const EDGE_MARGIN_PX = 4;

interface MenuLevel {
  menu: HTMLUListElement;
  buttons: HTMLButtonElement[];
  submenus: Map<HTMLButtonElement, readonly ContextMenuItem[]>;
  parent: HTMLButtonElement | undefined;
}

const openMenus: MenuLevel[] = [];
let anchor: Element | null = null;
let notifyClosed: (() => void) | undefined;

function closeLevels(from: number) {
  for (const level of openMenus.splice(from).reverse()) {
    level.parent?.setAttribute('aria-expanded', 'false');
    level.menu.remove();
  }
}

/** Close whatever menu is open. Safe to call when none is. */
export function closeMenu() {
  if (!openMenus.length) return;
  closeLevels(0);
  anchor = null;
  document.removeEventListener('pointerdown', onPointerDown, true);
  document.removeEventListener('keydown', onKeyDown, true);
  window.removeEventListener('blur', closeMenu);
  window.removeEventListener('resize', closeMenu);
  document.removeEventListener('scroll', onScroll, true);
  const notify = notifyClosed;
  notifyClosed = undefined;
  notify?.();
}

function onScroll(event: Event) {
  const scrollingMenu = openMenus.findIndex(({ menu }) => menu === event.target);
  if (scrollingMenu !== -1) {
    closeLevels(scrollingMenu + 1);
    return;
  }
  // A different pane may scroll itself while loading; only follow the menu's anchor.
  if (
    event.target === document ||
    (event.target &&
      'contains' in event.target &&
      typeof event.target.contains === 'function' &&
      event.target.contains(anchor))
  )
    closeMenu();
}

function onPointerDown(event: PointerEvent) {
  // Capture phase, so a click that lands on a pane behind the menu closes it before that
  // pane acts on it -- otherwise dismissing the menu also selected whatever was under it.
  if (!openMenus.some(({ menu }) => menu.contains(event.target as Node | null))) closeMenu();
}

/** Whether a horizontal arrow belongs to a submenu rather than the top-level menu bar. */
export function handlesSubmenuNavigation(event: KeyboardEvent): boolean {
  const level = openMenus.find(({ menu }) => menu.contains(document.activeElement));
  if (!level) return false;
  return (
    (event.key === 'ArrowLeft' && level.parent !== undefined) ||
    (event.key === 'ArrowRight' && level.submenus.has(document.activeElement as HTMLButtonElement))
  );
}

function onKeyDown(event: KeyboardEvent) {
  if (!openMenus.length) return;
  if (event.key === 'Escape') {
    event.stopPropagation();
    closeMenu();
    return;
  }
  const level = openMenus.find(({ menu }) => menu.contains(document.activeElement)) ?? openMenus.at(-1)!;
  if (handlesSubmenuNavigation(event)) {
    event.preventDefault();
    event.stopPropagation();
    if (event.key === 'ArrowLeft') {
      const parent = level.parent!;
      closeLevels(openMenus.indexOf(level));
      parent.focus({ preventScroll: true });
    } else {
      openSubmenu(level, document.activeElement as HTMLButtonElement, true);
    }
    return;
  }
  const items = level.buttons.filter((button) => !button.disabled);
  if (!items.length) return;
  const at = items.findIndex((item) => item === document.activeElement);
  if (event.key === 'ArrowDown' || event.key === 'ArrowUp' || event.key === 'Home' || event.key === 'End') {
    event.preventDefault();
    event.stopPropagation();
    closeLevels(openMenus.indexOf(level) + 1);
    const next =
      event.key === 'Home'
        ? 0
        : event.key === 'End'
          ? items.length - 1
          : (at + (event.key === 'ArrowDown' ? 1 : -1) + items.length) % items.length;
    items[next]!.focus();
  }
}

function positionMenu(menu: HTMLUListElement, x: number, y: number, parent?: HTMLButtonElement) {
  const box = menu.getBoundingClientRect();
  const parentBox = parent?.getBoundingClientRect();
  const preferredLeft = x + box.width > window.innerWidth ? (parentBox?.left ?? x) - box.width : x;
  const preferredTop = parent ? y : y + box.height > window.innerHeight ? y - box.height : y;
  menu.style.left = `${Math.max(EDGE_MARGIN_PX, Math.min(preferredLeft, window.innerWidth - box.width - EDGE_MARGIN_PX))}px`;
  menu.style.top = `${Math.max(EDGE_MARGIN_PX, Math.min(preferredTop, window.innerHeight - box.height - EDGE_MARGIN_PX))}px`;
}

function openSubmenu(level: MenuLevel, button: HTMLButtonElement, focus: boolean) {
  const items = level.submenus.get(button);
  if (!items || button.disabled) return;
  const next = openMenus.indexOf(level) + 1;
  if (openMenus[next]?.parent !== button) {
    closeLevels(next);
    const child = createMenu(items, button);
    const box = button.getBoundingClientRect();
    positionMenu(child.menu, box.right, box.top, button);
    button.setAttribute('aria-expanded', 'true');
  }
  if (focus) openMenus[next]?.buttons.find((item) => !item.disabled)?.focus();
}

function createMenu(items: readonly ContextMenuItem[], parent?: HTMLButtonElement): MenuLevel {
  const menu = document.createElement('ul');
  menu.className = 'context-menu';
  menu.setAttribute('role', 'menu');
  if (parent) menu.setAttribute('aria-label', parent.textContent ?? '');
  const level: MenuLevel = { menu, buttons: [], submenus: new Map(), parent };
  for (const item of items) {
    const li = document.createElement('li');
    if (item.separator) {
      li.className = 'context-separator';
      li.setAttribute('role', 'separator');
      menu.appendChild(li);
      continue;
    }
    const button = document.createElement('button');
    button.type = 'button';
    button.setAttribute('role', item.checked === undefined ? 'menuitem' : 'menuitemradio');
    button.setAttribute('aria-label', item.label);
    button.textContent = item.label;
    if (item.checked !== undefined) button.setAttribute('aria-checked', String(item.checked));
    // Keep unavailable actions visible so opening a menu does not change its shape.
    if (item.enabled === false) button.disabled = true;
    if (item.submenu) {
      level.submenus.set(button, item.submenu);
      button.setAttribute('aria-haspopup', 'menu');
      button.setAttribute('aria-expanded', 'false');
    }
    button.addEventListener('pointerenter', () => {
      if (button.disabled) return;
      button.focus({ preventScroll: true });
      if (item.submenu) openSubmenu(level, button, false);
      else closeLevels(openMenus.indexOf(level) + 1);
    });
    button.addEventListener('click', () => {
      if (button.disabled) return;
      if (item.submenu) openSubmenu(level, button, true);
      else {
        closeMenu();
        item.run?.();
      }
    });
    level.buttons.push(button);
    li.appendChild(button);
    menu.appendChild(li);
  }
  // Measure outside the viewport before placing the menu at its final position.
  menu.style.left = '-9999px';
  menu.style.top = '0px';
  document.body.appendChild(menu);
  openMenus.push(level);
  return level;
}

/**
 * Open a menu at a point.
 *
 * @param options
 * @param options.x Client x, normally the event's.
 * @param options.y Client y.
 * @param options.items Entries in order, including optional nested submenus and checked choices.
 * @param options.onClose Called once when this menu is dismissed.
 */
export function openContextMenu({
  x,
  y,
  items,
  onClose,
}: {
  x: number;
  y: number;
  items: readonly ContextMenuItem[];
  onClose?(): void;
}) {
  closeMenu();
  anchor = document.elementFromPoint(x, y);
  const level = createMenu(items);
  positionMenu(level.menu, x, y);
  notifyClosed = onClose;
  level.buttons.find((button) => !button.disabled)?.focus({ preventScroll: true });
  document.addEventListener('pointerdown', onPointerDown, true);
  document.addEventListener('keydown', onKeyDown, true);
  window.addEventListener('blur', closeMenu);
  window.addEventListener('resize', closeMenu);
  // Capture, because the pane that scrolled is not the document.
  document.addEventListener('scroll', onScroll, true);
  return level.menu;
}

/**
 * Copy `text`, reporting whether it worked.
 *
 * `navigator.clipboard` needs a secure context. Both hosts qualify -- the Electron page is
 * served from `app://`, registered `secure: true`, and the browser reaches the host over
 * `http://127.0.0.1`, which counts as secure -- but a browser may still refuse without a
 * user gesture, so the caller is told rather than left assuming.
 */
export async function copyText(text: string) {
  try {
    await navigator.clipboard.writeText(text);
    return true;
  } catch {
    return false;
  }
}
