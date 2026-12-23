// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import assert from 'node:assert/strict';
import { createRequire } from 'node:module';
import { test } from 'node:test';

const require = createRequire(import.meta.url);
const { desktopMenus, runMenuCommand, matchesAccelerator, dispatchMenuAccelerator, isBareAlt, shortcutLabel } =
  require('../../dist/electron/desktop-menu.cjs');

const key = (name, extra = {}) => ({
  code: /^[a-z]$/i.test(name) ? `Key${name.toUpperCase()}` : ({ '+': 'Equal', '=': 'Equal', '-': 'Minus' }[name] ?? name),
  key: name, type: 'keyDown', control: true, meta: false, alt: false, shift: false, isAutoRepeat: false, ...extra,
});
const leaf = (extra = {}) => ({ label: 'Open', type: 'normal', enabled: true, visible: true, click() {}, ...extra });
function fixture() {
  const clicked = [];
  const item = leaf({ accelerator: 'CmdOrCtrl+O', click(...args) { clicked.push(args); } });
  const group = { label: 'File', enabled: true, visible: true, submenu: { items: [item, leaf({ type: 'separator' })] } };
  return { menu: { items: [group] }, group, item, clicked, window: { webContents: {} } };
}

test('serialized menus preserve stable command IDs and current availability', () => {
  const { menu, item, group } = fixture();
  assert.deepEqual(desktopMenus(menu), [{ label: 'File', items: [
    { type: 'normal', id: '0:0', label: 'Open', enabled: true, accelerator: 'CmdOrCtrl+O', shortcutLabel: shortcutLabel('CmdOrCtrl+O') },
    { type: 'separator' },
  ] }]);
  item.enabled = false;
  item.label = 'Open — Waiting for host';
  assert.deepEqual(desktopMenus(menu)[0].items[0], {
    type: 'normal', id: '0:0', label: item.label, enabled: false, accelerator: 'CmdOrCtrl+O', shortcutLabel: shortcutLabel('CmdOrCtrl+O'),
  });
  item.enabled = true;
  group.enabled = false;
  assert.equal(desktopMenus(menu)[0].items[0].enabled, false);
  group.visible = false;
  assert.deepEqual(desktopMenus(menu), []);
});

test('commands invoke the Electron instance signature and reject unavailable or forged IDs', () => {
  const { menu, item, group, clicked, window } = fixture();
  runMenuCommand(menu, '0:0', window, () => {});
  assert.deepEqual(clicked, [[{}, window, window.webContents]]);
  for (const id of [null, {}, '0', '01:0', '0:0:0', '0:1', '1:0', '0:-1', '__proto__:0']) {
    assert.throws(() => runMenuCommand(menu, id, window, () => {}), /menu command/i);
  }
  for (const [object, field] of [[item, 'enabled'], [item, 'visible'], [group, 'enabled'], [group, 'visible']]) {
    object[field] = false;
    assert.throws(() => runMenuCommand(menu, '0:0', window, () => {}), /unavailable/);
    object[field] = true;
  }
  assert.equal(clicked.length, 1);
});

test('local shortcuts require the declared modifiers and a keydown', () => {
  assert.equal(matchesAccelerator('CmdOrCtrl+O', key('o'), 'linux'), true);
  assert.equal(matchesAccelerator('Control+Shift+S', key('S', { shift: true })), true);
  assert.equal(matchesAccelerator('CommandOrControl+O', key('o', { control: false, meta: true }), 'darwin'), true);
  for (const input of [key('o', { type: 'keyUp' }),
    key('o', { shift: true }), key('o', { alt: true }), key('o', { meta: true }), key('o', { control: false })]) {
    assert.equal(matchesAccelerator('Ctrl+O', input), false);
  }
  assert.equal(matchesAccelerator('F11', key('F11', { control: false })), true);
  assert.equal(matchesAccelerator('Ctrl+Plus', key('+', { shift: true })), true);
  assert.equal(matchesAccelerator('Ctrl++', key('+', { shift: true })), true);
  assert.equal(matchesAccelerator('Ctrl+-', key('-')), true);
  assert.equal(matchesAccelerator('Ctrl+Plus', key('=')), true);
  assert.equal(matchesAccelerator('Ctrl+Bogus+O', key('o')), false);
});

test('shortcuts invoke current enabled commands only', () => {
  const { menu, item, clicked, window } = fixture();
  assert.equal(dispatchMenuAccelerator(menu, key('o'), window, () => {}), true);
  item.enabled = false;
  assert.equal(dispatchMenuAccelerator(menu, key('o'), window, () => {}), false);
  item.enabled = true;
  item.visible = false;
  assert.equal(dispatchMenuAccelerator(menu, key('o'), window, () => {}), false);
  assert.equal(clicked.length, 1);
});


test('physical shortcuts survive Shift punctuation and non-Latin layouts', () => {
  assert.equal(matchesAccelerator('Ctrl+Shift+1', key('!', { code: 'Digit1', shift: true })), true);
  assert.equal(matchesAccelerator('Ctrl+Shift+-', key('_', { code: 'Minus', shift: true })), true);
  assert.equal(matchesAccelerator('Ctrl+O', key('щ', { code: 'KeyO' })), true);
  assert.equal(matchesAccelerator('Ctrl+Shift+1', key('!', { code: 'Digit1' })), false);
  assert.equal(matchesAccelerator('Ctrl+Plus', key('+', { code: 'NumpadAdd' })), true);
});

test('Latin layouts use the labelled letter instead of triggering physical-position commands', () => {
  const { menu, item, window } = fixture();
  item.role = 'quit';
  item.accelerator = 'CmdOrCtrl+Q';
  let quits = 0;
  // AZERTY Ctrl+A must reach the text field, not Quit at the same QWERTY position.
  assert.equal(dispatchMenuAccelerator(menu, key('a', { code: 'KeyQ' }), window, () => { quits++; }), false);
  assert.equal(quits, 0);
  assert.equal(dispatchMenuAccelerator(menu, key('q', { code: 'KeyA' }), window, () => { quits++; }), true);
  assert.equal(quits, 1);
  assert.equal(matchesAccelerator('Ctrl+R', key('p', { code: 'KeyR' })), false, 'Dvorak P must not reload');
  assert.equal(matchesAccelerator('Ctrl+R', key('r', { code: 'KeyO' })), true);
  assert.equal(matchesAccelerator('Ctrl+O', key('o', { code: 'KeyP' })), true);
  assert.equal(matchesAccelerator('Ctrl+Y', key('y', { code: 'KeyZ' })), true, 'QWERTZ keeps its printed letters');
});

test('unsupported item types and submenus are neither shown nor dispatched', () => {
  const { menu, group, window, clicked } = fixture();
  group.submenu.items = [leaf({ type: 'checkbox' }), leaf({ type: 'radio' }),
    leaf({ type: 'submenu', submenu: { items: [] } }), leaf({ submenu: { items: [] } })];
  for (const item of group.submenu.items) item.accelerator = 'Ctrl+O';
  assert.deepEqual(desktopMenus(menu), [{ label: 'File', items: [] }]);
  assert.equal(dispatchMenuAccelerator(menu, key('o'), window, () => {}), false);
  for (let index = 0; index < group.submenu.items.length; index++) {
    assert.throws(() => runMenuCommand(menu, `0:${index}`, window, () => {}), /unavailable/);
  }
  assert.deepEqual(clicked, []);
});

test('held zoom shortcuts repeat while toggles are consumed without repetition', () => {
  const { menu, item, window, clicked } = fixture();
  const repeated = key('o', { isAutoRepeat: true });
  assert.equal(dispatchMenuAccelerator(menu, repeated, window, () => {}), true);
  assert.equal(clicked.length, 0);
  item.role = 'zoomIn';
  assert.equal(dispatchMenuAccelerator(menu, repeated, window, () => {}), true);
  assert.equal(dispatchMenuAccelerator(menu, repeated, window, () => {}), true);
  assert.equal(clicked.length, 2);
});

test('quit and fullscreen use public actions without native role dispatch', () => {
  const { menu, item, window, clicked } = fixture();
  let quit = 0, fullscreen = false;
  window.isFullScreen = () => fullscreen;
  window.setFullScreen = value => { fullscreen = value; };
  item.role = 'quit';
  runMenuCommand(menu, '0:0', window, () => { quit++; });
  assert.equal(quit, 1);
  item.role = 'togglefullscreen';
  runMenuCommand(menu, '0:0', window, () => {});
  assert.equal(fullscreen, true);
  runMenuCommand(menu, '0:0', window, () => {});
  assert.equal(fullscreen, false);
  assert.equal(clicked.length, 0);
});

test('shortcut labels resolve platform aliases', () => {
  assert.equal(shortcutLabel('CmdOrCtrl+Shift+K', 'linux'), 'Ctrl+Shift+K');
  assert.equal(shortcutLabel('CommandOrControl+Plus', 'darwin'), 'Cmd++');
});

test('only bare Alt is reserved for camera navigation', () => {
  const alt = key('Alt', { control: false, code: 'AltLeft', alt: true });
  assert.equal(isBareAlt(alt), true);
  for (const modifier of ['control', 'meta', 'shift']) assert.equal(isBareAlt({ ...alt, [modifier]: true }), false);
  assert.equal(isBareAlt(key('a', { control: false, alt: true })), false);
});
