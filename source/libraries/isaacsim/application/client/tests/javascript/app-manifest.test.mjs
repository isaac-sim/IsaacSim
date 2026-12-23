// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// The main-process manifest: validation, defaults, the native menu built from it, and the
// Alt rule.
//
// Alt steers the camera (Alt+LMB orbits, Alt+WASD crawls), and on Windows the bare Alt key
// is what activates the menu bar. The main process therefore swallows the bare Alt key,
// and ONLY that. Both halves of why that is safe are pinned here: the suppression is
// narrow, and no menu item may want Alt in the first place -- add an `Alt+Something`
// accelerator and the suppression silently eats it, so the manifest refuses one.

import { test } from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { fileURLToPath } from 'node:url';
import { createRequire } from 'node:module';

const require = createRequire(import.meta.url);
const { menuTemplate, normalizeManifest } = require('../../dist/electron/app-manifest.cjs');

const MINIMAL = { title: 'Some App', rendererDir: '/apps/some/renderer' };
const MENUS = [
  { label: 'File', items: [{ label: 'Open…', verb: 'browse', accelerator: 'CmdOrCtrl+O' }] },
  { label: 'Tools', items: [{ label: 'Do it', verb: 'do' }] },
];

test('defaults are filled in', () => {
  const manifest = normalizeManifest(MINIMAL);
  assert.equal(manifest.rendererEntry, 'index.js');
  assert.equal(manifest.envPrefix, 'APP');
  assert.equal(manifest.defaultPort, 8214);
  assert.equal(manifest.host, null, 'no host means attach-only');
  assert.deepEqual(manifest.menus, []);
  assert.ok(Object.isFrozen(manifest));
});

test('a manifest missing its identity is refused', () => {
  assert.throws(() => normalizeManifest(null), /object/);
  assert.throws(() => normalizeManifest({ rendererDir: '/r' }), /title/);
  assert.throws(() => normalizeManifest({ title: 'x' }), /rendererDir/);
  assert.throws(() => normalizeManifest({ title: 'x', rendererDir: 'relative' }), /rendererDir/);
});

test('the renderer entry cannot leave the app directory', () => {
  for (const entry of ['../evil.js', 'a/../../b.js', '/abs.js', 'index.html', '']) {
    assert.throws(() => normalizeManifest({ ...MINIMAL, rendererEntry: entry }),
      /rendererEntry/, entry);
  }
  assert.equal(normalizeManifest({ ...MINIMAL, rendererEntry: 'sub/main.js' }).rendererEntry,
    'sub/main.js');
});

test('a host needs a command and a launcher', () => {
  assert.throws(() => normalizeManifest({ ...MINIMAL, host: { launcher: ['x'] } }), /command/);
  assert.throws(() => normalizeManifest({ ...MINIMAL, host: { command: 'py' } }), /launcher/);
  const { host } = normalizeManifest({
    ...MINIMAL, host: { command: 'py', launcher: ['run.py'], extraArgs: ['--x'] },
  });
  assert.deepEqual(host, { command: 'py', launcher: ['run.py'], cwd: null, env: {}, extraArgs: ['--x'] });
});

test('menu items need a label and a verb', () => {
  assert.throws(() => normalizeManifest({ ...MINIMAL, menus: [{ label: 'File' }] }), /items/);
  assert.throws(() => normalizeManifest({
    ...MINIMAL, menus: [{ label: 'File', items: [{ label: 'x' }] }],
  }), /verb/);
});

test('no menu accelerator may use Alt, which is what makes swallowing it safe', () => {
  for (const accelerator of ['Alt+F', 'CmdOrCtrl+Alt+O', 'alt+x']) {
    assert.throws(() => normalizeManifest({
      ...MINIMAL, menus: [{ label: 'File', items: [{ label: 'x', verb: 'x', accelerator }] }],
    }), /Alt/, accelerator);
  }
});

test('the native menu is the app menus, then View and Help, with Quit on File', () => {
  const sent = [];
  const template = menuTemplate(normalizeManifest({ ...MINIMAL, menus: MENUS }), {
    send: (verb) => () => sent.push(verb),
    openHostApi: () => sent.push('help'),
  });
  assert.deepEqual(template.map((menu) => menu.label), ['File', 'Tools', 'View', 'Help']);
  const [file, tools] = template;
  assert.equal(file.submenu[0].accelerator, 'CmdOrCtrl+O');
  assert.equal(file.submenu.at(-1).role, 'quit');
  assert.equal('accelerator' in tools.submenu[0], false);
  file.submenu[0].click();
  tools.submenu[0].click();
  template[3].submenu[0].click();
  assert.deepEqual(sent, ['browse', 'do', 'help']);
});

test('an app without a File menu still gets Quit', () => {
  const template = menuTemplate(normalizeManifest({ ...MINIMAL, menus: [MENUS[1]] }), {
    send: () => () => {}, openHostApi: () => {}, platform: 'win32',
  });
  assert.deepEqual(template.map((menu) => menu.label), ['File', 'Tools', 'View', 'Help']);
  assert.deepEqual(template[0].submenu, [{ role: 'quit', accelerator: 'CmdOrCtrl+Q' }]);
});

// -- the main process swallows the bare Alt key, and only that ---------------------

const main = readFileSync(fileURLToPath(new URL('../../dist/electron/main.cjs', import.meta.url)), 'utf8');
test('the native menu is built from the manifest, not written into main.cjs', () => {
  assert.match(main, /menuTemplate\)?\(manifest/);
  assert.doesNotMatch(main, /click:\s*send\('/, 'a hard-coded menu verb crept back in');
});

// -- details the protocol handler and the menu depend on ---------------------------

const { rendererFile } = require('../../dist/electron/app-manifest.cjs');
const ROOTS = { shellDir: '/fw/renderer', appDir: '/apps/some/renderer' };

test('the renderer directory is resolved, so a trailing separator still serves files', () => {
  const manifest = normalizeManifest({ ...MINIMAL, rendererDir: '/apps/some/renderer/' });
  assert.equal(manifest.rendererDir, '/apps/some/renderer');
  assert.equal(rendererFile('app://renderer/app/index.js',
    { shellDir: '/fw/renderer', appDir: manifest.rendererDir }), '/apps/some/renderer/index.js');
});

test('a default port that is not a port is refused', () => {
  for (const port of [0, 70000, 1.5, '8214']) {
    assert.throws(() => normalizeManifest({ ...MINIMAL, defaultPort: port }), /port/, String(port));
  }
});

test('shell and app files map to their own directories', () => {
  assert.equal(rendererFile('app://renderer/index.html', ROOTS), '/fw/renderer/index.html');
  assert.equal(rendererFile('app://renderer/panes/stage.js', ROOTS), '/fw/renderer/panes/stage.js');
  assert.equal(rendererFile('app://renderer/app.js', ROOTS), '/fw/renderer/app.js',
    'the shell bootstrap is not the app mount');
  assert.equal(rendererFile('app://renderer/app/panes/x.js', ROOTS), '/apps/some/renderer/panes/x.js');
});

test('nothing outside the two directories is served', () => {
  for (const url of [
    'app://renderer/../secret', 'app://renderer/%2e%2e/secret', 'app://renderer/a/%2f..%2f..%2fsecret',
    'app://renderer/app/../../secret', 'app://renderer/app/%2e%2e%2f%2e%2e%2fsecret',
  ]) {
    const file = rendererFile(url, ROOTS);
    assert.ok(file === null || file.startsWith('/fw/renderer/') || file.startsWith('/apps/some/renderer/'),
      `${url} escaped to ${file}`);
  }
  assert.equal(rendererFile('app://renderer/app/%2e%2e%2f%2e%2e%2fsecret', ROOTS), null);
});

test('malformed escapes and other hosts are refused, not thrown', () => {
  assert.equal(rendererFile('app://renderer/%E0', ROOTS), null);
  assert.equal(rendererFile('app://elsewhere/index.html', ROOTS), null);
  assert.equal(rendererFile('file:///etc/passwd', ROOTS), null);
});

test('an unavailable native menu item is disabled and says why', () => {
  const template = menuTemplate(normalizeManifest({
    ...MINIMAL, menus: [{ label: 'Viewport', items: [{ label: 'New Viewport', verb: 'viewport' }] }],
  }), {
    send: () => () => {}, openHostApi: () => {},
    availability: (verb) => (verb === 'viewport' ? { canOpen: false, reason: 'Waiting for host' } : null),
  });
  const item = template.find((menu) => menu.label === 'Viewport').submenu[0];
  assert.equal(item.enabled, false);
  assert.equal(item.label, 'New Viewport — Waiting for host');
  const open = menuTemplate(normalizeManifest({ ...MINIMAL, menus: MENUS }), {
    send: () => () => {}, openHostApi: () => {},
    availability: () => ({ canOpen: true, reason: '' }),
  });
  assert.equal('enabled' in open[0].submenu[0], false);
});


test('Electron allows its configured host without widening script or frame policies', () => {
  const { rendererHtml } = require('../../dist/electron/app-manifest.cjs');
  const html = `<meta http-equiv="Content-Security-Policy" content="default-src 'self'; connect-src 'self'; img-src 'self' data:; frame-src http://127.0.0.1:*" />`;
  for (const host of ['http://127.0.0.1:8214', 'http://[::1]:8214', 'https://viewer.example:8443/path']) {
    const result = rendererHtml(html, host);
    const origin = new URL(host).origin;
    assert.ok(result.includes(`connect-src 'self' ${origin};`));
    assert.ok(result.includes(`img-src 'self' ${origin} data:;`));
    assert.ok(result.includes("default-src 'self';"));
    assert.ok(result.includes('frame-src http://127.0.0.1:*'));
  }
  assert.throws(() => rendererHtml(html, 'file:///tmp/host'), /HTTP/);
});

for (const platform of ['linux', 'win32', 'darwin']) {
  test(`desktop menu defaults preserve platform behavior (${platform})`, () => {
    const sent = [];
    const template = menuTemplate(normalizeManifest(MINIMAL), {
      platform, send: (verb) => () => sent.push(verb), openHostApi() {},
    });
    const view = template.find(menu => menu.label === 'View');
    const toggle = view.submenu.find(item => item.label === 'Toggle Menu Bar');
    assert.ok(toggle);
    if (toggle) {
      assert.equal(toggle.accelerator, 'CmdOrCtrl+Shift+M');
      toggle.click();
      assert.deepEqual(sent, ['menu-bar-toggle']);
    }
    const roles = template.flatMap(menu => menu.submenu).filter(item => item.role);
    assert.equal(roles.every(item => Boolean(item.accelerator)), true);
  });
}


for (const platform of ['linux', 'win32', 'darwin']) {
  test(`framework shortcuts cannot be shadowed by app commands (${platform})`, () => {
    for (const accelerator of ['CmdOrCtrl+R', 'CommandOrControl+Shift+M', 'F10', 'CmdOrCtrl+=']) {
      assert.throws(() => menuTemplate(normalizeManifest({ ...MINIMAL, menus: [
        { label: 'Tools', items: [{ label: 'App action', verb: 'action', accelerator }] },
      ] }), { platform, send: () => () => {}, openHostApi() {} }), /conflicts with/);
    }
  });
}

test('physical aliases cannot assign the same shortcut twice', () => {
  assert.throws(() => menuTemplate(normalizeManifest({ ...MINIMAL, menus: [
    { label: 'Tools', items: [
      { label: 'First', verb: 'first', accelerator: 'Ctrl+Shift+1' },
      { label: 'Second', verb: 'second', accelerator: 'Control+!' },
    ] },
  ] }), { platform: 'linux', send: () => () => {}, openHostApi() {} }), /conflicts with/);
});
