// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { spawnSync } from 'node:child_process';
import { createHash } from 'node:crypto';
import { createRequire } from 'node:module';
import { fileURLToPath } from 'node:url';
import { runInNewContext } from 'node:vm';

const root = fileURLToPath(new URL('../../', import.meta.url));
const framework = 'source/libraries/isaacsim/application/client';
const viewer = 'source/applications/apps/sim_viewer/client';

test('public SDK resolves from built assets without repository aliases or sources', t => {
  const temporary = fs.mkdtempSync(path.join(os.tmpdir(), 'isaacsim-sdk-consumer-'));
  t.after(() => fs.rmSync(temporary, { recursive: true, force: true }));
  const installed = path.join(temporary, 'node_modules/@isaacsim/application');
  for (const name of ['package.json', 'dist']) {
    fs.cpSync(path.join(root, framework, name), path.join(installed, name), { recursive: true });
  }
  // Only external declaration dependencies are shared; the SDK is a detached copy.
  for (const name of ['@types', 'electron', 'undici-types']) {
    fs.symlinkSync(path.join(root, 'node_modules', name), path.join(temporary, 'node_modules', name), 'junction');
  }
  fs.writeFileSync(path.join(temporary, 'consumer.mts'), `
import { startApp, startViewer } from '@isaacsim/application/renderer';
import type { PanelDefinition, PanelContext, LayoutNode, RendererManifest, RendererView, RendererViewState } from '@isaacsim/application/renderer';
import { mountStagePanel, mountPropertyPanel } from '@isaacsim/application/panels';
import type { PanelState, SelectionModel, PanelErrors, StagePanelOptions, PropertyPanelOptions } from '@isaacsim/application/panels';
import { HostClient, createSceneServices } from '@isaacsim/application/services';
import type { WorldStateReadResult, WorldStateReadOptions } from '@isaacsim/application/services';
const panel: PanelDefinition = {
  id: 'consumer', title: 'Consumer',
  mount(element, { api, worldState, selection, commands, signal }) {
    element.textContent = api.session() ?? '';
    selection.get();
    commands.dispatch('play');
    signal.throwIfAborted();
  },
};
const manifest: RendererManifest = { panels: [panel] };
function viewState(view: RendererView): RendererViewState { return view.renderer; }
const layout: LayoutNode = { panel: 'consumer' };
declare const context: PanelContext;
context.stage.readHierarchy();
context.properties.inspect(['/World']);
declare const container: HTMLElement, state: PanelState, selection: SelectionModel, errors: PanelErrors;
const client = new HostClient();
client.configure('http://localhost:8214');
const services = createSceneServices(client);
const stageOptions: StagePanelOptions = { ...services, state, selection, errors };
const propertyOptions: PropertyPanelOptions = { ...services, state, selection, errors, isVisible: () => true };
const cleanStage = mountStagePanel(container, stageOptions);
const cleanProperty = mountPropertyPanel(container, propertyOptions);
cleanStage();
cleanProperty();
const readOptions: WorldStateReadOptions = { time: 9223372036854775807n };
const snapshot: Promise<WorldStateReadResult> = client.worldState.read(['/World'], ['mass'], readOptions);
void startApp(manifest);
void startViewer({ panels: [panel] });
// @ts-expect-error Implementation modules are not public SDK exports.
import { configure } from '@isaacsim/application/renderer/api.js';
// @ts-expect-error Panel implementation modules are not public SDK exports.
import { mount } from '@isaacsim/application/panels/stage.js';
// @ts-expect-error Service implementation modules are not public SDK exports.
import { WorldStateClient } from '@isaacsim/application/services/worldstate-client.js';
`);
  fs.writeFileSync(path.join(temporary, 'consumer.cts'), `
import { startMain } from '@isaacsim/application/electron';
import type { MainManifest, HostLaunch } from '@isaacsim/application/electron';
const host: HostLaunch = { command: 'python', launcher: ['-m', 'my_host'], extraArgs: [] };
const manifest: MainManifest = { title: 'Consumer', rendererDir: '/renderer', envPrefix: 'CONSUMER', host };
startMain(manifest);
// @ts-expect-error Main-process helpers are not public SDK exports.
import { normalizeManifest } from '@isaacsim/application/electron/app-manifest.cjs';
`);
  fs.writeFileSync(path.join(temporary, 'tsconfig.json'), JSON.stringify({
    compilerOptions: { target: 'ES2022', module: 'NodeNext', strict: true, noEmit: true, types: ['node'] },
    include: ['consumer.mts', 'consumer.cts'],
  }));
  const checked = spawnSync(process.execPath, [path.join(root, 'node_modules/typescript/bin/tsc'), '-p', temporary], {
    cwd: temporary, encoding: 'utf8',
  });
  assert.equal(checked.status, 0, checked.stdout + checked.stderr);
  const require = createRequire(path.join(temporary, 'consumer.cts'));
  assert.equal(require.resolve('@isaacsim/application/renderer'), path.join(installed, 'dist/renderer/index.js'));
  assert.equal(require.resolve('@isaacsim/application/electron'), path.join(installed, 'dist/electron/index.cjs'));
  assert.equal(require.resolve('@isaacsim/application/panels'), path.join(installed, 'dist/renderer/panels.js'));
  assert.equal(require.resolve('@isaacsim/application/services'), path.join(installed, 'dist/renderer/services.js'));
  assert.equal(require.resolve('@isaacsim/application/panels.css'), path.join(installed, 'dist/renderer/panels.css'));
  for (const name of ['', '/renderer/api.js', '/electron/main.cjs', '/dist/renderer/index.js', '/panels/stage.js', '/services/worldstate-client.js']) {
    assert.throws(() => require.resolve(`@isaacsim/application${name}`), { code: 'ERR_PACKAGE_PATH_NOT_EXPORTED' });
  }
});

test('the panel stylesheet resolves from the installed SDK resource layout', t => {
  const temporary = fs.mkdtempSync(path.join(os.tmpdir(), 'isaacsim-panel-styles-'));
  t.after(() => fs.rmSync(temporary, { recursive: true, force: true }));
  fs.copyFileSync(path.join(root, framework, 'sdk-package.json'), path.join(temporary, 'package.json'));
  fs.mkdirSync(path.join(temporary, 'renderer'));
  const stylesheet = path.join(temporary, 'renderer/panels.css');
  fs.copyFileSync(path.join(root, framework, 'dist/renderer/panels.css'), stylesheet);
  const require = createRequire(path.join(temporary, 'consumer.cjs'));
  assert.equal(require.resolve('@isaacsim/application/panels.css'), stylesheet);
});

test('the shared shell maps public browser SDK entry points and authorizes its exact import map', () => {
  const html = fs.readFileSync(path.join(root, framework, 'dist/renderer/index.html'), 'utf8');
  const map = html.match(/<script type="importmap">([^<]+)<\/script>/);
  assert.ok(map);
  assert.deepEqual(JSON.parse(map[1]), { imports: {
    '@isaacsim/application/renderer': './index.js',
    '@isaacsim/application/panels': './panels.js',
    '@isaacsim/application/services': './services.js',
  } });
  const hash = createHash('sha256').update(map[1]).digest('base64');
  assert.ok(html.includes(`script-src 'self' 'sha256-${hash}'`));
  const policy = html.match(/<meta http-equiv="Content-Security-Policy"\s+content="([^"]+)"/);
  assert.ok(policy);
  assert.doesNotMatch(policy[1], /unsafe-inline/);
  assert.ok(html.indexOf(map[0]) < html.indexOf('<script type="module"'));
});

test('every bare import in served renderer modules is resolved by the shell import map', () => {
  const html = fs.readFileSync(path.join(root, framework, 'dist/renderer/index.html'), 'utf8');
  const { imports } = JSON.parse(html.match(/<script type="importmap">([^<]+)<\/script>/)[1]);
  const pattern = /(?:\bfrom\s*|\bimport\s*\(?\s*)(['"])([^'"]+)\1/g;
  const bare = [];
  for (const directory of [framework, viewer]) {
    const renderer = path.join(root, directory, 'dist/renderer');
    for (const name of fs.readdirSync(renderer, { recursive: true })) {
      if (!name.endsWith('.js')) continue;
      for (const [, , specifier] of fs.readFileSync(path.join(renderer, name), 'utf8').matchAll(pattern)) {
        if (!/^(?:\.{1,2}\/|\/|[a-z][a-z0-9+.-]*:)/i.test(specifier)) {
          bare.push({ module: path.join(directory, 'dist/renderer', name), specifier });
        }
      }
    }
  }
  // The default viewer entry loads through the map, so the scan must see it.
  assert.ok(bare.some(({ module }) => module === path.join(framework, 'dist/renderer/viewer/index.js')));
  for (const { module, specifier } of bare) {
    assert.ok(Object.hasOwn(imports, specifier), `${module} imports unmapped ${specifier}`);
  }
});

test('framework build rejects errors before publishing assets', { timeout: 120_000 }, t => {
  const temporary = fs.mkdtempSync(path.join(os.tmpdir(), 'isaacsim-client-build-'));
  t.after(() => fs.rmSync(temporary, { recursive: true, force: true }));
  for (const name of ['tools/build-clients.mjs', 'tools/typescript', 'package.json', 'package-lock.json', framework]) {
    fs.cpSync(path.join(root, name), path.join(temporary, name), {
      recursive: true,
      filter: source => !['dist', '.client-build', 'node_modules', 'tests'].includes(path.basename(source)),
    });
  }
  fs.symlinkSync(path.join(root, 'node_modules'), path.join(temporary, 'node_modules'), 'junction');
  const build = () => spawnSync(process.execPath, ['tools/build-clients.mjs', 'framework'], {
    cwd: temporary, encoding: 'utf8',
  });
  const initial = build();
  assert.equal(initial.status, 0, initial.stderr);
  const asset = path.join(temporary, framework, 'dist/renderer/id.js');
  const previous = fs.readFileSync(asset, 'utf8');
  const verify = () => spawnSync(process.execPath, ['tools/build-clients.mjs', 'framework', '--verify'], {
    cwd: temporary, encoding: 'utf8',
  });
  assert.equal(verify().status, 0);
  for (const owner of [framework]) {
    fs.mkdirSync(path.join(temporary, owner, '__pycache__'), { recursive: true });
    fs.writeFileSync(path.join(temporary, owner, '__pycache__/runtime.pyc'), 'cache');
    fs.writeFileSync(path.join(temporary, owner, 'renderer/stray.pyc'), 'cache');
    fs.writeFileSync(path.join(temporary, owner, 'renderer/.editor.swp'), 'editor');
    for (const name of fs.readdirSync(path.join(temporary, owner, 'dist'), { recursive: true })) {
      if (!name.endsWith('.map')) continue;
      const mapPath = path.join(temporary, owner, 'dist', name);
      const map = JSON.parse(fs.readFileSync(mapPath, 'utf8'));
      for (const [index, source] of map.sources.entries()) {
        const actual = fs.readFileSync(path.resolve(path.dirname(mapPath), source), 'utf8');
        assert.equal(map.sourcesContent[index], actual, `portable source map for ${name}`);
      }
    }
  }
  assert.equal(verify().status, 0, 'Python caches and editor files do not invalidate runnable clients');
  for (const owner of [framework]) {
    const config = path.join(temporary, owner, 'tsconfig.build.json');
    const original = fs.readFileSync(config, 'utf8');
    fs.appendFileSync(config, '\n');
    assert.notEqual(verify().status, 0, 'build configuration changes require rebuilding');
    fs.writeFileSync(config, original);
    assert.equal(verify().status, 0);
  }
  for (const name of fs.readdirSync(path.join(temporary, 'tools/typescript'))) {
    const shared = path.join(temporary, 'tools/typescript', name);
    const original = fs.readFileSync(shared, 'utf8');
    fs.appendFileSync(shared, '\n');
    assert.notEqual(verify().status, 0, `${name} changes require rebuilding`);
    fs.writeFileSync(shared, original);
    assert.equal(verify().status, 0);
  }
  // An emit failure may leave partial compiler output, but never staging directories.
  const emitConfig = path.join(temporary, framework, 'tsconfig.build.json');
  const originalConfig = fs.readFileSync(emitConfig, 'utf8');
  const invalidConfig = JSON.parse(originalConfig);
  invalidConfig.references = [{ path: './missing-project' }];
  fs.writeFileSync(emitConfig, JSON.stringify(invalidConfig));
  assert.notEqual(build().status, 0);
  assert.equal(fs.existsSync(path.join(temporary, framework, '.client-build')), false);
  assert.equal(fs.readFileSync(asset, 'utf8'), previous);
  fs.writeFileSync(emitConfig, originalConfig);
  fs.appendFileSync(path.join(temporary, framework, 'renderer/id.ts'), '\n// changed input\n');
  for (const command of ['test', 'test:browser']) {
    const guarded = spawnSync(process.platform === 'win32' ? 'npm.cmd' : 'npm', ['run', command], {
      cwd: path.join(temporary, framework), encoding: 'utf8', shell: process.platform === 'win32',
    });
    assert.notEqual(guarded.status, 0);
    assert.match(guarded.stdout + guarded.stderr, /Run npm run build:clients/, `${command} must stop before running stale code`);
  }
  fs.appendFileSync(path.join(temporary, framework, 'renderer/index.ts'), '\n// changed input\n');
  assert.notEqual(verify().status, 0, 'authored input changes require rebuilding');

  for (const [owner, name, content, diagnostic] of [
    [framework, 'renderer/type-error.ts', 'export const count: number = "invalid";', /TS2322/],
    [framework, 'electron/type-error.cts', 'export const count: number = "invalid";', /TS2322/],
    [framework, 'renderer/node-global.ts', 'export const version = process.version;', /Cannot find name 'process'/],
  ]) {
    const invalid = path.join(temporary, owner, name);
    fs.writeFileSync(invalid, content + '\n');
    const failed = build();
    assert.notEqual(failed.status, 0);
    assert.match(failed.stderr, diagnostic);
    assert.equal(fs.readFileSync(asset, 'utf8'), previous);
    fs.unlinkSync(invalid);
  }
  const deleted = path.join(temporary, framework, 'dist/renderer/deleted.js');
  fs.writeFileSync(deleted, 'stale');
  assert.equal(build().status, 0);
  assert.equal(fs.existsSync(deleted), false);
  assert.equal(fs.existsSync(path.join(temporary, framework, 'dist/renderer/stray.pyc')), false);
  assert.equal(fs.existsSync(path.join(temporary, framework, 'dist/renderer/.editor.swp')), false);
  const untyped = path.join(temporary, framework, 'renderer/new-module.js');
  fs.writeFileSync(untyped, 'export const untyped = true;');
  const rejected = build();
  assert.notEqual(rejected.status, 0);
  assert.match(rejected.stderr, /Author new client code in TypeScript/);
});

test('the viewer builds from its own folder against a built framework', { timeout: 120_000 }, t => {
  const temporary = fs.mkdtempSync(path.join(os.tmpdir(), 'isaacsim-viewer-build-'));
  t.after(() => fs.rmSync(temporary, { recursive: true, force: true }));
  fs.cpSync(path.join(root, viewer), temporary, {
    recursive: true, filter: source => !['dist', 'node_modules'].includes(path.basename(source)),
  });
  // The examples runner generates this manifest from isaacsim.toml.
  fs.writeFileSync(path.join(temporary, 'package.json'), '{"type":"module"}');
  fs.symlinkSync(path.join(root, 'node_modules'), path.join(temporary, 'node_modules'), 'junction');
  const run = (...args) => spawnSync(process.execPath, ['build.mjs', ...args], { cwd: temporary, encoding: 'utf8' });
  const built = run();
  assert.equal(built.status, 0, built.stdout + built.stderr);
  assert.ok(fs.existsSync(path.join(temporary, 'dist/main.cjs')));
  fs.writeFileSync(path.join(temporary, 'type-error.cts'), 'export const count: number = "invalid";\n');
  const failed = run();
  assert.notEqual(failed.status, 0);
  assert.match(failed.stdout, /TS2322/);
});

test('test projects check emitted declarations and never emit test code', { timeout: 120_000 }, t => {
  const temporary = fs.mkdtempSync(path.join(os.tmpdir(), 'isaacsim-client-tests-'));
  t.after(() => fs.rmSync(temporary, { recursive: true, force: true }));
  for (const name of ['tools/typescript', 'package.json', framework, viewer]) {
    fs.cpSync(path.join(root, name), path.join(temporary, name), {
      recursive: true,
      filter: source => !['.client-build', 'node_modules'].includes(path.basename(source)),
    });
  }
  fs.symlinkSync(path.join(root, 'node_modules'), path.join(temporary, 'node_modules'), 'junction');
  for (const [owner, directory] of [[framework, 'tests'], [viewer, 'tests']]) {
    const check = () => spawnSync(process.execPath, [
      path.join(root, 'node_modules/typescript/bin/tsc'), '-p', path.join(owner, 'tsconfig.tests.json'),
    ], { cwd: temporary, encoding: 'utf8' });
    const initial = check();
    assert.equal(initial.status, 0, initial.stdout + initial.stderr);
    const probe = path.join(temporary, owner, directory, 'typecheck-probe.ts');
    const fixture = path.relative(path.dirname(probe),
      path.join(temporary, framework, 'tests/helpers/host-fixtures.ts')).split(path.sep).join('/');
    fs.writeFileSync(probe, `import { simulation } from './${fixture}';\nsimulation({ generation: 'invalid' });\n`);
    const failed = check();
    assert.notEqual(failed.status, 0);
    assert.match(failed.stdout, /typecheck-probe\.ts.*TS2322/);
    fs.unlinkSync(probe);
    assert.equal(fs.existsSync(probe.replace(/\.ts$/, '.js')), false);
    assert.equal(fs.existsSync(path.join(temporary, owner, '.client-build')), false);
    // Missing declarations must fail rather than silently resolving source files.
    const declarations = path.join(temporary, owner, owner === framework
      ? 'dist/renderer/commands.d.ts' : 'dist/main-manifest.d.cts');
    const originalDeclarations = fs.readFileSync(declarations);
    fs.unlinkSync(declarations);
    const missing = check();
    assert.notEqual(missing.status, 0);
    assert.match(missing.stdout, /Could not find a declaration file/);
    fs.writeFileSync(declarations, originalDeclarations);
  }
});

test('missing Electron reports the root library build for the current platform', () => {
  const filename = path.join(root, 'source/libraries/isaacsim/application_runtime/tools/runtime.cjs');
  for (const platform of ['linux', 'win32']) {
    const module = { exports: {} };
    runInNewContext(fs.readFileSync(filename, 'utf8'), {
      module,
      __dirname: path.dirname(filename),
      require: name => name === 'node:fs' ? { existsSync: () => false } : path,
      process: { platform, env: {} },
    });
    const build = platform === 'win32' ? '.\\build.bat' : './build.sh';
    assert.throws(module.exports.executable, {
      message: `Electron is unavailable. Run ${build} libraries -r to install the Pixi runtime.`,
    });
  }
});

test('Electron declarations match the Pixi runtime without an npm install-time binary download', () => {
  const read = name => JSON.parse(fs.readFileSync(path.join(root, name), 'utf8'));
  const client = read(`${framework}/package.json`);
  const runtime = read('source/libraries/isaacsim/application_runtime/package.json');
  const electron = read('node_modules/electron/package.json');
  assert.equal(client.devDependencies.electron, runtime.electronVersion);
  assert.equal(electron.version, runtime.electronVersion);
  for (const hook of ['preinstall', 'install', 'postinstall']) {
    assert.equal(electron.scripts?.[hook], undefined, `review Electron's ${hook} before upgrading`);
  }
  assert.ok(fs.existsSync(path.join(root, 'node_modules/electron', electron.types)));
});
