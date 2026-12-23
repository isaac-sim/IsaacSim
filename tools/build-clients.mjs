// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { createHash } from 'node:crypto';
import { spawnSync } from 'node:child_process';
import { build } from 'esbuild';

const root = fileURLToPath(new URL('../', import.meta.url));
const framework = path.join(root, 'source/libraries/isaacsim/application/client');
const [target = 'framework', ...flags] = process.argv.slice(2);
if (target !== 'framework' || flags.length > 1
    || flags.some(flag => !['--check', '--verify'].includes(flag))) {
  throw new Error('Usage: node tools/build-clients.mjs [framework] [--check|--verify]');
}
const owners = [framework];
// Keep verification and publication on the same authored input inventory. Python caches,
// editor files and generated output beside the Python client are not build inputs.
const assetExtensions = new Set(['.html', '.css', '.svg', '.png', '.jpg', '.jpeg', '.webp', '.ico', '.woff', '.woff2', '.ttf', '.json']);
function ignored(name) {
  return name.split(path.sep).some(part => part.startsWith('.') || ['dist', 'node_modules', 'tests', '__pycache__'].includes(part));
}
function asset(name) {
  return !ignored(name) && assetExtensions.has(path.extname(name));
}
function fingerprint(inventory = owners) {
  const files = ['package.json', 'package-lock.json', 'tools/build-clients.mjs',
    ...fs.readdirSync(path.join(root, 'tools/typescript')).filter(name => name.endsWith('.json'))
      .map(name => path.join('tools/typescript', name))];
  for (const owner of inventory) {
    for (const entry of fs.readdirSync(owner, { recursive: true })) {
      if (ignored(entry)) continue;
      const source = /\.(?:[cm]?ts|[cm]?js|jsx)$/.test(entry);
      const config = ['package.json', 'tsconfig.renderer.json', 'tsconfig.electron.json', 'tsconfig.build.json'].includes(entry);
      const resource = entry.startsWith('renderer' + path.sep) && asset(entry);
      const file = path.join(owner, entry);
      if ((source || config || resource) && fs.statSync(file).isFile()) files.push(path.relative(root, file));
    }
  }
  const hash = createHash('sha256');
  for (const file of files.sort()) hash.update(file).update(fs.readFileSync(path.join(root, file)));
  return hash.digest('hex');
}
function outputs(owner) {
  return Object.fromEntries(fs.readdirSync(path.join(owner, 'dist'), { recursive: true })
    .filter(name => name !== '.build-state.json' && fs.statSync(path.join(owner, 'dist', name)).isFile())
    .sort().map(name => [name, createHash('sha256').update(fs.readFileSync(path.join(owner, 'dist', name))).digest('hex')]));
}
if (flags.includes('--verify')) {
  try {
    const state = JSON.parse(fs.readFileSync(path.join(owners.at(-1), 'dist/.build-state.json'), 'utf8'));
    if (state.inputs !== fingerprint() || JSON.stringify(state.outputs) !== JSON.stringify(owners.map(outputs))) {
      throw new Error('Client sources or output changed');
    }
  } catch (error) {
    console.error(`${error.message}. Run npm run build:clients.`);
    process.exit(1);
  }
  process.exit(0);
}
// Use the pinned compiler CLI so tsconfig owns project references and emitted paths.
function tsc(...args) {
  const result = spawnSync(process.execPath, [path.join(root, 'node_modules/typescript/bin/tsc'), ...args], {
    cwd: root, encoding: 'utf8',
  });
  if (result.error) throw result.error;
  if (result.status !== 0) {
    process.stderr.write(result.stdout + result.stderr);
    throw new Error(`TypeScript compilation failed (exit ${result.status}).`);
  }
}
try {
  // Scan independently of tsc: with allowJs off, new JavaScript would otherwise be ignored.
  for (const owner of owners) {
    for (const entry of fs.readdirSync(owner, { recursive: true })) {
      if (entry.split(path.sep).some(part => ['dist', '.client-build', 'node_modules', 'tests'].includes(part))) continue;
      if (entry === 'eslint.config.js') continue;
      if (/\.(?:[cm]?js|jsx)$/.test(entry)) throw new Error(`Author new client code in TypeScript: ${path.relative(root, path.join(owner, entry))}`);
    }
  }
  const inputs = fingerprint();
  // Check browser and Electron environments separately, without publishing output.
  for (const owner of owners) {
    for (const kind of ['renderer', 'electron']) {
      tsc('--project', path.join(owner, `tsconfig.${kind}.json`), '--noEmit');
    }
  }
  if (!flags.includes('--check')) {
    // The separate renderer/Electron checks above are mandatory: --noCheck emission
    // uses combined Node/DOM types and cannot enforce either environment boundary.
    // Emit the already checked sources once, in dependency order. A sibling staging
    // directory keeps tsc's relative source maps valid when moved into dist.
    for (const owner of owners) fs.rmSync(path.join(owner, '.client-build'), { recursive: true, force: true });
    tsc('--build', path.join(owners.at(-1), 'tsconfig.build.json'), '--noCheck', '--force');
    for (const owner of owners) {
      for (const name of fs.readdirSync(path.join(owner, 'renderer'), { recursive: true })) {
        const source = path.join(owner, 'renderer', name);
        if (!fs.statSync(source).isFile() || !asset(name)) continue;
        const destination = path.join(owner, '.client-build/renderer', name);
        fs.mkdirSync(path.dirname(destination), { recursive: true });
        fs.copyFileSync(source, destination);
      }
      // Both browser ESM and explicit Electron .cjs entries retain their module kind.
      fs.writeFileSync(path.join(owner, '.client-build/package.json'), '{"type":"module"}\n');
    }
    // Sandboxed preloads cannot require sibling modules. Keep one typed bridge source
    // and package it into a single CommonJS script, leaving Electron's API external.
    await build({
      entryPoints: [path.join(framework, 'electron/preload.cts')],
      outfile: path.join(framework, '.client-build/electron/preload.cjs'),
      // Electron 44 embeds Node 24; Pixi's Node 26 only runs the build tools.
      bundle: true, platform: 'node', format: 'cjs', target: 'node24', external: ['electron'],
      sourcemap: true,
    });
    if (inputs !== fingerprint()) throw new Error('Client sources changed during compilation; rebuild.');
    for (const owner of owners) {
      fs.rmSync(path.join(owner, '.client-build/tsconfig.tsbuildinfo'));
      fs.rmSync(path.join(owner, 'dist'), { recursive: true, force: true });
      fs.renameSync(path.join(owner, '.client-build'), path.join(owner, 'dist'));
    }
    for (const [index, owner] of owners.entries()) {
      const inventory = owners.slice(0, index + 1);
      fs.writeFileSync(path.join(owner, 'dist/.build-state.json'),
        JSON.stringify({ inputs: fingerprint(inventory), outputs: inventory.map(outputs) }));
    }
  }
  console.log(`Client ${flags.includes('--check') ? 'typecheck' : 'build'} passed (${target}).`);
} finally {
  if (!flags.includes('--check')) {
    for (const owner of owners) fs.rmSync(path.join(owner, '.client-build'), { recursive: true, force: true });
  }
}
