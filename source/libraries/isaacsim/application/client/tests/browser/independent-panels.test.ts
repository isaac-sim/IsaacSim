// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

import test from 'node:test';
import assert from 'node:assert/strict';
import { createServer } from 'node:http';
import { readFile } from 'node:fs/promises';
import { chromium } from 'playwright';
import { attribute, capabilities, primMetadata, simulation, treeNode } from '../helpers/host-fixtures.ts';

type ContextName = 'left' | 'right';
interface ContextSnapshot {
  selected: string[];
  reads: { hierarchy: number; properties: number; live: number };
  writes: { paths: string[]; name: string; operation: unknown; generation: number }[];
  visibility: { path: string; value: string }[];
  errors: string[];
  subscribers: number;
  pending: number;
  allReadsAborted: boolean;
}
declare global {
  interface Window {
    panelHostStyles: Record<string, Record<string, string>>;
    independentPanels: {
      snapshot(name: ContextName): ContextSnapshot;
      select(name: ContextName, paths: string[]): void;
      pause(name: ContextName): void;
      beginPending(name: ContextName): void;
      dispose(name: ContextName): void;
      release(name: ContextName): void;
      notifyDisposed(name: ContextName): void;
      checkLifetime(): {
        reads: number;
        allReadsAborted: boolean;
        ownedElements: number;
        throwResults: { message: string; ownedElements: number }[];
      };
    };
  }
}

const renderer = new URL('../../dist/renderer/', import.meta.url);
const hostStyleProbe = `() => Object.fromEntries([
  ['body', ['display', 'height', 'margin', 'font', 'color', 'backgroundColor', 'colorScheme', 'boxSizing']],
  ['#host-ui', ['display', 'gridTemplateColumns', 'gridTemplateRows']],
  ['#host-ui h2', ['margin', 'font', 'color', 'textTransform']],
  ['#host-ui ul', ['margin', 'padding', 'listStyleType']],
  ['#host-ui li', ['padding', 'font', 'color', 'backgroundColor', 'boxShadow']],
  ['#host-ui button', ['display', 'padding', 'font', 'color', 'backgroundColor', 'border', 'boxSizing']],
  ['#host-ui select', ['appearance', 'colorScheme', 'font']],
  ['#host-ui .grid', ['display', 'padding', 'font', 'color', 'backgroundColor']],
].map(([selector, names]) => {
  const style = getComputedStyle(document.querySelector(selector));
  return [selector, Object.fromEntries(names.map(name => [name, style[name]]))];
}))`;
const tree = treeNode('/', {
  has_children: true,
  children: [
    treeNode('/First'),
    treeNode('/Second'),
    ...Array.from({ length: 40 }, (_, index) => treeNode(`/Extra${String(index).padStart(2, '0')}`)),
  ],
});
const fixture = `
import { mountStagePanel, mountPropertyPanel } from '@isaacsim/application/panels';

function context(name, initialValue) {
  const root = document.getElementById(name);
  const values = {
    session: { session_id: name, role: 'constructor' },
    capabilities: ${JSON.stringify(capabilities())},
    sim: ${JSON.stringify(simulation())},
  };
  const listeners = new Map();
  const selectedListeners = new Set();
  let selected = [];
  let value = initialValue;
  let hold = false;
  const pending = [];
  const signals = [];
  const reads = { hierarchy: 0, properties: 0, live: 0 };
  const writes = [], visibility = [], errors = [];
  const state = {
    get: key => values[key],
    subscribe(key, listener) {
      if (!listeners.has(key)) listeners.set(key, new Set());
      listeners.get(key).add(listener);
      listener(values[key]);
      return () => listeners.get(key).delete(listener);
    },
    set(key, value) {
      values[key] = value;
      for (const listener of [...(listeners.get(key) || [])]) listener(value);
    },
  };
  const selection = {
    get: () => selected,
    active: () => selected.at(-1) ?? null,
    set(paths) {
      const next = [...new Set(paths)];
      if (JSON.stringify(next) === JSON.stringify(selected)) return;
      selected = next;
      for (const listener of [...selectedListeners]) listener(selected);
    },
    toggle(path, additive = false) {
      selection.set(additive
        ? selected.includes(path) ? selected.filter(item => item !== path) : [...selected, path]
        : selected.length === 1 && selected[0] === path ? [] : [path]);
    },
    clear: () => selection.set([]),
    subscribe(listener) {
      selectedListeners.add(listener);
      listener(selected);
      return () => selectedListeners.delete(listener);
    },
  };
  function read(kind, result, options) {
    reads[kind]++;
    if (options?.signal) signals.push(options.signal);
    // Deliberately complete despite cancellation: a disposed panel must also reject stale results.
    return hold ? new Promise(resolve => pending.push(() => resolve(result))) : Promise.resolve(result);
  }
  const services = {
    state, selection,
    errors: {
      fail: (source, error) => errors.push(source + ': ' + String(error)),
      report: (source, message) => errors.push(source + ': ' + message),
      clearError() {},
    },
    stage: {
      readHierarchy(root, depth, options) {
        return read('hierarchy', { root: structuredClone(${JSON.stringify(tree)}) }, options);
      },
      async setVisibility(path, value) { visibility.push({ path, value }); },
    },
    properties: {
      isConnected: () => true,
      inspect(paths, options) {
        return read('properties', {
          ...${JSON.stringify(primMetadata())},
          paths: [...paths],
          attributes: [{ ...${JSON.stringify(attribute())}, value }],
        }, options);
      },
      inspectLive(paths, names, generation, refresh, options) {
        return read('live', {
          state: 'ready', generation, time_ns: String(reads.live + 1),
          objects: Object.fromEntries(paths.map(path => [path, {
            pose: null, transform: null, values: { gain: value },
          }])),
        }, options);
      },
      async write(paths, name, operation, generation) {
        writes.push({ paths: [...paths], name, operation, generation });
        value = operation.value;
      },
    },
  };
  const cleanStage = mountStagePanel(root.querySelector('.stage-slot'), services);
  const cleanProperties = mountPropertyPanel(root.querySelector('.property-slot'), services);
  let retiredTree;
  return {
    selection,
    snapshot: () => ({
      selected: [...selected], reads: { ...reads }, writes: structuredClone(writes),
      visibility: structuredClone(visibility), errors: [...errors], pending: pending.length,
      subscribers: [...listeners.values()].reduce((total, set) => total + set.size, selectedListeners.size),
      allReadsAborted: signals.length > 0 && signals.every(signal => signal.aborted),
    }),
    pause: () => state.set('sim', { ...values.sim, run_state: 'paused' }),
    beginPending() {
      hold = true;
      retiredTree = root.querySelector('.stage-tree');
      state.set('sim', { ...values.sim, generation: values.sim.generation + 1 });
      selection.set(['/Second']);
    },
    dispose() { cleanStage(); cleanProperties(); },
    release() { hold = false; for (const resolve of pending.splice(0)) resolve(); },
    notifyDisposed() {
      selection.set(['/First']);
      state.set('sim', { ...values.sim, generation: values.sim.generation + 1 });
      // A retained element must no longer route input after cleanup, even if it remains attached.
      retiredTree.dispatchEvent(new MouseEvent('click', { bubbles: true }));
    },
    checkLifetime() {
      const container = document.createElement('div');
      document.body.append(container);
      const lifetime = new AbortController();
      hold = true;
      const start = signals.length;
      const cleanups = [
        mountStagePanel(container, { ...services, signal: lifetime.signal }),
        mountPropertyPanel(container, { ...services, signal: lifetime.signal }),
      ];
      const activeSignals = signals.slice(start);
      lifetime.abort();
      for (const cleanup of cleanups) { cleanup(); cleanup(); }
      const ownedElements = container.children.length;
      const throwResults = [mountStagePanel, mountPropertyPanel].map(mount => {
        let message = '';
        try {
          mount(container, {
            ...services,
            state: { ...state, subscribe() { throw new Error('subscription refused'); } },
          });
        } catch (error) { message = error.message; }
        return { message, ownedElements: container.children.length };
      });
      hold = false;
      for (const resolve of pending.splice(0)) resolve();
      container.remove();
      return {
        reads: activeSignals.length,
        allReadsAborted: activeSignals.every(signal => signal.aborted),
        ownedElements, throwResults,
      };
    },
  };
}
const contexts = { left: context('left', 1), right: context('right', 2) };
window.independentPanels = {
  snapshot: name => contexts[name].snapshot(),
  select: (name, paths) => contexts[name].selection.set(paths),
  pause: name => contexts[name].pause(),
  beginPending: name => contexts[name].beginPending(),
  dispose: name => contexts[name].dispose(),
  release: name => contexts[name].release(),
  notifyDisposed: name => contexts[name].notifyDisposed(),
  checkLifetime: () => contexts.right.checkLifetime(),
};
`;

test('stage and property panels isolate providers, selection, and disposal', { timeout: 30_000 }, async (t) => {
  const failures: string[] = [];
  const server = createServer(async (request, response) => {
    const pathname = new URL(request.url ?? '/', 'http://fixture.test').pathname;
    try {
      if (pathname === '/') {
        response.setHeader('content-type', 'text/html');
        response.end(`<!doctype html><link rel="icon" href="data:,">
          <style>
            body { display: flex; height: 800px; overflow: auto; margin: 18px; font: 17px/1.3 serif; color: #17212b; background: #f6f7f8; }
            #host-ui { position: absolute; top: 850px; }
            .context { width: 480px; padding: 12px; }
            .stage-slot { height: 240px; }
            .property-slot { height: 500px; }
          </style>
          <main id="host-ui"><h2>Embedding application</h2><ul><li class="selected">Host item</li></ul>
            <button>Host action</button><select><option>Host choice</option></select>
            <div class="grid attr hint muted">Host content</div></main>
          <section id="left" class="context"><div class="stage-slot"></div><div class="property-slot"></div></section>
          <section id="right" class="context"><div class="stage-slot"></div><div class="property-slot"></div></section>
          <script>window.panelHostStyles = (${hostStyleProbe})();</script>
          <link rel="stylesheet" href="/panels.css">
          <script type="importmap">{"imports":{"@isaacsim/application/panels":"/panels.js"}}</script>
          <script type="module" src="/fixture.js"></script>`);
        return;
      }
      if (pathname === '/fixture.js') {
        response.setHeader('content-type', 'text/javascript');
        response.end(fixture);
        return;
      }
      const name = pathname.slice(1);
      if (name.includes('..') || !/\.(?:js|css)$/.test(name)) throw new Error(`Unexpected request: ${pathname}`);
      response.setHeader('content-type', name.endsWith('.css') ? 'text/css' : 'text/javascript');
      response.end(await readFile(new URL(name, renderer)));
    } catch (error) {
      failures.push(String(error));
      response.writeHead(500).end();
    }
  });
  await new Promise<void>((resolve) => server.listen(0, '127.0.0.1', resolve));
  t.after(() => new Promise<void>((resolve, reject) => server.close((error) => (error ? reject(error) : resolve()))));
  const browser = await chromium.launch({ headless: true });
  t.after(() => browser.close());
  const page = await browser.newPage({ viewport: { width: 1200, height: 900 } });
  page.setDefaultTimeout(5000);
  page.on('pageerror', (error) => failures.push(error.message));
  const address = server.address();
  assert.ok(address && typeof address !== 'string');
  await page.goto(`http://127.0.0.1:${address.port}`);
  const snapshot = (name: ContextName) => page.evaluate((name) => window.independentPanels.snapshot(name), name);
  const first = (name: ContextName) => page.locator(`#${name} li[data-path="/First"] .prim-name`);
  const gain = (name: ContextName) => page.locator(`#${name} [data-edit-name="gain"] .attr-inline`);
  await first('left').waitFor();
  await first('right').waitFor();
  assert.deepEqual(
    await page.evaluate(`(${hostStyleProbe})()`),
    await page.evaluate(() => window.panelHostStyles),
    'panel styles leave the embedding page and its controls unchanged',
  );
  assert.equal(
    await page.locator('#left li[data-path="/First"]').evaluate((element) => element.getBoundingClientRect().height),
    28,
    'stage row geometry agrees with virtualized scrolling',
  );

  for (const name of ['left', 'right']) {
    for (const kind of ['stage', 'property']) {
      const slot = await page.locator(`#${name} .${kind}-slot`).boundingBox();
      const panel = await page.locator(`#${name} .${kind}-panel`).boundingBox();
      assert.ok(slot && panel);
      assert.ok(panel.height > 0 && panel.width > 0, `${name} ${kind} panel has usable space`);
      assert.ok(
        panel.y >= slot.y && panel.y + panel.height <= slot.y + slot.height + 1,
        `${name} ${kind} panel fits its allocated height`,
      );
      assert.ok(
        panel.x >= slot.x && panel.x + panel.width <= slot.x + slot.width + 1,
        `${name} ${kind} panel fits its allocated width`,
      );
      const content = await page
        .locator(`#${name} .${kind === 'stage' ? 'stage-tree' : 'property-body'}`)
        .boundingBox();
      assert.ok(content && content.height > 0);
      assert.ok(
        content.y + content.height <= slot.y + slot.height + 1,
        `${name} ${kind} content stays inside its slot`,
      );
    }
  }
  const list = page.locator('#left .stage-tree');
  assert.ok(
    await list.evaluate((element) => element.scrollHeight > element.clientHeight),
    'the standalone stage list scrolls inside its slot',
  );
  await list.evaluate((element) => {
    element.scrollTop = element.scrollHeight;
  });
  await page.locator('#left li[data-path="/Extra39"]').waitFor();
  assert.equal(await first('left').count(), 0, 'scrolling changes the virtualized row window');
  await list.evaluate((element) => {
    element.scrollTop = 0;
  });
  await first('left').waitFor();

  await first('left').click();
  await gain('left').waitFor();
  assert.deepEqual((await snapshot('left')).selected, ['/First']);
  assert.deepEqual((await snapshot('right')).selected, []);
  assert.equal((await snapshot('right')).reads.properties, 0);
  await first('right').click();
  await gain('right').waitFor();
  assert.equal(await gain('left').innerText(), '1');
  assert.equal(await gain('right').innerText(), '2');

  await gain('left').dblclick();
  await page.locator('#left input.attr-typing').fill('11');
  await page.locator('#left input.attr-typing').press('Enter');
  await page.waitForFunction(() => window.independentPanels.snapshot('left').writes.length === 1);
  assert.deepEqual((await snapshot('left')).writes, [
    { paths: ['/First'], name: 'gain', operation: { kind: 'set_component', component: 0, value: 11 }, generation: 0 },
  ]);
  assert.deepEqual((await snapshot('right')).writes, []);
  assert.equal(await gain('right').innerText(), '2');
  await page.locator('#right button[data-eye="/First"]').click();
  assert.deepEqual((await snapshot('right')).visibility, [{ path: '/First', value: 'invisible' }]);
  assert.deepEqual((await snapshot('left')).visibility, []);

  await page.evaluate(() => {
    window.independentPanels.pause('left');
    window.independentPanels.pause('right');
  });
  await page.waitForFunction(() =>
    ['left', 'right'].every((name) => window.independentPanels.snapshot(name as ContextName).reads.live > 0),
  );
  await page.evaluate(() => window.independentPanels.beginPending('left'));
  await page.waitForFunction(() => window.independentPanels.snapshot('left').pending >= 2);
  await page.evaluate(() => window.independentPanels.dispose('left'));
  const closed = await snapshot('left');
  const closedHtml = await page.locator('#left').innerHTML();
  assert.equal(closed.subscribers, 0);
  assert.equal(closed.allReadsAborted, true);
  const running = await snapshot('right');
  await page.evaluate(() => {
    window.independentPanels.release('left');
    window.independentPanels.notifyDisposed('left');
  });
  await page.waitForFunction(
    (previous) => window.independentPanels.snapshot('right').reads.live >= previous + 2,
    running.reads.live,
  );
  const disposed = await snapshot('left');
  assert.deepEqual(disposed.reads, closed.reads, 'disposal stops reads and state-triggered work');
  assert.deepEqual(disposed.selected, ['/First'], 'disposed tree listeners cannot clear the scoped selection');
  assert.deepEqual(disposed.writes, closed.writes);
  assert.deepEqual(disposed.errors, []);
  assert.equal(
    await page.locator('#left').innerHTML(),
    closedHtml,
    'late read completions cannot repaint disposed panels',
  );

  await page.locator('#right li[data-path="/Second"] .prim-name').click();
  await page.waitForFunction(() => window.independentPanels.snapshot('right').selected[0] === '/Second');
  await gain('right').dblclick();
  await page.locator('#right input.attr-typing').fill('22');
  await page.locator('#right input.attr-typing').press('Enter');
  await page.waitForFunction(() => window.independentPanels.snapshot('right').writes.length === 1);
  assert.deepEqual((await snapshot('right')).writes[0]?.paths, ['/Second']);
  assert.deepEqual((await snapshot('right')).errors, []);
  const lifetime = await page.evaluate(() => window.independentPanels.checkLifetime());
  assert.ok(lifetime.reads >= 2, 'both public mounts start cancellable reads');
  assert.equal(lifetime.allReadsAborted, true);
  assert.equal(lifetime.ownedElements, 0, 'external abort removes the owned panel elements');
  assert.deepEqual(lifetime.throwResults, [
    { message: 'subscription refused', ownedElements: 0 },
    { message: 'subscription refused', ownedElements: 0 },
  ]);
  assert.deepEqual(failures, []);
});
