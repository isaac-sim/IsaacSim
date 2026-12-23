// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import test from 'node:test';
import assert from 'node:assert/strict';
import { mount } from '../../dist/renderer/panes/stage.js';
import { simulation, treeNode } from '../helpers/host-fixtures.ts';

const flush = () => new Promise(resolve => setImmediate(resolve));

function fixture(path, readHierarchy) {
  class Element extends globalThis.EventTarget {
    innerHTML = '';
    value = '';
    scrollTop = 0;
    clientHeight = 400;
    selectedPaths = new Set();
    classList = { contains: () => false };
    querySelectorAll(selector) {
      if (selector === 'li.stage-spacer') return [{ style: {} }, { style: {} }];
      if (selector !== 'li[data-path]') return [];
      this.selectedPaths.clear();
      return [...this.innerHTML.matchAll(/<li\b[^>]*\bdata-path="([^"]+)"/g)].map(([, path]) => ({
        dataset: { path },
        classList: {
          toggle: (name, enabled) => {
            if (name !== 'selected') return;
            if (enabled) this.selectedPaths.add(path);
            else this.selectedPaths.delete(path);
          },
        },
      }));
    }
    closest(selector) {
      if (selector === 'button.eye' && this.eye) return { dataset: { eye: path } };
      return selector === 'li[data-path]' ? { dataset: { path } } : null;
    }
  }
  const list = new Element(), filter = new Element();
  const root = { getElementById: id => id === 'body-list' ? list : filter };
  const listeners = new Map();
  const selectionListeners = new Set();
  const values = { session: { session_id: path, role: 'constructor' }, sim: simulation() };
  let selected = [];
  const selection = {
    get: () => selected,
    active: () => selected.at(-1) ?? null,
    set(paths) {
      selected = [...paths];
      for (const listener of selectionListeners) listener(selected);
    },
    clear() { this.set([]); },
    toggle(target) { this.set([target]); },
    subscribe(listener) {
      selectionListeners.add(listener);
      listener(selected);
      return () => selectionListeners.delete(listener);
    },
  };
  const state = {
    get: key => values[key],
    set(key, value) {
      values[key] = value;
      for (const listener of [...(listeners.get(key) ?? [])]) listener(value);
    },
    subscribe(key, listener) {
      const group = listeners.get(key) ?? new Set();
      listeners.set(key, group);
      group.add(listener);
      listener(values[key]);
      return () => group.delete(listener);
    },
  };
  const reports = [];
  const errors = {
    fail: (...args) => reports.push(['fail', ...args]),
    report: (...args) => reports.push(['report', ...args]),
    clearError: (...args) => reports.push(['clear', ...args]),
  };
  const hierarchy = () => ({ root: treeNode('/', {
    children: [treeNode(path, { children: [] })],
  }) });
  const reads = [];
  const stage = {
    readHierarchy(root, depth, options) {
      reads.push(options);
      return readHierarchy ? readHierarchy(root, depth, options) : Promise.resolve(hierarchy());
    },
    setVisibility: async () => {},
  };
  return {
    root, list, filter, selection, reads, reports, hierarchy,
    services: { stage, state, selection, errors },
    subscriptions: () => [...listeners.values()].reduce((sum, group) => sum + group.size, 0) + selectionListeners.size,
  };
}

function deepHierarchy() {
  const selected = '/World/Branch/Nested/Deeper/Final/Selected';
  const deeper = treeNode('/World/Branch/Nested/Deeper', {
    has_children: true,
    children: [treeNode('/World/Branch/Nested/Deeper/Final', {
      has_children: true, children: [treeNode(selected)],
    })],
  });
  const branch = treeNode('/World/Branch', {
    has_children: true,
    children: [treeNode('/World/Branch/Nested', {
      has_children: true, children: [treeNode(deeper.path, { has_children: true, children: null })],
    })],
  });
  const root = treeNode('/', {
    has_children: true,
    children: [treeNode('/World', {
      has_children: true,
      children: [
        ...Array.from({ length: 40 }, (_, index) => treeNode(`/World/Extra${index}`)),
        treeNode(branch.path, { has_children: true, children: null }),
      ],
    })],
  });
  return { selected, root, branch, deeper };
}

test('stage panels keep providers and selections independent and dispose their own listeners', async () => {
  const left = fixture('/Left'), right = fixture('/Right');
  const disposeLeft = mount(left.root, left.services);
  const disposeRight = mount(right.root, right.services);
  try {
    await flush();
    assert.match(left.list.innerHTML, /data-path="\/Left"/);
    assert.doesNotMatch(left.list.innerHTML, /data-path="\/Right"/);
    assert.match(right.list.innerHTML, /data-path="\/Right"/);
    left.list.dispatchEvent(new globalThis.Event('click'));
    assert.deepEqual(left.selection.get(), ['/Left']);
    assert.deepEqual(right.selection.get(), []);
    right.list.dispatchEvent(new globalThis.Event('click'));
    assert.deepEqual(right.selection.get(), ['/Right']);

    disposeLeft();
    disposeLeft();
    assert.equal(left.subscriptions(), 0);
    assert.equal(right.subscriptions(), 3);
    assert.deepEqual(left.selection.get(), ['/Left'], 'disposal does not clear shared selection');
    assert.deepEqual(right.selection.get(), ['/Right']);
    assert.equal(left.reads[0].signal.aborted, true);
    assert.equal(right.reads[0].signal.aborted, false);
    left.selection.set(['/External']);
    left.list.dispatchEvent(new globalThis.Event('click'));
    assert.deepEqual(left.selection.get(), ['/External'], 'disposed DOM input is detached');
    const before = left.list.innerHTML;
    left.filter.value = 'missing';
    left.filter.dispatchEvent(new globalThis.Event('input'));
    assert.equal(left.list.innerHTML, before);
    right.selection.clear();
    right.list.dispatchEvent(new globalThis.Event('click'));
    assert.deepEqual(right.selection.get(), ['/Right'], 'the other panel remains interactive');
  } finally {
    disposeLeft();
    disposeRight();
  }
});

test('aborting a stage panel suppresses a late hierarchy response and preserves selection', async () => {
  let finish;
  const panel = fixture('/Late', () => new Promise(resolve => { finish = resolve; }));
  const lifetime = new AbortController();
  const dispose = mount(panel.root, { ...panel.services, signal: lifetime.signal });
  panel.selection.set(['/Selected']);
  lifetime.abort();
  const before = panel.list.innerHTML;
  assert.equal(panel.subscriptions(), 0);
  assert.equal(panel.reads[0].signal.aborted, true);
  finish(panel.hierarchy());
  await flush();
  assert.equal(panel.list.innerHTML, before);
  assert.deepEqual(panel.reports, []);
  assert.deepEqual(panel.selection.get(), ['/Selected']);
  dispose();
});

test('mounting another stage panel preserves the existing shared selection', async t => {
  const first = fixture('/Shared'), second = fixture('/Shared');
  const disposeFirst = mount(first.root, first.services);
  t.after(disposeFirst);
  await flush();
  first.selection.set(['/Shared']);
  const disposeSecond = mount(second.root, {
    ...second.services, state: first.services.state, selection: first.selection,
  });
  t.after(disposeSecond);
  assert.deepEqual(first.selection.get(), ['/Shared']);
  await flush();
  assert.deepEqual(first.selection.get(), ['/Shared']);
  assert.match(second.list.innerHTML, /data-path="\/Shared"/);
});

for (const simFirst of [false, true]) {
  test(`the first connection reveals deep preselection when simulation state arrives ${simFirst ? 'before' : 'after'} it`, async t => {
    const tree = deepHierarchy();
    const requested = [];
    let finishDeep;
    const panel = fixture(tree.selected, async root => {
      requested.push(root);
      if (root === null) return { root: tree.root };
      if (root === tree.branch.path) return { root: tree.branch };
      assert.equal(root, tree.deeper.path);
      return new Promise(resolve => { finishDeep = () => resolve({ root: tree.deeper }); });
    });
    panel.services.state.set('session', null);
    panel.services.state.set('sim', null);
    panel.selection.set([tree.selected]);
    t.after(mount(panel.root, panel.services));
    if (simFirst) panel.services.state.set('sim', simulation());
    await flush();
    assert.equal(panel.reads.length, 0, 'a disconnected panel must wait before loading');
    panel.services.state.set('session', { session_id: 'connected' });
    assert.deepEqual(panel.selection.get(), [tree.selected], 'connecting does not invalidate application preselection');
    if (!simFirst) panel.services.state.set('sim', simulation());
    await flush();
    assert.deepEqual(requested, [null, tree.branch.path, tree.deeper.path], 'reveal loads both lazy ancestors');
    assert.equal(panel.list.innerHTML.includes(`data-path="${tree.selected}"`), false);
    finishDeep();
    await flush();
    assert.deepEqual(panel.selection.get(), [tree.selected]);
    assert.ok(panel.list.innerHTML.includes(`data-path="${tree.selected}"`));
    assert.ok(panel.list.scrollTop > 0, 'reveal scrolls the deep prim into the rendered window');
    assert.deepEqual([...panel.list.selectedPaths], [tree.selected], 'the revealed row is highlighted');
  });
}

for (const reconnect of [false, true]) {
  test(`${reconnect ? 'reconnecting' : 'replacing a session'} reloads the available simulation without another poll`, async t => {
    const owners = [];
    const panel = fixture('/Scoped', async () => {
      const owner = panel.services.state.get('session').session_id;
      owners.push(owner);
      return { root: treeNode('/', { children: [treeNode(`/${owner}`)] }) };
    });
    panel.services.state.set('session', { session_id: 'Old' });
    t.after(mount(panel.root, panel.services));
    await flush();
    assert.match(panel.list.innerHTML, /data-path="\/Old"/);
    panel.selection.set(['/Old']);
    if (reconnect) {
      panel.services.state.set('session', null);
      assert.deepEqual(panel.selection.get(), []);
      assert.match(panel.list.innerHTML, /not connected/);
      panel.selection.set(['/New']);
      panel.services.state.set('sim', simulation({ generation: 1 }));
      await flush();
      assert.deepEqual(owners, ['Old'], 'simulation updates do not restart a disconnected panel');
    }
    panel.services.state.set('session', { session_id: 'New' });
    await flush();
    assert.deepEqual(owners, ['Old', 'New']);
    assert.match(panel.list.innerHTML, /data-path="\/New"/);
    assert.doesNotMatch(panel.list.innerHTML, /data-path="\/Old"/);
    assert.deepEqual(panel.selection.get(), reconnect ? ['/New'] : []);
    panel.services.state.set('session', { session_id: 'New' });
    await flush();
    assert.deepEqual(owners, ['Old', 'New'], 'repeated delivery of the same session retains its tree');
  });
}

for (const failed of [false, true]) {
  test(`session replacement aborts old tree reads and ignores their late ${failed ? 'failure' : 'success'}`, async t => {
    const pending = [];
    const panel = fixture('/Scoped', (_root, _depth, { signal }) => new Promise((resolve, reject) => {
      pending.push({ signal, resolve, reject });
    }));
    t.after(mount(panel.root, panel.services));
    assert.equal(pending.length, 1);
    panel.selection.set(['/Old']);
    panel.services.state.set('session', { session_id: 'New' });
    assert.equal(pending.length, 2, 'the replacement session must start its own load immediately');
    assert.equal(pending[0].signal.aborted, true);
    assert.equal(pending[1].signal.aborted, false);
    panel.selection.set(['/New']);
    pending[1].resolve({ root: treeNode('/', { children: [treeNode('/New')] }) });
    await flush();
    const before = panel.list.innerHTML;
    const reports = [...panel.reports];
    if (failed) pending[0].reject(new Error('old session failed'));
    else pending[0].resolve({ root: treeNode('/', { children: [treeNode('/Old')] }) });
    await flush();
    assert.match(before, /data-path="\/New"/);
    assert.equal(panel.list.innerHTML, before);
    assert.deepEqual(panel.reports, reports);
    assert.deepEqual(panel.selection.get(), ['/New']);
  });
}

test('optimistic visibility does not mutate a shared provider tree or another panel', async t => {
  const cached = { root: treeNode('/', { children: [treeNode('/Shared')] }) };
  const left = fixture('/Shared', async () => cached), right = fixture('/Shared', async () => cached);
  t.after(mount(left.root, left.services));
  t.after(mount(right.root, right.services));
  await flush();
  left.list.eye = true;
  left.list.dispatchEvent(new globalThis.Event('click'));
  await flush();
  assert.match(left.list.innerHTML, /hidden-prim/);
  assert.equal(cached.root.children[0].visible, true);
  assert.equal(cached.root.children[0].visibility, 'inherited');
  right.filter.dispatchEvent(new globalThis.Event('input'));
  assert.doesNotMatch(right.list.innerHTML, /hidden-prim/);
});

test('the eye title offers a click only when the prim can be hidden', async t => {
  const titles = async (overrides) => {
    const panel = fixture('/Prim', async () => ({ root: treeNode('/', { children: [treeNode('/Prim', overrides)] }) }));
    t.after(mount(panel.root, panel.services));
    await flush();
    return [...panel.list.innerHTML.matchAll(/data-eye="\/Prim"[^>]*\btitle="([^"]*)"/g)].map(([, title]) => title);
  };
  assert.deepEqual(await titles({}), ['Visible — click to hide']);
  assert.deepEqual(await titles({ visible: false }), ['Hidden — click to show']);
  assert.deepEqual(await titles({ can_hide: false }), ['Visible']);
  assert.deepEqual(await titles({ can_hide: false, visible: false }), ['Hidden']);
});

test('an initial hierarchy failure and retry preserve preselected paths', async t => {
  let now = 1000, attempts = 0;
  t.mock.method(Date, 'now', () => now);
  const panel = fixture('/Selected', () => ++attempts === 1
    ? Promise.reject(new Error('not observed yet'))
    : Promise.resolve(panel.hierarchy()));
  panel.selection.set(['/Selected']);
  const dispose = mount(panel.root, panel.services);
  t.after(dispose);
  await flush();
  assert.equal(attempts, 1);
  assert.deepEqual(panel.selection.get(), ['/Selected']);
  now += 500;
  panel.services.state.set('sim', simulation());
  await flush();
  assert.equal(attempts, 2);
  assert.deepEqual(panel.selection.get(), ['/Selected']);
  assert.match(panel.list.innerHTML, /data-path="\/Selected"/);
});

for (const retry of [false, true]) {
  test(`a preselected deep prim is revealed after ${retry ? 'a hierarchy retry' : 'the initial hierarchy load'}`, async t => {
    const tree = deepHierarchy();
    const requested = [];
    let now = 1000, rootReads = 0;
    let finishDeep;
    t.mock.method(Date, 'now', () => now);
    const panel = fixture(tree.selected, async root => {
      requested.push(root);
      if (root === null) {
        if (++rootReads === 1 && retry) throw new Error('not observed yet');
        return { root: tree.root };
      }
      if (root === tree.branch.path) return { root: tree.branch };
      assert.equal(root, tree.deeper.path);
      return new Promise(resolve => { finishDeep = () => resolve({ root: tree.deeper }); });
    });
    panel.selection.set([tree.selected]);
    t.after(mount(panel.root, panel.services));
    await flush();
    if (retry) {
      assert.deepEqual(requested, [null]);
      assert.deepEqual(panel.selection.get(), [tree.selected]);
      now += 500;
      panel.services.state.set('sim', simulation());
      await flush();
    }
    assert.deepEqual(requested, [...(retry ? [null] : []), null, tree.branch.path, tree.deeper.path]);
    // Rendering the first ancestor starts this read before the reveal loop requests it.
    finishDeep();
    await flush();
    assert.deepEqual(panel.selection.get(), [tree.selected], 'revealing must preserve the existing selection');
    assert.ok(panel.list.innerHTML.includes(`data-path="${tree.selected}"`));
    assert.ok(panel.list.scrollTop > 0, 'the selected row is scrolled into the virtualized window');
  });
}

for (const invalidation of ['dispose', 'generation']) {
  test(`a preselected deep reveal ignores a late ancestor response after ${invalidation}`, async t => {
    const tree = deepHierarchy();
    let finish;
    const panel = fixture(tree.selected, root => root === null
      ? Promise.resolve({ root: tree.root })
      : new Promise(resolve => { finish = resolve; }));
    panel.selection.set([tree.selected]);
    const dispose = mount(panel.root, panel.services);
    t.after(dispose);
    await flush();
    assert.equal(typeof finish, 'function', 'initial selection starts the lazy ancestor read');
    // With the selection kept, the new world starts its own read and reassigns `finish`; the late response
    // under test is the old world's.
    const lateFinish = finish;
    if (invalidation === 'dispose') dispose();
    else panel.services.state.set('sim', simulation({ generation: 1 }));
    await flush();
    const before = panel.list.innerHTML;
    const reports = [...panel.reports];
    lateFinish({ root: tree.branch });
    await flush();
    assert.equal(panel.list.innerHTML, before);
    assert.deepEqual(panel.reports, reports);
    // Stop of the same scene builds a new world with the same prims, so the selection stays.
    assert.deepEqual(panel.selection.get(), [tree.selected]);
  });
}

test('stage keeps the selection when Stop replaces the world of the same scene', async t => {
  const panel = fixture('/Selected');
  const dispose = mount(panel.root, panel.services);
  t.after(dispose);
  await flush();
  panel.selection.set(['/Selected']);
  panel.services.state.set('sim', simulation({ generation: 1, resetting: true }));
  assert.deepEqual(panel.selection.get(), ['/Selected'], 'mid-reset');
  panel.services.state.set('sim', simulation({ generation: 2 }));
  await flush();
  assert.deepEqual(panel.selection.get(), ['/Selected'], 'after the reset');
  assert.match(panel.list.innerHTML, /data-path="\/Selected"/, 'the tree is read again');
});

test('stage clears the selection when the same scene fails to reopen after Stop', async t => {
  const panel = fixture('/Selected');
  const dispose = mount(panel.root, panel.services);
  t.after(dispose);
  panel.services.state.set('sim', simulation({ generation: 1 }));
  await flush();
  panel.selection.set(['/Selected']);
  // Stop starts: the generation advances and the tree is dropped, but the selection stays.
  panel.services.state.set('sim', simulation({ generation: 2, resetting: true }));
  assert.deepEqual(panel.selection.get(), ['/Selected'], 'mid-reset');
  // The rebuild fails without advancing the generation again, while the pane holds no tree.
  panel.services.state.set('sim', simulation({
    generation: 2,
    scene: { ...simulation().scene, error: 'reopen failed' },
  }));
  await flush();
  assert.deepEqual(panel.selection.get(), []);
});

for (const invalidation of ['scene', 'disconnect', 'session']) {
  test(`stage still clears stale selection on ${invalidation} changes`, async t => {
    const panel = fixture('/Selected');
    const dispose = mount(panel.root, panel.services);
    t.after(dispose);
    await flush();
    panel.selection.set(['/Selected']);
    if (invalidation === 'scene') panel.services.state.set('sim', simulation({
      scene: { ...simulation().scene, path: '/replacement.usda' },
    }));
    else panel.services.state.set('session', invalidation === 'disconnect'
      ? null : { session_id: 'replacement', role: 'constructor' });
    assert.deepEqual(panel.selection.get(), []);
  });
}

for (const source of ['session', 'sim', 'selection']) {
  test(`synchronous abort during the initial ${source} subscription releases all stage resources`, async t => {
    const panel = fixture('/Abort');
    const lifetime = new AbortController();
    if (source === 'selection') {
      const subscribe = panel.selection.subscribe.bind(panel.selection);
      panel.selection.subscribe = listener => {
        const unsubscribe = subscribe(listener);
        lifetime.abort();
        return unsubscribe;
      };
    } else {
      const subscribe = panel.services.state.subscribe.bind(panel.services.state);
      panel.services.state.subscribe = (key, listener) => {
        const unsubscribe = subscribe(key, listener);
        if (key === source) lifetime.abort();
        return unsubscribe;
      };
    }
    const dispose = mount(panel.root, { ...panel.services, signal: lifetime.signal });
    t.after(dispose);
    assert.equal(panel.subscriptions(), 0);
    assert.ok(panel.reads.every(({ signal }) => signal.aborted));
    const before = panel.list.innerHTML;
    panel.selection.set(['/Retained']);
    panel.list.dispatchEvent(new globalThis.Event('click'));
    await flush();
    assert.deepEqual(panel.selection.get(), ['/Retained']);
    assert.equal(panel.list.innerHTML, before);
    assert.deepEqual(panel.reports, []);
  });
}

test('a failing stage subscription releases previously installed subscriptions and DOM listeners', () => {
  const panel = fixture('/Failed');
  const subscribe = panel.services.state.subscribe.bind(panel.services.state);
  panel.services.state.subscribe = (key, listener) => {
    if (key === 'sim') throw new Error('subscription failed');
    return subscribe(key, listener);
  };
  assert.throws(() => mount(panel.root, panel.services), /subscription failed/);
  assert.equal(panel.subscriptions(), 0);
  panel.selection.set(['/Retained']);
  panel.list.dispatchEvent(new globalThis.Event('click'));
  assert.deepEqual(panel.selection.get(), ['/Retained']);
  assert.equal(panel.reads.length, 0);
});

for (const key of ['session', 'sim']) {
  test(`stage ignores a captured ${key} callback after an earlier subscriber disposes it`, async () => {
    const panel = fixture('/Shared');
    let dispose;
    const stopObserver = panel.services.state.subscribe(key, () => dispose?.());
    dispose = mount(panel.root, panel.services);
    try {
      await flush();
      panel.selection.set(['/Shared']);
      const before = panel.list.innerHTML;
      const readCount = panel.reads.length;
      panel.services.state.set(key, key === 'session' ? null : simulation({ generation: 1 }));
      await flush();
      assert.equal(panel.subscriptions(), 1, 'only the external disposing observer remains');
      assert.deepEqual(panel.selection.get(), ['/Shared'], 'a captured callback must not clear selection');
      assert.equal(panel.reads.length, readCount);
      assert.equal(panel.list.innerHTML, before);
    } finally {
      dispose();
      stopObserver();
    }
  });
}

test('a pre-aborted stage panel does not mount, subscribe, or read', () => {
  const panel = fixture('/Unused');
  const lifetime = new AbortController();
  lifetime.abort();
  const dispose = mount({ getElementById() { assert.fail('aborted panel touched its DOM'); } }, {
    ...panel.services, signal: lifetime.signal,
  });
  assert.equal(panel.subscriptions(), 0);
  assert.equal(panel.reads.length, 0);
  dispose();
});

test('disposing a stage panel cancels a scheduled scroll paint', async t => {
  let callback;
  const cancelled = [];
  const originals = {
    requestAnimationFrame: globalThis.requestAnimationFrame,
    cancelAnimationFrame: globalThis.cancelAnimationFrame,
  };
  t.after(() => {
    for (const [name, original] of Object.entries(originals)) {
      if (original === undefined) delete globalThis[name];
      else globalThis[name] = original;
    }
  });
  globalThis.requestAnimationFrame = fn => { callback = fn; return 1; };
  globalThis.cancelAnimationFrame = id => cancelled.push(id);
  const panel = fixture('/Paint');
  const dispose = mount(panel.root, panel.services);
  t.after(dispose);
  await flush();
  panel.list.dispatchEvent(new globalThis.Event('scroll'));
  dispose();
  assert.deepEqual(cancelled, [1]);
  const before = panel.list.innerHTML;
  callback();
  assert.equal(panel.list.innerHTML, before);
});
