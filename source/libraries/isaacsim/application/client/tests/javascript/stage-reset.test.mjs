// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import { capabilities, connection, simulation, simulations } from '../helpers/host-fixtures.ts';

import { test } from 'node:test';
import assert from 'node:assert/strict';
import * as api from '../../dist/renderer/api.js';
import * as state from '../../dist/renderer/state.js';
import * as selection from '../../dist/renderer/selection.js';
import { mount } from '../../dist/renderer/panes/stage.js';

const flush = () => new Promise(resolve => setImmediate(resolve));

test('the mounted hierarchy follows Stop generations and discards reads from the old world', async t => {
  const list = {
    innerHTML: '', scrollTop: 0, clientHeight: 400,
    addEventListener() {},
    querySelectorAll(selector) {
      return selector === 'li.stage-spacer' ? [{ style: {} }, { style: {} }] : [];
    },
  };
  const root = { getElementById: id => id === 'body-list' ? list : { addEventListener() {} } };
  let generation = 1;
  let resetting = false;
  let heldRead = null;
  const pending = new Map();
  const reads = [];
  api.configure('http://host.test');
  t.after(() => api.configure(null));
  t.mock.method(globalThis, 'fetch', async (url, options) => {
    let body;
    const path = new URL(url).pathname;
    if (path === '/connect') body = connection();
    else if (path === '/state') body = simulation({
      generation, resetting, scene: { path: '/scene.usda', loading: resetting, error: null },
    });
    else if (path === '/simulations') body = simulations(`world-${generation}`);
    else if (path === '/capabilities') body = capabilities();
    else if (url.endsWith(':read')) {
      const world = Number(url.match(/world-(\d+)/)[1]);
      const paths = JSON.parse(options.body).read.filter.predicates[0].values.packed_string.values;
      reads.push(world);
      body = { read_watermark_ns: 10, result_sets: [{ simulation_time_ns: 10,
        attributes: ['usd-path', 'usd-children', 'usd-prim-type'], columns: [
          { packed_string: { values: paths } },
          { packed_string_array: { values: paths.map(path => path === '/' ? [`/World${world}`] : []) } },
          { packed_string: { values: paths.map(() => 'Xform') } },
        ] }] };
      if (heldRead === world) {
        heldRead = null;
        await new Promise(resolve => pending.set(world, resolve));
      }
    } else throw new Error(`Unexpected route ${url}`);
    return new Response(JSON.stringify(body));
  });
  state.set('session', (await api.connect()).session);
  const poll = async () => { state.set('sim', await api.state()); await flush(); };
  t.after(mount(root, { stage: api.stage, state, selection, errors: state }));
  await poll();
  assert.match(list.innerHTML, /data-path="\/World1"/);

  // Stop can finish between state polls; the filename alone does not identify a world.
  generation = 2;
  await poll();
  assert.match(list.innerHTML, /data-path="\/World2"/);
  assert.doesNotMatch(list.innerHTML, /data-path="\/World1"/);

  // Stop again while a hierarchy request is still pending from the preceding reset.
  generation = heldRead = 3;
  await poll();
  assert(pending.has(3));
  resetting = true;
  await poll();
  generation = heldRead = 4;
  resetting = false;
  await poll();
  assert(pending.has(4), 'the old loading flag must not prevent reading the new world');

  // A late old response cannot populate the pane or clear the new request's guards.
  pending.get(3)();
  await flush();
  assert.doesNotMatch(list.innerHTML, /data-path="\/World3"/);
  const before = reads.length;
  await poll();
  assert.equal(reads.length, before, 'a poll must not duplicate the pending new read');
  pending.get(4)();
  await flush();
  assert.match(list.innerHTML, /data-path="\/World4"/);
  assert.equal(state.get('error'), null);
});
