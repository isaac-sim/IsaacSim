// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

import test from 'node:test';
import assert from 'node:assert/strict';
import { createServer } from 'node:http';
import { readFile } from 'node:fs/promises';
import { chromium } from 'playwright';
import { connection, simulation, simulations } from '../helpers/host-fixtures.ts';
import type * as State from '../../dist/renderer/state.js';

const renderer = new URL('../../dist/renderer/', import.meta.url);

test('toolbar playback uses control routes and restores the toggle on rejection', { timeout: 30_000 }, async (t) => {
  let runState: 'playing' | 'paused' | 'stopped' = 'stopped';
  let rejectResume = false;
  const mutations: string[] = [];
  const connected = connection({ capabilities: { verbs: ['play', 'pause', 'step', 'stop'] } });
  const server = createServer(async (request, response) => {
    const url = new URL(request.url ?? '/', 'http://fixture.test');
    const json = (value: unknown) => {
      response.setHeader('content-type', 'application/json');
      response.end(JSON.stringify(value));
    };
    try {
      if (url.pathname === '/connect') return json(connected);
      if (url.pathname === '/simulations') return json(simulations());
      if (url.pathname === '/state') return json(simulation({ run_state: runState }));
      if (request.method === 'POST') {
        assert.equal(url.searchParams.get('session'), 'test');
        let raw = '';
        for await (const chunk of request) raw += String(chunk);
        const body = JSON.parse(raw) as Record<string, unknown>;
        const operation = url.pathname.split(':').at(-1);
        assert.ok(['resume', 'pause', 'step', 'stop'].includes(operation ?? ''));
        assert.deepEqual(body, {});
        mutations.push(url.pathname);
        if (url.pathname.endsWith(':resume') && rejectResume) {
          response.statusCode = 403;
          return json({ code: 'PERMISSION_DENIED', message: 'Playback is forbidden' });
        }
        runState = operation === 'stop' ? 'stopped' : operation === 'resume' ? 'playing' : 'paused';
        response.writeHead(operation === 'step' || operation === 'stop' ? 202 : 204).end();
        return;
      }
      if (url.pathname === '/') {
        response.setHeader('content-type', 'text/html');
        response.end(`<!doctype html><link rel="stylesheet" href="/style.css"><div id="toolbar"></div>
          <script type="module">
          import * as api from '/api.js';
          import * as state from '/state.js';
          import { mount } from '/panes/toolbar.js';
          api.configure(location.origin);
          const connected = await api.connect();
          state.set('capabilities', connected.capabilities);
          state.set('sim', await api.state());
          state.set('host', {status: 'ready', detail: ''});
          mount(document.querySelector('#toolbar'));
          setInterval(async () => state.set('sim', await api.state()), 100);
          </script>`);
        return;
      }
      const name = url.pathname.slice(1);
      if (name.includes('..')) return void response.writeHead(403).end();
      response.setHeader('content-type', name.endsWith('.css') ? 'text/css' : 'text/javascript');
      response.end(await readFile(new URL(name, renderer)));
    } catch {
      response.writeHead(500).end();
    }
  });
  await new Promise<void>((resolve) => server.listen(0, '127.0.0.1', resolve));
  t.after(() => new Promise<void>((resolve, reject) => server.close((error) => (error ? reject(error) : resolve()))));
  const browser = await chromium.launch({ headless: true });
  t.after(() => browser.close());
  const page = await browser.newPage();
  page.setDefaultTimeout(5000);
  const errors: string[] = [];
  page.on('pageerror', (error) => errors.push(error.message));
  const address = server.address();
  assert.ok(address && typeof address !== 'string');
  await page.goto(`http://127.0.0.1:${address.port}`);
  const toggle = page.locator('#playpause');
  for (const action of ['resume', 'pause']) {
    const response = page.waitForResponse((result) => new URL(result.url()).pathname.endsWith(':' + action));
    await toggle.click();
    assert.equal((await response).status(), 204);
    await page.waitForFunction(() => !document.querySelector('#playpause')?.classList.contains('is-pending'));
    assert.equal(await toggle.getAttribute('title'), action === 'resume' ? 'Pause (Space)' : 'Play (Space)');
  }
  for (const verb of ['step', 'stop']) {
    const response = page.waitForResponse((result) => new URL(result.url()).pathname.endsWith(':' + verb));
    await page.locator('#' + verb).click();
    assert.equal((await response).status(), 202);
  }
  rejectResume = true;
  const rejected = page.waitForResponse((result) => new URL(result.url()).pathname.endsWith(':resume'));
  await toggle.click();
  assert.equal((await rejected).status(), 403);
  await page.waitForFunction(() => document.querySelector('#playpause')?.getAttribute('title') === 'Play (Space)');
  assert.match(
    await page.evaluate(async () => ((await import('/' + 'state.js')) as typeof State).get('error')?.message ?? ''),
    /PERMISSION_DENIED/,
  );
  assert.deepEqual(mutations, [
    '/simulations/test-world:resume',
    '/simulations/test-world:pause',
    '/simulations/test-world:step',
    '/simulations/test-world:stop',
    '/simulations/test-world:resume',
  ]);
  assert.deepEqual(errors, []);
});
