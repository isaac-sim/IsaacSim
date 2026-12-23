// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

import assert from 'node:assert/strict';
import {test} from 'node:test';
import {fragmentId, normalizeBase, normalizePath, pageUrl, routeForUrl, screenshotCategory} from '../browser_routes.mjs';

test('base URLs keep one trailing slash and drop query and hash', () => {
  assert.equal(normalizeBase('http://localhost:3005').href, 'http://localhost:3005/');
  assert.equal(normalizeBase('https://host/isaacsim///?q=1#x').href, 'https://host/isaacsim/');
  for (const value of ['file:///tmp/site', 'https://user:secret@host/']) {
    assert.throws(() => normalizeBase(value), /without credentials/);
  }
});

test('paths drop trailing slashes but keep the root', () => {
  assert.equal(normalizePath('/guide///'), '/guide');
  assert.equal(normalizePath('///'), '/');
  assert.equal(normalizePath(''), '/');
});

test('routes are resolved under a base path and nowhere else', () => {
  const base = normalizeBase('https://host/isaacsim');
  assert.equal(pageUrl('/guide/start', base).href, 'https://host/isaacsim/guide/start');
  assert.equal(routeForUrl(new URL('https://host/isaacsim/guide/start/#a'), base), '/guide/start');
  assert.equal(routeForUrl(new URL('https://host/isaacsim'), base), '/');
  assert.equal(routeForUrl(new URL('https://host/isaacsim-other/page'), base), undefined);
  assert.equal(routeForUrl(new URL('https://host/page'), base), undefined);
  assert.equal(routeForUrl(new URL('https://other/isaacsim/page'), base), undefined);
  const root = normalizeBase('http://localhost:3005');
  assert.equal(routeForUrl(new URL('http://localhost:3005/overview/'), root), '/overview');
});

test('fragments decode escapes and ignore text directives', () => {
  assert.equal(fragmentId(''), '');
  assert.equal(fragmentId('#a%3Ab'), 'a:b');
  assert.equal(fragmentId('#section:~:text=quoted'), 'section');
  assert.throws(() => fragmentId('#%E0%A4%A'), URIError);
});

test('screenshot categories pick one representative kind of page', () => {
  const category = docname => screenshotCategory({docname, route: '/' + docname});
  assert.equal(screenshotCategory({docname: 'other', route: '/overview'}), 'overview');
  assert.equal(category('index'), 'overview');
  assert.equal(category('libraries/tutorials/falling-cube'), 'tutorial');
  assert.equal(category('applications/viewer/docs/guide'), 'application');
  assert.equal(category('isaacsim_libraries/development/documentation'), 'development');
  assert.equal(category('examples/items/falling_cube'), 'example');
  assert.equal(category('libraries/isaacsim/core/docs/api_python'), 'python-api');
  assert.equal(category('libraries/isaacsim/core/docs/cpp_api/class'), 'cpp-api');
  assert.equal(category('libraries/isaacsim/core/docs/c_api/file'), 'c-api');
  assert.equal(category('libraries/isaacsim/core/docs/index'), undefined);
});
