// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// Escaping values the host supplies before they are interpolated into markup.
//
// The stage and property panes build rows with `innerHTML` from prim paths, type names,
// attribute names and values -- none of it authored in this client. Each pane used to
// carry its own byte-identical copy of this function and neither copy had a test, which
// for a security-relevant helper is one copy and one test too few.

import { test } from 'node:test';
import assert from 'node:assert/strict';

import { escapeHtml } from '../../dist/renderer/escape.js';

test('ordinary text is unchanged', () => {
  assert.equal(escapeHtml('/World/Block_3'), '/World/Block_3');
  assert.equal(escapeHtml('physics:rigidBodyEnabled'), 'physics:rigidBodyEnabled');
});

test('a prim name cannot open a tag', () => {
  // A prim can be named anything. This is the whole reason the function exists.
  assert.equal(escapeHtml('<script>alert(1)</script>'), '&lt;script&gt;alert(1)&lt;/script&gt;');
});

test('a value cannot break out of a double-quoted attribute', () => {
  // Prim paths go into `title="..."` and `data-path="..."` in stage.js.
  assert.equal(escapeHtml('" onmouseover="steal()'), '&quot; onmouseover=&quot;steal()');
});

test('a value cannot break out of a single-quoted attribute either', () => {
  // No attribute here is single-quoted today. That is exactly why it is covered: the
  // next one that is would otherwise be an injection point with nothing to catch it.
  assert.equal(escapeHtml("' onmouseover='steal()"), '&#39; onmouseover=&#39;steal()');
});

test('ampersands are escaped first, so nothing is double-decoded', () => {
  // Escaping & after < would turn "&lt;" into "&amp;lt;" -- or, done the other way
  // round without care, let "&lt;script&gt;" decode back into a tag in the browser.
  assert.equal(escapeHtml('&lt;script&gt;'), '&amp;lt;script&amp;gt;');
  assert.equal(escapeHtml('a & b'), 'a &amp; b');
});

test('non-strings are coerced rather than throwing', () => {
  // The host sends numbers, booleans and nulls. `null.replace` inside a render would
  // take a whole pane down over one odd field.
  assert.equal(escapeHtml(42), '42');
  assert.equal(escapeHtml(null), 'null');
  assert.equal(escapeHtml(undefined), 'undefined');
  assert.equal(escapeHtml(true), 'true');
});

test('every character it claims to handle is handled', () => {
  assert.equal(escapeHtml(`&<>"'`), '&amp;&lt;&gt;&quot;&#39;');
});
