// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// What the address bar accepts when a path is typed or pasted.
//
// Breadcrumbs can only reach places on the way to somewhere already visited. Typing
// reaches anywhere -- another drive, a share, a path out of Explorer -- and the input it
// gets is whatever the user's clipboard happened to hold, which is rarely a bare path.
//
// The cleanup is deliberately small: the host answers a wrong path with a precise error,
// so guessing at what was meant would replace a good message with a wrong location.

import { test } from 'node:test';
import assert from 'node:assert/strict';

import { normalisePathInput } from '../../dist/renderer/panes/content.js';

test('surrounding whitespace is dropped', () => {
  // A path pasted from a terminal or a chat message arrives padded.
  assert.equal(normalisePathInput('  D:\\devdata  '), 'D:\\devdata');
});

test("Explorer's Copy as path wraps in quotes, and they are not part of the path", () => {
  assert.equal(normalisePathInput('"D:\\devdata\\a b"'), 'D:\\devdata\\a b');
});

test('quotes are stripped before the whitespace inside them', () => {
  assert.equal(normalisePathInput('  "  D:\\devdata  "  '), 'D:\\devdata');
});

test('a trailing separator is dropped, because the tree keys on the bare path', () => {
  assert.equal(normalisePathInput('D:\\devdata\\'), 'D:\\devdata');
  assert.equal(normalisePathInput('/home/x/'), '/home/x');
});

test('but not at a root, where the separator IS the path', () => {
  // 'D:' is not a directory the host can list; 'D:\' is. Stripping here would turn a
  // valid destination into an error.
  assert.equal(normalisePathInput('D:\\'), 'D:\\');
  assert.equal(normalisePathInput('/'), '/');
});

test('a bare drive keeps its separator rather than becoming unlistable', () => {
  assert.equal(normalisePathInput('D:\\\\'), 'D:\\');
});

test('nothing typed is nothing to navigate to', () => {
  // Distinct from a bad path: this leaves the bar alone instead of reporting an error the
  // user did not cause.
  for (const empty of ['', '   ', '""', null, undefined, 42]) {
    // @ts-expect-error Exercise non-string input at runtime.
    assert.equal(normalisePathInput(empty), '', JSON.stringify(empty));
  }
});

test('a relative path is passed through, not invented into an absolute one', () => {
  // The host rejects it with a precise code. Resolving it here would send the user
  // somewhere they did not ask for, and be wrong about the host's cwd besides.
  assert.equal(normalisePathInput('devdata\\a'), 'devdata\\a');
});

test('interior spaces and unicode survive', () => {
  assert.equal(normalisePathInput('D:\\My Assets\\场景'), 'D:\\My Assets\\场景');
});

test('long runs of trailing separators are removed without changing the path', () => {
  assert.equal(normalisePathInput('/scenes/' + '/'.repeat(100000)), '/scenes');
  assert.equal(normalisePathInput('D:\\scenes' + '/\\'.repeat(100000)), 'D:\\scenes');
  const interior = '/scenes/' + '/'.repeat(100000) + 'asset';
  assert.equal(normalisePathInput(interior), interior);
  assert.equal(normalisePathInput(interior + '/'), interior);
});
