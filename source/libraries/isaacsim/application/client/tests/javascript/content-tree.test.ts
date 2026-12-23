// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// The folder tree reveals the current directory by expanding its ancestor chain, so the
// chain has to be exact -- a stray '' entry would match no tree node and the reveal would
// silently stop short. Pure function, tested without a DOM or a host.

import { test } from 'node:test';
import assert from 'node:assert/strict';

import { ancestorsOf, baseName, dirNameOf, isWindowsPath, rootOf } from '../../dist/renderer/panes/content.js';

test('root is its own only ancestor', () => {
  assert.deepEqual(ancestorsOf('/'), ['/']);
});

test('a top-level directory yields root then itself', () => {
  // The edge that matters: splitting '/a' on '/' gives ['', 'a'], and a naive
  // accumulation would emit '' as the first node, which matches nothing in the tree.
  assert.deepEqual(ancestorsOf('/a'), ['/', '/a']);
});

test('a deep path yields every ancestor, root first', () => {
  assert.deepEqual(ancestorsOf('/home/user/scenes'), ['/', '/home', '/home/user', '/home/user/scenes']);
});

test('repeated and trailing separators collapse', () => {
  assert.deepEqual(ancestorsOf('/a//b/'), ['/', '/a', '/a/b']);
});

test('a relative or non-string path yields nothing rather than guessing', () => {
  // The browser addresses everything by absolute path; a relative one is a caller bug,
  // and inventing a root for it would reveal the wrong branch.
  for (const bad of ['a/b', '', null, undefined, 42]) {
    // @ts-expect-error Exercise malformed input at the runtime boundary.
    assert.deepEqual(ancestorsOf(bad), [], `${bad} should yield []`);
  }
});

// -- Windows hosts ---------------------------------------------------------------
// The host returns native paths, so on Windows every one of these is backslash-separated
// and rooted at a drive rather than at a single '/'. Reading them as POSIX put the whole
// path in one breadcrumb under a root that does not exist, and asked the host to list a
// directory whose name was the scene file with its last letter cut off.

test('a drive is its own only ancestor', () => {
  assert.deepEqual(ancestorsOf('D:\\'), ['D:\\']);
  // A bare drive still roots at 'D:\': 'D:' alone is not a directory the host can list.
  assert.deepEqual(ancestorsOf('D:'), ['D:\\']);
});

test('a Windows path yields drive root then each segment', () => {
  assert.deepEqual(ancestorsOf('D:\\devdata\\omni\\scenes'), [
    'D:\\',
    'D:\\devdata',
    'D:\\devdata\\omni',
    'D:\\devdata\\omni\\scenes',
  ]);
});

test('the drive prefix is a root, never a segment of its own', () => {
  // 'D:' must not appear as a level: it would be a tree node the host cannot list, and
  // the reveal would stop at a chip that errors when clicked.
  assert.ok(!ancestorsOf('D:\\a').includes('D:'));
});

test('repeated and trailing Windows separators collapse', () => {
  assert.deepEqual(ancestorsOf('D:\\a\\\\b\\'), ['D:\\', 'D:\\a', 'D:\\a\\b']);
});

test('a Windows path given with forward slashes normalises to the host separator', () => {
  // Keys built here are compared against the paths the host sent back, so one path must
  // not produce two spellings of the same node.
  assert.deepEqual(ancestorsOf('D:/a/b'), ['D:\\', 'D:\\a', 'D:\\a\\b']);
});

test('the flavour is read from the path, not from the client platform', () => {
  assert.equal(isWindowsPath('D:\\a'), true);
  assert.equal(isWindowsPath('C:/a'), true);
  assert.equal(isWindowsPath('/home/a'), false);
  assert.equal(rootOf('/home/a'), '/');
  assert.equal(rootOf('D:\\home\\a'), 'D:\\');
  assert.equal(rootOf('a/b'), '');
});

test('basename and dirname work under either separator', () => {
  assert.equal(baseName('/scenes/tower.usda'), 'tower.usda');
  assert.equal(baseName('D:\\scenes\\tower.usda'), 'tower.usda');
  assert.equal(dirNameOf('/scenes/tower.usda'), '/scenes');
  assert.equal(dirNameOf('D:\\scenes\\tower.usda'), 'D:\\scenes');
});

test('dirname stops at the root instead of walking past it', () => {
  // The regression this pins: `slice(0, lastIndexOf('/'))` on a Windows path found no
  // '/', returned -1, and silently produced 'D:\tower.usd' -- the filename one letter
  // short -- which the host then reported as a missing directory.
  assert.equal(dirNameOf('D:\\tower.usda'), 'D:\\');
  assert.equal(dirNameOf('/tower.usda'), '/');
  assert.equal(dirNameOf('tower.usda'), null);
  assert.equal(dirNameOf(undefined), null);
});
