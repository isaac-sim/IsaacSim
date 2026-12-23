// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// The decisions behind Cut, Copy, Paste, Rename and Delete.
//
// These verbs are the first in this app that destroy something, and the host refuses the
// dangerous shapes -- a name with a separator in it, a folder pasted inside itself, an
// overwrite. That makes the client's job the opposite one: never offer an action that is
// going to be refused. A greyed item costs a moment's thought; an enabled one that fails
// costs the user an attempt at an operation they cannot preview.
//
// So what is pinned here is mostly what is NOT offered, which is exactly the part a
// running app hides: every one of these cases needs a specific clipboard and a specific
// folder on screen to reach by hand.

import { test } from 'node:test';
import assert from 'node:assert/strict';

import {
  planPaste,
  pasteAvailability,
  stemLength,
  suggestCopyName,
  messageFor,
} from '../../dist/renderer/panes/content.js';

const copied = (path: string, name: string) => ({ path, name, mode: 'copy' as const });
const cut = (path: string, name: string) => ({ path, name, mode: 'cut' as const });

test('an empty clipboard plans nothing', () => {
  assert.equal(planPaste(null, 'D:\\work'), null);
  // @ts-expect-error Exercise malformed input at the runtime boundary.
  assert.equal(planPaste(undefined, 'D:\\work'), null);
});

test('a copy becomes a copy and a cut becomes a move', () => {
  assert.deepEqual(planPaste(copied('D:\\a\\f.usd', 'f.usd'), 'D:\\b'), {
    operation: 'copy',
    source: 'D:\\a\\f.usd',
    destination: 'D:\\b',
  });
  assert.deepEqual(planPaste(cut('D:\\a\\f.usd', 'f.usd'), 'D:\\b'), {
    operation: 'move',
    source: 'D:\\a\\f.usd',
    destination: 'D:\\b',
  });
});

test('a folder cannot be pasted into itself', () => {
  // The expensive one: copytree into its own destination walks what it is writing.
  assert.equal(planPaste(copied('D:\\a\\sub', 'sub'), 'D:\\a\\sub'), null);
});

test('or anywhere inside itself, at any depth', () => {
  for (const destination of ['D:\\a\\sub\\deep', 'D:\\a\\sub\\deep\\deeper']) {
    assert.equal(planPaste(copied('D:\\a\\sub', 'sub'), destination), null, destination);
  }
});

test('a sibling that merely starts with the same text is not inside it', () => {
  // Prefix matching without the separator would refuse this, and the user would be told
  // a folder is inside itself when it is beside it.
  assert.ok(planPaste(copied('D:\\a\\sub', 'sub'), 'D:\\a\\subtle'));
});

test('a cut into the folder it came from is not offered', () => {
  // It would move nothing and come back as a collision.
  assert.equal(planPaste(cut('D:\\a\\f.usd', 'f.usd'), 'D:\\a'), null);
});

test('but a copy into that same folder is, because that is duplication', () => {
  // The host takes a name for exactly this case; refusing here would make "duplicate
  // this file" impossible rather than merely needing a name.
  assert.deepEqual(planPaste(copied('D:\\a\\f.usd', 'f.usd'), 'D:\\a'), {
    operation: 'copy',
    source: 'D:\\a\\f.usd',
    destination: 'D:\\a',
  });
});

test('a clipboard with no usable mode plans nothing', () => {
  // @ts-expect-error Exercise malformed input at the runtime boundary.
  assert.equal(planPaste({ path: 'D:\\a\\f.usd', mode: 'teleport' }, 'D:\\b'), null);
  assert.equal(planPaste({ path: '', mode: 'copy' as const }, 'D:\\b'), null);
});

test('POSIX paths are handled by the same rules', () => {
  assert.equal(planPaste(copied('/home/u/sub', 'sub'), '/home/u/sub/deep'), null);
  assert.ok(planPaste(copied('/home/u/sub', 'sub'), '/home/u/other'));
});

test('the two paste items are complementary, never both and never neither', () => {
  // Together they cover every case where something can be pasted. Both enabled would put
  // an item that always collides beside the one that works; both disabled would leave the
  // user holding a clipboard with nowhere to put it.
  const cases: [ReturnType<typeof copied> | ReturnType<typeof cut>, string, string][] = [
    [copied('D:\\a\\f.usd', 'f.usd'), 'D:\\b', 'D:\\b'],
    [copied('D:\\a\\f.usd', 'f.usd'), 'D:\\a', 'D:\\a'],
    [cut('D:\\a\\f.usd', 'f.usd'), 'D:\\b', 'D:\\b'],
  ];
  for (const [board, destination, shown] of cases) {
    const offer = pasteAvailability(board, destination, shown);
    assert.notEqual(offer.paste, offer.pasteAs, JSON.stringify({ board, destination }));
  }
});

test('pasting into another folder is a plain paste', () => {
  assert.deepEqual(pasteAvailability(copied('D:\\a\\f.usd', 'f.usd'), 'D:\\b', 'D:\\b'), {
    paste: true,
    pasteAs: false,
  });
});

test('pasting into the folder it came from asks for a name instead', () => {
  // The source name is taken there by definition, so a plain Paste could only collide.
  assert.deepEqual(pasteAvailability(copied('D:\\a\\f.usd', 'f.usd'), 'D:\\a', 'D:\\a'), {
    paste: false,
    pasteAs: true,
  });
});

test('naming a copy is only offered for the folder actually on screen', () => {
  // The name is typed into that listing; there is nowhere to type one for a folder the
  // user has only right-clicked.
  assert.deepEqual(pasteAvailability(copied('D:\\a\\f.usd', 'f.usd'), 'D:\\a', 'D:\\elsewhere'), {
    paste: false,
    pasteAs: false,
  });
});

test('an empty clipboard offers neither', () => {
  assert.deepEqual(pasteAvailability(null, 'D:\\a', 'D:\\a'), { paste: false, pasteAs: false });
});

test('renaming preselects the stem, not the extension', () => {
  assert.equal(stemLength('tower.usda'), 5);
  assert.equal('tower.usda'.slice(0, stemLength('tower.usda')), 'tower');
});

test('a dotfile is all stem, because a leading dot is not an extension', () => {
  assert.equal(stemLength('.gitignore'), '.gitignore'.length);
});

test('a name with several dots keeps everything up to the last one', () => {
  assert.equal('a.b.usda'.slice(0, stemLength('a.b.usda')), 'a.b');
});

test('a name with no dot is all stem', () => {
  assert.equal(stemLength('Makefile'), 8);
});

test('a copy is suggested beside its source, keeping the extension', () => {
  assert.equal(suggestCopyName('tower.usda'), 'tower (copy).usda');
});

test('and counts past names already taken, because nothing here overwrites', () => {
  assert.equal(suggestCopyName('tower.usda', ['tower (copy).usda']), 'tower (copy 2).usda');
  assert.equal(suggestCopyName('tower.usda', ['tower (copy).usda', 'tower (copy 2).usda']), 'tower (copy 3).usda');
});

test('a suggested name for an extensionless file has no stray dot', () => {
  assert.equal(suggestCopyName('Makefile'), 'Makefile (copy)');
});

test("failures are described by code, not by the host's own wording", () => {
  // The host's message names absolute paths and internals. These are the words the user
  // can act on, and "taken" must not read like "broken".
  assert.equal(messageFor({ code: 'exists' }), 'that name is already taken');
  assert.equal(messageFor({ code: 'not_found' }), 'it is not there any more');
  assert.equal(messageFor({ code: 'access_denied' }), 'permission denied');
});

test("a refusal keeps the host's explanation, which is the useful part", () => {
  // `refused` is the host explaining a rule of its own -- the reason is the message.
  assert.equal(
    messageFor({ code: 'refused', message: 'cannot move D:\\a into itself' }),
    'cannot move D:\\a into itself',
  );
});

test('an unrecognised failure still says something', () => {
  assert.equal(messageFor({ message: 'socket hang up' }), 'socket hang up');
  assert.equal(messageFor(null), 'that did not work');
  assert.equal(messageFor({}), 'that did not work');
});
