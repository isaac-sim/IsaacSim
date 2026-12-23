// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// The context menu must not inherit the styling of a data row.
//
// The stylesheet dresses every `li` as a row of data: `font-family: ui-monospace`, its
// own padding, its own hover band. That is right for the prim and property lists it was
// written for, and it is applied with a bare element selector, so it reaches anything
// built out of `li`. `.content-row` is an `li` that already had to say
// `font-family: inherit` to escape it, which is the precedent for this.
//
// The context menu is built out of `li`, and it is not data. Its items are verbs, and it
// picked up all three: monospace labels in a UI that is otherwise system-ui, a hover band
// inset by the row padding instead of spanning the item, and a second band underneath the
// button's own. Only the font was visible enough to be reported.
//
// This is the same shape as the `[hidden]` bug guarded by hidden-actually-hides: a broad
// element rule silently reaching into a component that was written as if it would not.
// The menu cannot rely on `font-family: inherit` to save it, because what it inherits
// from is the `li`.

import { test } from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { fileURLToPath } from 'node:url';

// Comments are stripped first: a selector is "everything since the last brace", so a
// comment sitting above a rule -- which most of them do -- lands inside the selector.
const css = readFileSync(fileURLToPath(new URL('../../dist/renderer/style.css', import.meta.url)), 'utf8')
  .replace(/\/\*[\s\S]*?\*\//g, '');

/** The declaration body of a rule, by exact selector. */
function bodyOf(selector) {
  for (const [, found, body] of css.matchAll(/([^{}]+)\{([^}]*)\}/g)) {
    if (found.trim().replace(/\s+/g, ' ') === selector) return body;
  }
  return null;
}

test('the bare `li` rule this defends against is still there', () => {
  // If this ever stops being true the guard below is dead weight and should go, rather
  // than sit in the stylesheet as an unexplained reset.
  const li = bodyOf('li');
  assert.ok(li, 'expected a bare `li` rule');
  assert.match(li, /font-family:\s*ui-monospace/, 'the row font is what leaks');
  assert.match(li, /padding:/, 'the row padding is what insets the hover band');
});

test('menu items opt out of the row font', () => {
  // The button says `font: inherit`, so this is what decides the menu is not monospace.
  const item = bodyOf('.context-menu li');
  assert.ok(item, '.context-menu li must neutralise the row styling');
  assert.match(item, /font:\s*inherit/, 'without this the labels are monospace');
});

test('menu items opt out of the row padding, so the hover band spans the item', () => {
  assert.match(bodyOf('.context-menu li'), /padding:\s*0/);
});

test('and out of the row hover, so only one band is painted', () => {
  const hover = bodyOf('.context-menu li:hover');
  assert.ok(hover, '`li:hover` would otherwise paint under the button');
  assert.match(hover, /background:\s*transparent/);
});

test('the button carries the UI font, not a size of its own', () => {
  // `font: inherit` rather than a font-size literal: form controls do not inherit either
  // family or size by default, and a literal is one more number to drift from the body.
  assert.match(bodyOf('.context-menu button'), /font:\s*inherit/);
});

test('a hovered menu item uses the same band as every other hovered row', () => {
  // .tree-row, .content-row and the bare li all use this one literal. The menu using a
  // different grey is exactly the kind of drift that reads as "off" without being nameable.
  const band = bodyOf('li:hover').match(/background:\s*(#[0-9a-f]{6})/i)[1];
  const menuHover = css.match(
    /\.context-menu button:hover:not\(:disabled\),\s*\.context-menu button:focus-visible\s*\{([^}]*)\}/,
  );
  assert.ok(menuHover, 'expected a hover rule for menu items');
  assert.ok(menuHover[1].toLowerCase().includes(band.toLowerCase()),
    `menu hover should use ${band}, the app-wide row band`);
});
