// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// `element.hidden = true` must actually hide the element.
//
// The UA stylesheet's `[hidden] { display: none }` is the weakest rule there is: any
// author rule that sets `display` outranks it, and the element stays on screen while the
// code that set `.hidden` believes it is gone. Two rules in this stylesheet did exactly
// that. `button { display: inline-flex }` was found once and patched with a one-off
// `.viewport-close[hidden]` guard; `.viewport-overlay { display: flex }` was not, so the
// viewport HUD had never hidden at all -- it sat over the "Loading scene…" placeholder
// during a scene switch, still labelled "view 1" and showing a stale 5 fps.
//
// A rule per element does not hold: the next selector to grow a `display` will not
// remember. So the stylesheet carries one global guard, and this is what keeps it there.

import { test } from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { fileURLToPath } from 'node:url';

const css = readFileSync(fileURLToPath(new URL('../../dist/renderer/style.css', import.meta.url)), 'utf8');

/** Selectors that set `display`, which is what makes `[hidden]` need defending. */
function selectorsSettingDisplay(text) {
  const found = [];
  for (const [, selector, body] of text.matchAll(/([^{}]+)\{([^}]*)\}/g)) {
    if (/(^|[;\s])display\s*:/.test(body)) found.push(selector.trim().replace(/\s+/g, ' '));
  }
  return found;
}

test('the stylesheet carries a global [hidden] guard', () => {
  assert.match(css, /\[hidden\]\s*\{[^}]*display:\s*none\s*!important/,
    'without this, .hidden is a suggestion');
});

test('the guard outranks every rule that sets display', () => {
  // !important is not decoration here. Every selector below would otherwise beat the UA
  // [hidden] rule on its own elements, and several of them are toggled from JS.
  const setters = selectorsSettingDisplay(css).filter((s) => !s.includes('[hidden]'));
  assert.ok(setters.length > 0, 'expected the stylesheet to set display somewhere');
  const guard = /\[hidden\]\s*\{[^}]*!important/.test(css);
  assert.ok(guard, `${setters.length} selectors set display; the guard must be !important`);
});

test('the elements the viewport toggles are covered', () => {
  // Named because these are the ones a scene switch depends on: the HUD has to go, and
  // the placeholder underneath it has to be what the user sees.
  for (const selector of ['.viewport-overlay', '.viewport-image', '.placeholder']) {
    assert.ok(css.includes(selector), `${selector} vanished from the stylesheet`);
  }
});
