// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// The viewport HUD has to stay inside its pane.
//
// Reported from the app: in a narrow viewport the HUD was "not clipped properly". It was
// clipped exactly properly, which was the problem. The overlay is anchored `right: 8px`
// with nothing saying where its left edge may go, and its widest members are three
// <select> elements. A flex item's `min-width` defaults to `auto`, which for a form
// control is its longest option -- so the row could not shrink and grew leftward instead,
// straight out of a pane that sets `overflow: hidden`. The renderer and render-result
// pickers were cut away entirely: still in the DOM, still focusable, off screen.
//
// A hidden control is worse than a cramped one, so the row shrinks to a floor and then
// wraps. Asserted against the stylesheet because there is no DOM in this suite, and
// because all three declarations are load-bearing together -- max-width without wrap
// still clips, wrap without a shrinkable min-width never wraps.

import { test } from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { fileURLToPath } from 'node:url';

// Comments first: this stylesheet explains itself at length, and a comment sitting above a
// rule is part of the text between the previous `}` and the next `{`. Left in, every
// selector would arrive with a paragraph glued to the front of it.
const css = readFileSync(fileURLToPath(new URL('../../dist/renderer/style.css', import.meta.url)), 'utf8')
  .replace(/\/\*[\s\S]*?\*\//g, '');

/** The declaration block for `selector`, or '' if the stylesheet no longer has one. */
function ruleFor(selector) {
  for (const [, found, body] of css.matchAll(/([^{}]+)\{([^}]*)\}/g)) {
    if (found.trim().replace(/\s+/g, ' ') === selector) return body;
  }
  return '';
}

test('the HUD is bounded by the pane it sits in', () => {
  const overlay = ruleFor('.viewport-overlay');
  assert.notEqual(overlay, '', '.viewport-overlay must still be a rule');
  assert.match(overlay, /max-width\s*:/,
    'anchored on the right with no left bound, the row runs off the pane');
});

test('the HUD wraps rather than overflowing', () => {
  const overlay = ruleFor('.viewport-overlay');
  assert.match(overlay, /flex-wrap\s*:\s*wrap/,
    'a second row costs a strip of picture; an overflowing row costs the control');
  // Wrapped lines have to keep hugging the anchored edge, or the HUD reads as two
  // unrelated groups of controls.
  assert.match(overlay, /justify-content\s*:\s*flex-end/);
});

test('the pickers can shrink, down to a floor', () => {
  // `min-width: auto` on a form control is its longest option. That is what stopped the
  // row shrinking at all, so removing this rule restores the original bug even with the
  // two above in place.
  const selects = ruleFor('.viewport-overlay select');
  assert.notEqual(selects, '', 'the pickers must be given a shrinkable minimum');
  const floor = /min-width\s*:\s*(\d+)px/.exec(selects);
  assert.ok(floor, 'the floor has to be a length, not `auto` and not zero');
  // Narrower than about this and a picker shows no useful text -- which is what an empty
  // AOV menu looked like when the row was being squeezed.
  assert.ok(Number(floor[1]) >= 48, `floor of ${floor[1]}px is too small to read`);
});

test('the pane still clips, so the HUD staying inside it is what matters', () => {
  // If this ever stops being true the overlay would simply spill over the neighbouring
  // pane instead, which is not better. The rules above are written for a clipping parent.
  assert.match(ruleFor('.viewport-pane'), /overflow\s*:\s*hidden/);
});
