// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// Escaping text that is about to be interpolated into markup.
//
// Two panes build rows with `innerHTML` and interpolate values the host supplies -- prim
// paths, type names, attribute names and values. None of that is authored here, so all of
// it has to be escaped, and each pane used to carry its own byte-identical copy of the
// function that does it. One copy of a security-relevant helper is the point of this file:
// two is two places to get it wrong, and neither copy had a test.
//
// `content.ts` needs none of this because it builds rows with `createElement` and
// `textContent`, which cannot inject markup at all. That is the better pattern and the one
// to converge on; until then, this is the single place the other two share.
//
// Named `escapeHtml` rather than `escape` deliberately: `escape` is a deprecated global,
// and shadowing it in module scope makes the call sites ambiguous to read.

//: Only the characters that can break out of text or an attribute value. `'` is included
//: because attributes here are written with double quotes today, but a single-quoted
//: attribute somewhere later would otherwise be an injection point with no warning.
const REPLACEMENTS: Record<string, string> = {
  '&': '&amp;',
  '<': '&lt;',
  '>': '&gt;',
  '"': '&quot;',
  "'": '&#39;',
};

/**
 * Escape `text` for interpolation into element content or a quoted attribute value.
 *
 * Coerces first: the host sends numbers and nulls too, and `null.replace` would throw
 * inside a render, taking a whole pane down over one odd field.
 *
 * @param text Anything the host sent.
 * @returns Safe to place in markup.
 */
export function escapeHtml(text: unknown) {
  return String(text).replace(/[&<>"']/g, (character) => REPLACEMENTS[character] ?? character);
}
