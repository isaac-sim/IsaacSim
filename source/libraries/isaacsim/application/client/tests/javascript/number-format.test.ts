// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// How a float is written in the property pane.
//
// Worth its own file for one reason: this is DISPLAY, and the danger in a display rounding
// is that it stops being one. A matrix shows sixteen of these at once and the scrub
// gesture rewrites one on every pointer move, so the temptation is to round once and keep
// the rounded number. Editing reads the raw value instead -- these tests pin the boundary
// by pinning what the formatter is allowed to hide.

import { test } from 'node:test';
import assert from 'node:assert/strict';

import {
  DECIMALS,
  LARGEST_DECIMAL,
  SMALLEST_DECIMAL,
  exactText,
  formatNumber,
  isRounded,
} from '../../dist/renderer/panes/number-format.js';

test('a float is shown to three decimals', () => {
  assert.equal(formatNumber(-0.35355339059327373), '-0.354');
  assert.equal(formatNumber(1.23456), '1.235');
  assert.equal(DECIMALS, 3);
});

test('a whole number keeps its exact form', () => {
  // 2.000 in a column of sixteen just makes the column harder to scan.
  assert.equal(formatNumber(2), '2');
  assert.equal(formatNumber(-1), '-1');
  assert.equal(formatNumber(0), '0');
});

test('trailing zeros are dropped', () => {
  // 1.500 reads as false precision, and 1.5 is the same number.
  assert.equal(formatNumber(1.5), '1.5');
  assert.equal(formatNumber(0.25), '0.25');
  assert.equal(formatNumber(0.5), '0.5');
});

test('a small value never renders as an exact zero', () => {
  // The failure this guards: 0.0004 at three decimals is "0.000", which reads as zero and
  // is not. Anything that would round flat goes to exponent form instead.
  const shown = formatNumber(0.0004);
  assert.notEqual(shown, '0');
  assert.notEqual(shown, '0.000');
  assert.match(shown, /e-/);
  assert.ok(SMALLEST_DECIMAL > 0);
});

test('a value just above the small threshold still reads as a decimal', () => {
  assert.equal(formatNumber(0.0012), '0.001');
});

test('an enormous value does not render as forty digits', () => {
  // FLT_MAX turns up as an unbounded extent; as a decimal it wraps over a dozen lines.
  const shown = formatNumber(3.4028234663852886e38);
  assert.match(shown, /e\+/);
  assert.ok(shown.length < 16, `${shown} should be short`);
  assert.ok(LARGEST_DECIMAL > 1);
});

test('a non-number is returned untouched', () => {
  // The formatter runs over every cell, including string and token rows.
  assert.equal(formatNumber('inherited'), 'inherited');
  assert.equal(formatNumber(null), null);
  assert.equal(formatNumber(true), true);
});

test('infinities and NaN do not become "Infinity.000"', () => {
  assert.equal(formatNumber(Infinity), 'Infinity');
  assert.equal(formatNumber(-Infinity), '-Infinity');
  assert.equal(formatNumber(NaN), 'NaN');
});

test('a rounded value offers its exact form, an unrounded one does not', () => {
  // This is what stops the rounding from LOSING anything: the row can still tell you the
  // number it is really holding, without making every other row unreadable to do it.
  assert.equal(isRounded(-0.35355339059327373), true);
  assert.equal(exactText(-0.35355339059327373), '-0.35355339059327373');
  assert.equal(isRounded(0.25), false);
  assert.equal(exactText(0.25), '');
  assert.equal(isRounded(2), false);
  assert.equal(exactText('inherited'), '');
});

test('a large whole number is not printed verbatim', () => {
  // The ordering bug this pins: `Number.isInteger(3.4e38)` is true, so an integer-first
  // formatter returned FLT_MAX as 39 digits -- exactly what the exponent form is for.
  assert.match(formatNumber(1e7), /e\+/);
  assert.equal(formatNumber(999999), '999999'); // still under the threshold
});

test('zero is zero, not an exponent', () => {
  // 0 is below the small threshold, so an unguarded range test renders it "0.000e+0".
  assert.equal(formatNumber(0), '0');
  assert.equal(formatNumber(-0), '0');
});
