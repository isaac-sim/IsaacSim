// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

//
// How a float is written in the property pane.
//
// Its own module, and not inside the pane's closure, because two things depend on getting
// this exactly right and neither can be tested through innerHTML: a matrix has sixteen of
// these side by side in a narrow column, and the scrub gesture rewrites one of them on
// every pointer move.
//
// DISPLAY ONLY. Nothing here ever reaches the host. Editing reads the raw value off the
// attribute -- `laneValue` for typing, the untouched base for scrubbing -- so a rounded
// 0.354 on screen still writes and still scrubs from -0.35355339059327373. Rounding what
// is SENT would silently rewrite a user's scene every time they nudged an unrelated
// component of the same property.

//: Decimals a float is shown with. Three, because a 4x4 matrix is sixteen numbers across
//: a pane that is often 300px wide, and the fourth decimal is never what someone is
//: reading a transform to find out.
export const DECIMALS = 3;

//: Below this magnitude a decimal rendering would be all zeros -- 0.0004 at three decimals
//: is "0.000", which reads as an exact zero and is not one. Those go to exponent form so a
//: small value never masquerades as nothing.
export const SMALLEST_DECIMAL = 1e-3;

//: Above this a decimal rendering is too long to sit in a column. FLT_MAX turns up as an
//: unbounded extent and renders as a 39-digit string that wraps over a dozen lines.
export const LARGEST_DECIMAL = 1e6;

/**
 * A number as the pane shows it.
 *
 * Integers keep their exact form -- `2`, not `2.000` -- because padding a whole number
 * with zeros just makes a column of them harder to scan.
 *
 * @param value A number, or anything else (returned unchanged).
 * @returns The display form.
 */
export function formatNumber(value: number): string;
export function formatNumber<T>(value: T): T | string;
export function formatNumber(value: unknown) {
  if (typeof value !== 'number') return value;
  if (!Number.isFinite(value)) return String(value);
  if (value === 0) return '0';
  const magnitude = Math.abs(value);
  // The range test comes BEFORE the integer shortcut, not after. `Number.isInteger` is
  // true of 3.4e38 -- FLT_MAX is a whole number -- so an integer-first order returned it
  // verbatim as 39 digits, which is the exact case the exponent form exists to prevent.
  if (magnitude >= LARGEST_DECIMAL || magnitude < SMALLEST_DECIMAL) {
    return value.toExponential(DECIMALS);
  }
  if (Number.isInteger(value)) return String(value);
  // Trailing zeros go: 1.500 reads as false precision, and 1.5 is the same number.
  return value.toFixed(DECIMALS).replace(/\.?0+$/, '');
}

/**
 * Whether the displayed form has lost anything.
 *
 * Used to decide if a value needs a tooltip carrying its exact form. A row that shows
 * 0.354 should be able to tell you it is really 0.35355339059327373 without making every
 * other row unreadable to do it.
 *
 * @param value The raw value.
 * @returns True when the display form is not the whole number.
 */
export function isRounded(value: unknown) {
  if (typeof value !== 'number' || !Number.isFinite(value)) return false;
  return String(value) !== String(formatNumber(value));
}

/**
 * The exact value, for a tooltip, or an empty string when nothing was lost.
 *
 * @param value The raw value.
 * @returns The exact form, or ''.
 */
export function exactText(value: unknown) {
  return isRounded(value) ? String(value) : '';
}
