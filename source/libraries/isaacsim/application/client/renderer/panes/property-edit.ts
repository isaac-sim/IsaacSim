// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import type { Attribute } from '../api-contracts.js';
import type { DataValue } from '../desktop-contracts.js';
import { errorCode, errorMessage } from '../errors.js';
type Modifiers = Partial<Pick<KeyboardEvent, 'shiftKey' | 'ctrlKey' | 'altKey'>>;
export type EditResult = { value: DataValue } | { error: string };
//
// Which attributes can be edited, and what an interaction with one means.
//
// The decisions live here rather than in property.ts's row builder so they can be tested
// at all -- that pane assembles innerHTML inside a closure over live DOM, which is the
// same reason poll-policy.ts and viewport-cameras.ts's cameraFailure exist.
//
// TWO GESTURES, NO CHROME. A value looks exactly as it did when it was read-only: no
// input box, no white field, no spinner arrows. Editability is expressed by the cursor
// and by what the gestures do -- double-click to type a value, drag to scrub a number
// left/right. This is the convention every DCC uses (Omniverse, Blender, Maya), and it
// matters more here than in a form: a property pane is mostly READ, so making every
// writable row look like a form turns an inspector into a settings dialog.
//
// The drag is the LEFT button, which is what makes the threshold below load-bearing: left
// press-and-release is also how you click, and how you begin a double-click. A scrub that
// started on the first pixel would fire on every click and write a value nobody asked to
// change.
//
// The rule this file exists to hold: THE HOST DECIDES WHAT IS WRITABLE, NOT THIS FILE.
// `writable` comes from the SDK's own `editable` flag, and the host re-reads the property
// shape and re-checks it on every write. Anything here is an affordance on top of that,
// never the authority -- so a bug here shows up as a missing gesture, not as a bad write.

//: Kinds that can be edited at all, mapped to how a value is entered. `value_type` is the
//: host's lowercased StagePropertyKind, so this list tracks stage_write.WRITABLE_KINDS.
const CONTROLS = new Map([
  ['boolean', 'toggle'],
  ['integer', 'number'],
  ['unsigned_integer', 'number'],
  ['number', 'number'],
  ['string', 'text'],
  ['token', 'text'],
  ['relationship', 'text'],
]);

//: Tokens whose permitted values we know, by property name.
//:
//: OURS, NOT THE SCHEMA'S. The Runtime SDK exposes no `allowedTokens` -- the complete
//: StageProperty surface is kind/lanes/strings/numbers/editable/semantic/source and a few
//: more, with no allowed-values metadata anywhere -- and nothing validates a write either:
//: `visibility = "banana"` was measured being accepted with `lifecycle: applied` and read
//: back verbatim. So a token field is otherwise a free-text box that can put a value in
//: the stage the schema does not permit.
//:
//: This list closes that for the attributes a user actually touches from this pane. It can
//: drift from USD, which is why it is small and why an unlisted token still gets a text
//: box rather than being refused: being unable to type a valid value would be worse than
//: being able to type an invalid one.
const TOKEN_VALUES = new Map([
  ['visibility', ['inherited', 'invisible']],
  ['purpose', ['default', 'render', 'proxy', 'guide']],
]);

//: Kinds whose values are whole numbers, so a scrub must land on one.
const WHOLE_KINDS = new Set(['integer', 'unsigned_integer']);

//: Pixels of travel before a left-press becomes a scrub rather than a click. Below this
//: the gesture is still a click -- and, crucially, still the first half of a double-click,
//: so typing a value keeps working.
export const SCRUB_THRESHOLD_PX = 3;

//: World units per pixel of drag, before modifiers. Chosen so a slow drag across a
//: property pane (~300px) moves a unit-scale value by about 3 -- fine enough to place a
//: value, coarse enough to get somewhere.
const SCRUB_UNITS_PER_PIXEL = 0.01;
//: Shift drags coarser, Ctrl/Alt finer. The factors are the ones every DCC uses, so the
//: gesture transfers rather than having to be learned here.
const SCRUB_COARSE = 10;
const SCRUB_FINE = 0.1;

/**
 * How an attribute is edited, or null when it is not.
 *
 * Arrays are deliberately excluded: an array editor is a different piece of UI (add,
 * remove, reorder) and neither gesture here has a meaning for one. The host accepts array
 * writes, so this is a client gap that can be closed without touching the protocol.
 *
 * A row the read left out on every selected prim (`omitted`) keeps its editor: typed entry
 * sends a value without a current one.
 *
 * @param attribute A row from `/prim`.
 * @returns 'toggle' | 'number' | 'text', or null.
 */
export function editorFor(attribute: Attribute | null) {
  if (!attribute || !attribute.writable) return null;
  if (!attribute.compatible || !attribute.readable) return null;
  if (attribute.is_array || attribute.type_name.startsWith('matrix')) return null;
  const control = CONTROLS.get(String(attribute.value_type || '')) || null;
  // A token we know the values of is a choice, not free text. Checked after the kind so a
  // property that merely shares a name with a known token -- but is a number -- is not
  // offered a list of strings.
  if (control === 'text' && allowedTokens(attribute) !== null) return 'choice';
  return control;
}

/**
 * The values this property is allowed to take, or null when we do not know.
 *
 * Null is the honest answer for almost everything: the SDK does not publish allowed
 * values, so this can only speak for the handful of tokens listed above.
 *
 * The CURRENT value is always included, even when it is not one of the permitted ones. A
 * stage can already hold something outside the schema -- measured: `visibility` accepted
 * "banana" -- and a chooser that silently omitted it would rewrite that value the moment
 * the user opened the list and closed it again.
 *
 * @param attribute A row from `/prim`.
 * @returns The values, current one first-class, or null.
 */
export function allowedTokens(attribute: Attribute | null) {
  if (!attribute) return null;
  if (Array.isArray(attribute.allowed_values))
    return attribute.allowed_values.filter((value): value is string => typeof value === 'string');
  const known = TOKEN_VALUES.get(String(attribute.name || ''));
  if (!known) return null;
  const current = attribute.value;
  if (typeof current === 'string' && current && !known.includes(current)) {
    return [...known, current];
  }
  return [...known];
}

/**
 * Whether a value can be scrubbed by dragging.
 *
 * Numbers only. Dragging a token sideways means nothing, and dragging a boolean would be
 * a toggle with extra steps.
 *
 * @param attribute A row from `/prim`.
 * @returns True when dragging should scrub.
 */
export function scrubbable(attribute: Attribute) {
  return (
    editorFor(attribute) === 'number' &&
    !attribute.ambiguous &&
    // A scrub starts from the current value, which an omitted row has not got.
    !attribute.omitted &&
    (!/^(u?int64)$/.test(attribute.type_name) || Number.isSafeInteger(Number(attribute.value)))
  );
}

/** Whether one component differs across the selected prims. */
export function mixedLane(attribute: Attribute, lane = 0) {
  return attribute.mixed_lanes[lane] ?? false;
}

/**
 * How much one pixel of drag is worth.
 *
 * Whole-number kinds step by one and never less: a scrub that moved an integer by 0.01
 * would look frozen for a hundred pixels and then jump.
 *
 * @param attribute A row from `/prim`.
 * @param modifiers Held keys.
 * @returns Units per pixel.
 */
export function scrubStep(attribute: Attribute, modifiers: Modifiers = {}) {
  const whole = WHOLE_KINDS.has(String(attribute.value_type || ''));
  let step = whole ? 1 : SCRUB_UNITS_PER_PIXEL;
  if (modifiers.shiftKey) step *= SCRUB_COARSE;
  if (modifiers.ctrlKey || modifiers.altKey) step *= SCRUB_FINE;
  return whole ? Math.max(1, Math.round(step)) : step;
}

/**
 * How far a drag counts as having travelled, once past the threshold.
 *
 * Zero until the press has moved far enough to be a drag rather than a click, and then
 * measured from THAT point rather than from the press, so the value does not jump by the
 * threshold's worth the instant scrubbing begins.
 *
 * @param dx Pixels moved since the press; positive is right.
 * @returns Effective pixels of scrub, 0 while this is still a click.
 */
export function scrubOffset(dx: number) {
  if (Math.abs(dx) < SCRUB_THRESHOLD_PX) return 0;
  return dx > 0 ? dx - SCRUB_THRESHOLD_PX : dx + SCRUB_THRESHOLD_PX;
}

/**
 * The value a drag of `dx` pixels lands on.
 *
 * Right increases, left decreases. Computed from the value the drag STARTED at rather
 * than the last frame's, so a drag that wanders back and forth returns to where it began
 * instead of accumulating rounding error.
 *
 * @param base Value when the drag started.
 * @param dx Pixels moved since then; positive is right.
 * @param attribute A row from `/prim`.
 * @param modifiers Held keys.
 * @returns The new value.
 */
export function scrubValue(base: number, dx: number, attribute: Attribute, modifiers: Modifiers = {}) {
  const step = scrubStep(attribute, modifiers);
  const moved = Number(base) + dx * step;
  if (WHOLE_KINDS.has(String(attribute.value_type || ''))) {
    const whole = Math.round(moved);
    // Unsigned fields are clamped rather than sent negative: a scrub that ran past zero
    // is a gesture overshooting, not a request to write -1, and the host would refuse it.
    return attribute.value_type === 'unsigned_integer' ? Math.max(0, whole) : whole;
  }
  // Trim float noise from repeated addition: 0.1 * 3 is 0.30000000000000004, and a value
  // that reads like that in an inspector looks broken even though it is correct.
  return Math.round(moved * 1e6) / 1e6;
}

/**
 * How many values a row holds: one per lane.
 *
 * A float is one, a point three, a matrix sixteen. The host checks the count again, so a
 * wrong answer here is a broken form rather than a bad write.
 *
 * @param attribute A row from `/prim`.
 * @returns Lane count, at least 1.
 */
export function laneCount(attribute: Attribute) {
  return Math.max(1, attribute.lanes);
}

/**
 * The current value of one lane.
 *
 * @param attribute A row from `/prim`.
 * @param lane Zero-based lane index.
 * @returns The lane's value, or null when the row has none.
 */
export function laneValue(attribute: Attribute, lane = 0) {
  const { value } = attribute;
  if (Array.isArray(value)) return value[lane] === undefined ? null : value[lane];
  return lane === 0 ? (value === undefined ? null : value) : null;
}

/**
 * The whole value to send when one lane changed.
 *
 * The host takes a complete value, not a delta, because a partial write would have to
 * decide what the untouched lanes are and the only correct answer is "what they already
 * were". Reading them back off the row is that answer.
 *
 * @param attribute A row from `/prim`.
 * @param lane Which lane the user changed.
 * @param value Its new value.
 */
export function withLane(attribute: Attribute, lane: number, value: DataValue): EditResult {
  const control = editorFor(attribute);
  if (control === null) return { error: 'this attribute is not editable' };
  const lanes = laneCount(attribute);
  if (lane < 0 || lane >= lanes) return { error: 'no such component' };
  if (lanes === 1) return { value };
  if (!Array.isArray(attribute.value) || attribute.value.length !== lanes) {
    return { error: 'the current value does not contain every component; refresh before editing' };
  }
  const whole = attribute.value.slice();
  whole[lane] = value;
  return { value: whole };
}

/**
 * Turn typed text into the value for one lane.
 *
 * Numbers are parsed HERE rather than sent as strings, because JSON has one number type
 * and the host's integer check rejects a fractional value. Sending "2" as a string would
 * make every numeric field fail with a type error instead of writing 2.
 *
 * @param attribute A row from `/prim`.
 * @param text What the user typed.
 */
export function parseTyped(attribute: Attribute, text: string): EditResult {
  const control = editorFor(attribute);
  if (control === null) return { error: 'this attribute is not editable' };
  if (control === 'text' || control === 'choice') return { value: String(text) };
  const trimmed = String(text).trim();
  if (control === 'toggle') {
    const lowered = trimmed.toLowerCase();
    if (['true', '1', 'yes', 'on'].includes(lowered)) return { value: true };
    if (['false', '0', 'no', 'off'].includes(lowered)) return { value: false };
    return { error: `${trimmed} is not true or false` };
  }
  // Number(''), which is 0, would write a value the user did not type after clearing a
  // field and tabbing away.
  if (trimmed === '') return { error: 'value is empty' };
  if (attribute.type_name === 'int64' || attribute.type_name === 'uint64') {
    if (!/^[+-]?\d+$/.test(trimmed)) return { error: 'enter a whole decimal integer' };
    const value = BigInt(trimmed);
    const unsigned = attribute.type_name === 'uint64';
    if (value < (unsigned ? 0n : -(1n << 63n)) || value > (unsigned ? (1n << 64n) - 1n : (1n << 63n) - 1n))
      return { error: `value is outside the ${attribute.type_name} range` };
    return {
      value:
        value >= BigInt(Number.MIN_SAFE_INTEGER) && value <= BigInt(Number.MAX_SAFE_INTEGER) ? Number(value) : value,
    };
  }
  const parsed = Number(trimmed);
  if (!Number.isFinite(parsed)) return { error: `${trimmed} is not a number` };
  if (WHOLE_KINDS.has(String(attribute.value_type)) && !Number.isInteger(parsed)) {
    return { error: `${trimmed} is not a whole number` };
  }
  if (attribute.value_type === 'unsigned_integer' && parsed < 0) {
    return { error: 'this value cannot be negative' };
  }
  return { value: parsed };
}

/**
 * The value a boolean row takes when toggled.
 *
 * Double-click toggles rather than opening an editor: there are two values, and typing
 * one of them would be slower than the gesture that sets it.
 *
 * @param attribute A row from `/prim`.
 * @param lane Zero-based lane index.
 * @returns The value to write.
 */
export function toggledValue(attribute: Attribute, lane = 0) {
  return !laneValue(attribute, lane);
}

/**
 * The message to show when a write fails.
 *
 * Map standard data-service errors to editing guidance.
 *
 * @param error A host error.
 * @returns A message for the status line.
 */
export function writeFailureText(error: unknown) {
  const code = errorCode(error);
  const details = error && typeof error === 'object' && 'details' in error ? error.details : null;
  const reason = details && typeof details === 'object' && 'reason' in details ? details.reason : null;
  if (code === 'PERMISSION_DENIED')
    return reason === 'read_only' ? 'this host serves the stage read-only' : 'this session may not edit that property';
  if (code === 'NOT_FOUND') return 'that prim or attribute is no longer in the stage; refresh the selection';
  if (code === 'UNAUTHENTICATED' || code === 'unknown_session' || code === 'no_session')
    return 'the editing session ended; reconnect before editing';
  if (code === 'INVALID_ARGUMENT') return `invalid property value: ${errorMessage(error)}`;
  if (code === 'PRECONDITION_FAILED') return `the edit cannot be applied yet: ${errorMessage(error)}`;
  if (code === 'WRITE_CONFLICT') return 'the edit conflicts with another write; refresh before retrying';
  if (code === 'NOT_SUPPORTED') return 'this host does not support that property edit';
  if (code === 'UNAVAILABLE') return 'the simulation is unavailable; wait for it to finish loading';
  if (code === 'TIMEOUT' || code === 'WRITE_UNCONFIRMED')
    return 'the edit could not be confirmed; refresh before retrying';
  return errorMessage(error);
}

/**
 * The classes a row carries, which is how its value is styled and driven.
 *
 * `locked` tracks the HOST'S `writable` flag, not the absence of an editor, and the two
 * are not the same thing: an array is writable and simply has no editor here yet. Greying
 * it would tell the user the host refuses something it would accept, and it would
 * contradict the lock icon beside the name -- which reads the same field. So the dimming,
 * the icon and the truth stay in agreement by construction.
 *
 * @param attribute A row from `/prim`.
 * @returns Space-joined classes for the row element.
 */
export function rowClasses(attribute: Attribute) {
  const classes = ['attr'];
  if (!attribute.writable) classes.push('locked');
  if (editorFor(attribute) !== null) classes.push('editable');
  return classes.join(' ');
}
