// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// Which attributes get an editor, and what a typed value means.
//
// The host re-reads the property shape and re-checks writability on every write, so
// nothing here is a security boundary -- a mistake in this file is a missing or broken
// editor, never a bad write. What it IS responsible for is not sending the host something
// the user did not type: an empty box parsed as 0, "1px" parsed as 1, or a string "2"
// where JSON needs a number.

import { editValue, editError, present } from '../helpers/assertions.ts';
import { attribute } from '../helpers/host-fixtures.ts';
import type { Attribute } from '../../dist/renderer/api-contracts.js';
import { test } from 'node:test';
import assert from 'node:assert/strict';
import { sharedValues } from '../../dist/renderer/property-values.js';

import {
  SCRUB_THRESHOLD_PX,
  allowedTokens,
  editorFor,
  laneCount,
  laneValue,
  parseTyped,
  rowClasses,
  scrubOffset,
  scrubStep,
  scrubValue,
  scrubbable,
  toggledValue,
  withLane,
  writeFailureText,
} from '../../dist/renderer/panes/property-edit.js';

const attr = (over: Partial<Attribute> = {}) => attribute({ name: 'size', value: 1.5, ...over });

test('a writable scalar gets an editor', () => {
  assert.equal(editorFor(attr()), 'number');
  assert.equal(editorFor(attr({ value_type: 'boolean' })), 'toggle');
  assert.equal(editorFor(attr({ value_type: 'token' })), 'text');
});

test('a non-writable attribute gets none', () => {
  // The lock marker keeps showing; what goes away is the input.
  assert.equal(editorFor(attr({ writable: false })), null);
});

test('an unreadable row gets no editor', () => {
  assert.equal(editorFor(attr({ readable: false })), null);
});

test('an array gets none, for now', () => {
  // Deliberate client gap: an array editor is add/remove/reorder, and a text box holding
  // a thousand values would be worse than nothing. The host accepts array writes, so
  // closing this needs no protocol change.
  assert.equal(editorFor(attr({ is_array: true })), null);
});

test('matrices do not expose unsupported component editors', () => {
  assert.equal(editorFor(attr({ type_name: 'matrix4d', lanes: 16 })), null);
});

test('a kind the stage cannot write gets none', () => {
  assert.equal(editorFor(attr({ value_type: 'asset' })), null);
});

test('lanes decide how many inputs a row has', () => {
  assert.equal(laneCount(attr()), 1);
  assert.equal(laneCount(attr({ lanes: 3 })), 3);
  // A host that cannot say falls back to one box rather than none.
  assert.equal(laneCount(attr({ lanes: 0 })), 1);
});

test('standard write errors provide editing guidance', () => {
  assert.match(writeFailureText({ code: 'PERMISSION_DENIED', details: { reason: 'read_only' } }), /read-only/);
  assert.match(writeFailureText({ code: 'PERMISSION_DENIED' }), /may not edit/);
  assert.match(writeFailureText({ code: 'NOT_FOUND' }), /no longer/);
  assert.match(writeFailureText({ code: 'UNAUTHENTICATED' }), /reconnect/);
  assert.match(
    writeFailureText({ code: 'INVALID_ARGUMENT', message: 'wrong shape' }),
    /invalid property value: wrong shape/,
  );
  assert.match(
    writeFailureText({ code: 'PRECONDITION_FAILED', message: 'Finish the gesture' }),
    /cannot be applied yet: Finish/,
  );
  assert.match(writeFailureText({ code: 'WRITE_CONFLICT' }), /conflicts/);
  assert.match(writeFailureText({ code: 'NOT_SUPPORTED' }), /does not support/);
  assert.match(writeFailureText({ code: 'UNAVAILABLE' }), /unavailable/);
  assert.match(writeFailureText({ code: 'TIMEOUT' }), /could not be confirmed/);
  assert.equal(writeFailureText({ message: 'boom' }), 'boom');
});

test('typed 64-bit integers retain every decimal digit', () => {
  const signed = attr({ type_name: 'int64', value_type: 'integer' });
  const unsigned = attr({ type_name: 'uint64', value_type: 'unsigned_integer' });
  assert.deepEqual(parseTyped(signed, '9007199254740993'), { value: 9007199254740993n });
  assert.deepEqual(parseTyped(signed, '-9223372036854775808'), { value: -9223372036854775808n });
  assert.deepEqual(parseTyped(unsigned, '18446744073709551615'), { value: 18446744073709551615n });
  assert.ok('error' in parseTyped(signed, '9223372036854775808'));
  assert.ok('error' in parseTyped(unsigned, '-1'));
  assert.ok('error' in parseTyped(signed, '2.5'));
  assert.equal(scrubbable(attr({ type_name: 'int64', value_type: 'integer', value: '9007199254740993' })), false);
});

// -- the two gestures ---------------------------------------------------------

test('only numbers can be scrubbed', () => {
  // Dragging a token sideways means nothing, and dragging a boolean would be a toggle
  // with extra steps.
  assert.equal(scrubbable(attr()), true);
  assert.equal(scrubbable(attr({ value_type: 'token' })), false);
  assert.equal(scrubbable(attr({ value_type: 'boolean' })), false);
  assert.equal(scrubbable(attr({ writable: false })), false);
});

test('a whole-number kind steps by at least one', () => {
  // A scrub moving an integer by 0.01 would look frozen for a hundred pixels then jump.
  assert.equal(scrubStep(attr({ value_type: 'integer' })), 1);
  assert.equal(scrubStep(attr({ value_type: 'integer' }), { ctrlKey: true }), 1);
  assert.ok(scrubStep(attr()) < 1);
});

test('modifiers make a drag coarser or finer', () => {
  const base = scrubStep(attr());
  assert.ok(scrubStep(attr(), { shiftKey: true }) > base);
  assert.ok(scrubStep(attr(), { ctrlKey: true }) < base);
  assert.ok(scrubStep(attr(), { altKey: true }) < base);
});

test('right increases and left decreases', () => {
  const row = attr({ value: 10 });
  assert.ok(scrubValue(10, 100, row) > 10);
  assert.ok(scrubValue(10, -100, row) < 10);
});

test('a drag is measured from where it started, not the last frame', () => {
  // A drag that wanders out and back must return to where it began rather than
  // accumulate rounding error.
  const row = attr({ value: 2 });
  assert.equal(scrubValue(2, 0, row), 2);
  assert.equal(scrubValue(2, 50, row), scrubValue(2, 50, row));
});

test('a scrubbed float does not accumulate float noise', () => {
  // 0.1 * 3 is 0.30000000000000004, which reads as broken in an inspector.
  const value = scrubValue(0, 30, attr());
  assert.equal(String(value).length < 8, true, `${value} should be short`);
});

test('an unsigned value is clamped at zero rather than sent negative', () => {
  // Overshooting a scrub is a gesture running past the end, not a request to write -1,
  // and the host would refuse it.
  assert.equal(scrubValue(2, -500, attr({ value_type: 'unsigned_integer', value: 2 })), 0);
});

test('an integer scrub lands on a whole number', () => {
  const value = scrubValue(4, 7, attr({ value_type: 'integer', value: 4 }));
  assert.ok(Number.isInteger(value));
});

test('typing parses numbers and refuses what is not one', () => {
  assert.deepEqual(parseTyped(attr(), '2'), { value: 2 });
  assert.equal(typeof editValue(parseTyped(attr(), '2')), 'number');
  assert.ok(editError(parseTyped(attr(), ''))); // Number('') is 0
  assert.match(editError(parseTyped(attr(), '1px')), /1px/);
});

test('typing refuses a fraction where the schema wants a whole number', () => {
  assert.ok(editError(parseTyped(attr({ value_type: 'integer' }), '2.5')));
  assert.ok(editError(parseTyped(attr({ value_type: 'unsigned_integer' }), '-1')));
});

test('text is passed through unparsed', () => {
  // A token that looks like a number is still a token; parsing it would change what the
  // user typed into something the schema does not accept.
  assert.equal(editValue(parseTyped(attr({ value_type: 'token' }), '12')), '12');
});

test('a boolean can still be typed, and toggles on double-click', () => {
  assert.equal(editValue(parseTyped(attr({ value_type: 'boolean' }), 'true')), true);
  assert.equal(editValue(parseTyped(attr({ value_type: 'boolean' }), 'off')), false);
  assert.ok(editError(parseTyped(attr({ value_type: 'boolean' }), 'maybe')));
  assert.equal(toggledValue(attr({ value_type: 'boolean', value: false })), true);
});

test('one lane changes and the rest are carried unchanged', () => {
  // The host takes a whole value, not a delta: a partial write would have to decide what
  // the untouched components are, and the only right answer is what they already were.
  const row = attr({ lanes: 3, value: [1, 2, 3] });
  assert.deepEqual(editValue(withLane(row, 1, 9)), [1, 9, 3]);
  assert.deepEqual(editValue(withLane(attr(), 0, 5)), 5);
  assert.ok(editError(withLane(row, 7, 1)));
});

test('a lane reads its own current value', () => {
  assert.equal(laneValue(attr({ lanes: 3, value: [1, 2, 3] }), 2), 3);
  assert.equal(laneValue(attr({ value: 1.5 })), 1.5);
  assert.equal(laneValue(attr({ value: null })), null);
});

test('an uneditable row refuses both gestures', () => {
  assert.ok(editError(parseTyped(attr({ writable: false }), '1')));
  assert.ok(editError(withLane(attr({ writable: false }), 0, 1)));
});

test('a short press is a click, not a scrub', () => {
  // The left button is also how you click and how you begin a double-click. Without the
  // threshold every click would write a value nobody asked to change.
  assert.equal(scrubOffset(0), 0);
  assert.equal(scrubOffset(SCRUB_THRESHOLD_PX - 1), 0);
  assert.equal(scrubOffset(-(SCRUB_THRESHOLD_PX - 1)), 0);
});

test('past the threshold the value does not jump by the threshold', () => {
  // Measured from where the drag was recognised, not from the press, so the number moves
  // smoothly out of the dead zone instead of snapping.
  assert.equal(scrubOffset(SCRUB_THRESHOLD_PX), 0);
  assert.equal(scrubOffset(SCRUB_THRESHOLD_PX + 10), 10);
  assert.equal(scrubOffset(-(SCRUB_THRESHOLD_PX + 10)), -10);
});

test('a drag that returns to where it began writes nothing', () => {
  // scrubValue is computed from the base, so coming back gives the base again and the
  // pane can skip the write entirely.
  const row = attr({ value: 5 });
  assert.equal(scrubValue(5, scrubOffset(0), row), 5);
});

// -- how a row is marked --------------------------------------------------------

test('a non-writable row is marked locked, so its value greys out', () => {
  const classes = rowClasses(attr({ writable: false }));
  assert.match(classes, /\blocked\b/);
  assert.doesNotMatch(classes, /\beditable\b/);
});

test('a writable row is not greyed', () => {
  const classes = rowClasses(attr());
  assert.doesNotMatch(classes, /\blocked\b/);
  assert.match(classes, /\beditable\b/);
});

test('a writable row with no editor yet is still not greyed', () => {
  // The distinction that matters. An array IS writable -- the host accepts array writes --
  // there is simply no editor here yet. Greying it would say the host refuses something it
  // would accept, and would contradict the lock icon, which reads the same field.
  const classes = rowClasses(attr({ is_array: true }));
  assert.doesNotMatch(classes, /\blocked\b/);
  assert.doesNotMatch(classes, /\beditable\b/);
});

test('a mixed selection is not greyed either', () => {
  // Nothing is locked; there is just no single value to edit from.
  assert.doesNotMatch(rowClasses(attr({ ambiguous: true })), /\blocked\b/);
});

test('the lock class and the lock icon read the same field', () => {
  // Both come from `writable`, so they cannot disagree on screen.
  for (const writable of [true, false]) {
    assert.equal(/\blocked\b/.test(rowClasses(attr({ writable }))), !writable);
  }
});

// -- tokens with a known set ----------------------------------------------------
//
// The SDK publishes no allowed values and nothing validates a write: `visibility =
// "banana"` was measured being accepted with `lifecycle: applied` and read back verbatim.
// This list is ours, not the schema's, which is why it is small and why an unlisted token
// still gets a text box.

test('a token we know the values of becomes a chooser', () => {
  assert.equal(editorFor(attr({ name: 'visibility', value_type: 'token', value: 'inherited' })), 'choice');
  assert.deepEqual(allowedTokens(attr({ name: 'visibility', value: 'inherited' })), ['inherited', 'invisible']);
});

test('a token we do not know stays free text', () => {
  // Being unable to type a valid value would be worse than being able to type an invalid
  // one, so an unlisted token is not refused an editor.
  assert.equal(editorFor(attr({ name: 'omni:something', value_type: 'token' })), 'text');
  assert.equal(allowedTokens(attr({ name: 'omni:something' })), null);
});

test('a value already outside the schema is kept in the list', () => {
  // A stage can already hold one -- "banana" got in. A chooser that omitted it would
  // rewrite that value the moment the list was opened and closed again.
  const values = allowedTokens(attr({ name: 'visibility', value: 'banana' }));
  assert.ok(present(values).includes('banana'));
  assert.ok(present(values).includes('inherited'));
});

test('a property sharing a known name but not a token kind is not a chooser', () => {
  // Matched on name, so the kind has to be checked or a numeric `purpose` would be
  // offered a list of strings.
  assert.equal(editorFor(attr({ name: 'purpose', value_type: 'number', value: 1 })), 'number');
});

test('a chooser still parses its value as text', () => {
  assert.deepEqual(parseTyped(attr({ name: 'visibility', value_type: 'token' }), 'invisible'), { value: 'invisible' });
});

test('a chooser is not scrubbable', () => {
  assert.equal(scrubbable(attr({ name: 'visibility', value_type: 'token' })), false);
});

test('compatible shared mixed properties can be typed but are not scrubbed from an arbitrary value', () => {
  const row = attr({ ambiguous: true });
  assert.equal(editorFor(row), 'number');
  assert.deepEqual(parseTyped(row, '10'), { value: 10 });
  assert.equal(scrubbable(row), false);
  assert.equal(editorFor({ ...row, compatible: false }), null);
  assert.equal(editorFor({ ...row, writable: false }), null);
});

test('shared vectors report mixedness independently for each component', () => {
  assert.deepEqual(
    sharedValues(
      [
        [1, 2, 3],
        [1, 5, 3],
      ],
      3,
    ),
    {
      value: [1, 2, 3],
      readable: true,
      ambiguous: true,
      mixed_lanes: [false, true, false],
    },
  );
  assert.equal(sharedValues([false, undefined]).readable, false);
});

test('shared token choices use the hosts intersection without adding the first prim value', () => {
  const row = attr({ value_type: 'token', value: 'a', allowed_values: ['b', 'c'] });
  assert.deepEqual(allowedTokens(row), ['b', 'c']);
});
