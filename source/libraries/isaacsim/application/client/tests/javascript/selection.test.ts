// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// The selection contract is read by three pieces of work that land separately -- the
// stage tree, the property inspector and viewport picking. These tests pin the semantics
// they are all coding against, so a change to one cannot quietly redefine it for the
// others. state.js and selection.js touch no DOM, so they run under plain node.

import { simulation } from '../helpers/host-fixtures.ts';
import { present } from '../helpers/assertions.ts';
import test from 'node:test';
import assert from 'node:assert/strict';

import * as state from '../../dist/renderer/state.js';
import * as selection from '../../dist/renderer/selection.js';

test('starts empty', () => {
  selection.clear();
  assert.deepEqual([...selection.get()], []);
  assert.equal(selection.active(), null);
});

test('the active prim is the last selected', () => {
  selection.set(['/World/A', '/World/B']);
  assert.equal(selection.active(), '/World/B');
});

test('duplicates collapse and order is preserved', () => {
  selection.set(['/World/A', '/World/B', '/World/A']);
  assert.deepEqual([...selection.get()], ['/World/A', '/World/B']);
});

test('empty and non-string paths are rejected', () => {
  // @ts-expect-error Exercise malformed input at the runtime boundary.
  selection.set(['/World/A', '', null, undefined, 42]);
  assert.deepEqual([...selection.get()], ['/World/A']);
});

test('re-selecting the same prims does not notify', () => {
  selection.set(['/World/A']);
  let notifications = 0;
  const stop = selection.subscribe(() => {
    notifications += 1;
  });
  notifications = 0; // discard the immediate replay
  selection.set(['/World/A']);
  assert.equal(notifications, 0, 'identical selection must not refetch properties');
  selection.set(['/World/B']);
  assert.equal(notifications, 1);
  stop();
});

test('a plain click replaces the selection', () => {
  selection.set(['/World/A', '/World/B']);
  selection.toggle('/World/C', false);
  assert.deepEqual([...selection.get()], ['/World/C']);
});

test('a plain click on the only selected prim deselects it', () => {
  selection.set(['/World/A']);
  selection.toggle('/World/A', false);
  assert.deepEqual([...selection.get()], []);
});

test('an additive click adds and removes within the selection', () => {
  selection.set(['/World/A']);
  selection.toggle('/World/B', true);
  assert.deepEqual([...selection.get()], ['/World/A', '/World/B']);
  selection.toggle('/World/A', true);
  assert.deepEqual([...selection.get()], ['/World/B']);
});

test('the published selection cannot be mutated by a pane', () => {
  selection.set(['/World/A']);
  assert.throws(() => {
    // @ts-expect-error Exercise malformed input at the runtime boundary.
    selection.get().push('/World/B');
  });
});

test('a subscriber that throws does not stop the others', () => {
  selection.clear();
  const seen: number[] = [];
  const stopBad = selection.subscribe(() => {
    throw new Error('pane is broken');
  });
  const stopGood = selection.subscribe((paths) => {
    seen.push(paths.length);
  });
  seen.length = 0;
  selection.set(['/World/A']);
  assert.deepEqual(seen, [1], 'a broken pane must not stall the poll loop');
  stopBad();
  stopGood();
});

test('unsubscribing stops delivery', () => {
  selection.clear();
  let notifications = 0;
  const stop = selection.subscribe(() => {
    notifications += 1;
  });
  stop();
  notifications = 0;
  selection.set(['/World/Z']);
  assert.equal(notifications, 0);
});

test('state.fail formats a host error with its code', () => {
  const error = Object.assign(new Error('no such session'), { code: 'unknown_session' });
  state.fail('connect', error);
  assert.equal(present(state.get('error')).message, 'connect: unknown_session: no such session');
  state.clearError('connect');
  assert.equal(state.get('error'), null);
});

test("a poll succeeding does not wipe another source's error", () => {
  // /state is polled several times a second. An unscoped clear there would erase a
  // refused navigation before the user could read it -- which is exactly what happened.
  state.report('camera', 'navigation is locked to /World/Cube');
  state.clearError('state');
  assert.equal(present(state.get('error')).message, 'navigation is locked to /World/Cube');
  state.clearError('camera');
  assert.equal(state.get('error'), null);
});

test('an unscoped clear still wipes everything, for disconnect', () => {
  state.report('camera', 'something');
  state.clearError();
  assert.equal(state.get('error'), null);
});

test('clearing when there is no error is harmless', () => {
  state.clearError('anything');
  assert.equal(state.get('error'), null);
});

test('a broken pane is reported, not just swallowed', () => {
  // Isolation must not mean invisibility: a ReferenceError mid-render leaves the part of
  // the pane drawn before the throw on screen, so it looks merely wrong rather than
  // broken. That cost real time once.
  state.clearError();
  const seen = [];
  const stopError = state.subscribe('error', (e) => seen.push(e));
  const stopBad = state.subscribe('sim', () => {
    throw new ReferenceError('nope');
  });
  state.set('sim', simulation({ run_state: 'stopped' }));
  const reported = state.get('error');
  assert.ok(reported, 'a throwing subscriber must surface somewhere the user can see');
  assert.equal(reported.source, 'ui');
  assert.match(reported.message, /sim pane failed/);
  assert.match(reported.message, /nope/);
  stopBad();
  stopError();
  state.clearError();
});

test('an error subscriber that throws does not recurse forever', () => {
  state.clearError();
  const stopBad = state.subscribe('error', () => {
    throw new Error('boom');
  });
  const stopAlso = state.subscribe('sim', () => {
    throw new Error('first');
  });
  state.set('sim', simulation()); // would recurse if reporting were unguarded
  stopBad();
  stopAlso();
  state.clearError();
  assert.ok(true, 'returned rather than blowing the stack');
});
