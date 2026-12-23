// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// The poll loop's decisions: when to reconnect, when to republish capabilities, and when
// a scene switch has begun or ended. The decisions are pure; only the awaiting around them
// is not. These pin the decisions.

import { test } from 'node:test';
import assert from 'node:assert/strict';

import {
  pollDecision,
  sceneSwitchFinished,
  sceneSwitchStarted,
  supervisionAction,
} from '../../dist/renderer/poll-policy.js';

// -- what one /state payload asks for -----------------------------------------

test('a steady host asks for nothing', () => {
  assert.deepEqual(pollDecision({ loading: false, seenLoading: false }), {
    announceScene: false,
    republish: false,
    missedSwitch: false,
  });
});

test('the start of a switch is announced but does not republish', () => {
  // Capabilities are worth re-reading when the new world EXISTS, not while it is loading.
  assert.deepEqual(pollDecision({ loading: true, seenLoading: false }), {
    announceScene: true,
    republish: false,
    missedSwitch: false,
  });
});

test('the end of a switch both announces and republishes', () => {
  assert.deepEqual(pollDecision({ loading: false, seenLoading: true }), {
    announceScene: true,
    republish: true,
    missedSwitch: false,
  });
});

test('a switch still running does not re-announce five times a second', () => {
  assert.equal(pollDecision({ loading: true, seenLoading: true }).announceScene, false);
});

// -- scene switch edges -------------------------------------------------------

test('the END of a switch is the moment to rebind', () => {
  assert.equal(sceneSwitchFinished(false, true), true);
  assert.equal(sceneSwitchFinished(true, true), false);
  assert.equal(sceneSwitchFinished(true, false), false);
  assert.equal(sceneSwitchFinished(false, false), false);
  assert.equal(sceneSwitchFinished(false, null), false, 'the first poll is not a switch');
});

test('the START of a switch is the moment to stop showing pixels', () => {
  assert.equal(sceneSwitchStarted(true, false), true);
  assert.equal(sceneSwitchStarted(true, true), false);
  assert.equal(sceneSwitchStarted(false, true), false);
  assert.equal(sceneSwitchStarted(false, false), false);
  assert.equal(sceneSwitchStarted(true, null), true, 'connecting during a switch counts');
});

test('the two halves never both fire on one poll', () => {
  for (const loading of [true, false]) {
    for (const seen of [true, false, null]) {
      assert.ok(
        !(sceneSwitchStarted(loading, seen) && sceneSwitchFinished(loading, seen)),
        `both fired for loading=${loading} seen=${seen}`,
      );
    }
  }
});

// -- supervision --------------------------------------------------------------

test('ready opens a session, once', () => {
  assert.equal(supervisionAction('ready', { configured: true, polling: false }), 'open');
  assert.equal(supervisionAction('ready', { configured: true, polling: true }), 'ignore');
});

test('anything but ready closes it', () => {
  // Deliberate asymmetry, and the reason startupLabel refuses to reopen the door once
  // startup has settled: a late `first_frame` marker walked the status backwards, and the
  // client closed a session on a working host.
  for (const status of ['starting', 'failed', 'stopped', '']) {
    assert.equal(
      supervisionAction(status, { configured: true, polling: true }),
      'close',
      `${status} should have closed the session`,
    );
    assert.equal(supervisionAction(status, { configured: true, polling: false }), 'ignore');
  }
});

test('nothing happens before the URL is known', () => {
  assert.equal(supervisionAction('ready', { configured: false, polling: false }), 'ignore');
  assert.equal(supervisionAction('failed', { configured: false, polling: true }), 'ignore');
});

test('a scene replaced between polls still refreshes viewport bindings', () => {
  assert.deepEqual(pollDecision({ loading: false, seenLoading: false, generation: 2, seenGeneration: 1 }), {
    announceScene: true,
    republish: true,
    missedSwitch: true,
  });
  assert.equal(pollDecision({ loading: true, seenLoading: true, generation: 2, seenGeneration: 1 }).republish, false);
  assert.equal(pollDecision({ loading: false, seenLoading: false, generation: 2, seenGeneration: 2 }).republish, false);
});
