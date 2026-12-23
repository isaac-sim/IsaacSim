// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// When the stage pane's tree stops being true.
//
// The bug these pin: the tree was fetched once on connect, and a scene switch does not drop
// the session -- so after switching scenes the pane kept listing the previous scene's prims
// for as long as the app stayed open.

import { simulation } from '../helpers/host-fixtures.ts';
import type { SceneState } from '../../dist/renderer/contracts.js';
import { test } from 'node:test';
import assert from 'node:assert/strict';

import { treeAction, afterLoad, dropsSelection } from '../../dist/renderer/panes/stage.js';

const sim = (scene: SceneState) => simulation({ scene });
const TOWER = '/scenes/tower.usda';
const CUBE = '/scenes/falling_cube.usda';

test('a settled scene the pane has not loaded is fetched', () => {
  // Also the first load: on connect nothing is held, so the first poll carrying a path
  // is a reload like any other.
  assert.equal(treeAction(null, sim({ path: TOWER, loading: false, error: null })), 'reload');
});

test('a scene switch invalidates the tree', () => {
  // The defect. The session is unchanged across a switch, so this is the only signal.
  assert.equal(treeAction(TOWER, sim({ path: CUBE, loading: false, error: null })), 'reload');
});

test('the same scene is not refetched on every poll', () => {
  // /state polls 5x a second; re-walking an unchanged stage that often is pure cost.
  assert.equal(treeAction(TOWER, sim({ path: TOWER, loading: false, error: null })), 'keep');
});

test('the tree is dropped as soon as a switch starts, not when it finishes', () => {
  // A switch takes ~15 s. Prims from a world being torn down are not better than an empty
  // pane -- and they are selectable, which would point the property pane at prims that are
  // already gone.
  assert.equal(treeAction(TOWER, sim({ path: CUBE, loading: true, error: null })), 'clear');
});

test('clearing is idempotent across the polls of one switch', () => {
  // `clear` leaves the caller holding nothing, so the rest of the switch is quiet rather
  // than re-clearing and re-rendering 5x a second.
  assert.equal(treeAction(null, sim({ path: CUBE, loading: true, error: null })), 'keep');
});

test('a failed switch clears rather than reloading', () => {
  // A failed reopen leaves no world at all, so there is nothing to fetch and what is held
  // is certainly wrong.
  const failed = { path: CUBE, loading: false, error: 'RuntimeError: nope' };
  assert.equal(treeAction(TOWER, sim(failed)), 'clear');
  assert.equal(treeAction(null, sim(failed)), 'keep');
});

test('a poll without a scene block changes nothing', () => {
  // A host that cannot switch scenes reports no scene block; that is not a reason to throw
  // away a good tree.
  // @ts-expect-error A legacy host can omit its scene block at runtime.
  assert.equal(treeAction(TOWER, {}), 'keep');
  // @ts-expect-error Exercise an absent runtime state.
  assert.equal(treeAction(TOWER, undefined), 'keep');
  assert.equal(
    treeAction(
      TOWER,
      simulation({
        // @ts-expect-error Exercise a legacy host's absent scene block.
        scene: null,
      }),
    ),
    'keep',
  );
});

test('a scene block with no path yet is not a reload', () => {
  // @ts-expect-error Exercise malformed input at the runtime boundary.
  assert.equal(treeAction(TOWER, sim({ path: null, loading: false, error: null })), 'keep');
});

// The retry. These pin the second half of the same bug: `treeAction` was right about WHEN
// to reload, and the pane still went empty on every scene switch, because nothing said
// what to do when that reload FAILED. The host answers stage.readHierarchy() with 500 "stage is
// momentarily unavailable and has not been observed yet" for about a second AFTER /state
// reports the switch settled -- measured against the running host, three failures at
// ~0.2s, ~0.5s and ~0.8s past the settle, succeeding at ~1.1s. The pane made exactly one
// fetch, in that window, and recorded the scene as loaded before making it.

test('a pane holding nothing keeps asking, so a failed load is retried', () => {
  // The defect. reload() set loadedScene before fetching, so after the fetch failed every
  // later poll matched `scene.path === loadedScene` and returned 'keep' -- the pane stayed
  // empty for the life of the scene. Holding nothing has to keep meaning "ask again".
  assert.equal(
    treeAction(null, sim({ path: CUBE, loading: false, error: null }), { now: 5_000, retryAt: 0 }),
    'reload',
  );
});

test('the retry waits out the gap instead of firing on every poll', () => {
  // /state polls 5x a second. A host that cannot answer yet must not be asked 5x a second.
  assert.equal(
    treeAction(null, sim({ path: CUBE, loading: false, error: null }), { now: 5_000, retryAt: 5_400 }),
    'keep',
  );
});

test('the retry fires once the gap has passed', () => {
  assert.equal(
    treeAction(null, sim({ path: CUBE, loading: false, error: null }), { now: 5_400, retryAt: 5_400 }),
    'reload',
  );
});

test('a genuine switch is not held up by a stale retry clock', () => {
  // The clock belongs to the tree it was set for; forget() drops both together. If a
  // switch could inherit one, the new scene would sit unfetched for no reason.
  assert.equal(treeAction(TOWER, sim({ path: CUBE, loading: false, error: null }), { now: 0, retryAt: 0 }), 'reload');
});

test('the clock is optional, so a caller with no failure to remember is unaffected', () => {
  assert.equal(treeAction(null, sim({ path: CUBE, loading: false, error: null })), 'reload');
  assert.equal(treeAction(CUBE, sim({ path: CUBE, loading: false, error: null })), 'keep');
});

// What a load's outcome means. This is the half that was inside mount(), behind a DOM,
// and therefore untested -- which is how the pane could go empty on every scene switch
// with `treeAction` fully covered and green.

test('a scene is recorded as loaded only once a tree is actually in hand', () => {
  assert.deepEqual(afterLoad(CUBE, true, 5_000), { loadedScene: CUBE, retryAt: 0 });
});

test('a failed load records nothing, so the pane is asked again', () => {
  // The defect, stated directly: the scene was recorded as loaded whether or not the
  // fetch returned a tree. With it recorded, `treeAction` answered 'keep' from then on
  // and the pane held an empty tree for the life of the scene.
  const { loadedScene } = afterLoad(CUBE, false, 5_000);
  assert.equal(loadedScene, null, 'a failed load must not count as loaded');
});

test('a failed load sets the deadline the retry waits on', () => {
  assert.deepEqual(afterLoad(CUBE, false, 5_000), { loadedScene: null, retryAt: 5_400 });
});

test('a success clears a deadline left by an earlier failure', () => {
  // Otherwise the switch after a recovered one would sit unfetched for the gap.
  assert.equal(afterLoad(CUBE, true, 5_000).retryAt, 0);
});

test('afterLoad and treeAction agree: a failed load leads back to a reload', () => {
  // The two halves have to compose, which is the property neither covered alone.
  const settled = sim({ path: CUBE, loading: false, error: null });
  const { loadedScene, retryAt } = afterLoad(CUBE, false, 5_000);
  assert.equal(treeAction(loadedScene, settled, { now: 5_000, retryAt }), 'keep');
  assert.equal(treeAction(loadedScene, settled, { now: 5_400, retryAt }), 'reload');
});

// Overlapping loads. /state polls 5x a second and a load takes a round trip, so the polls
// that land DURING one all saw "holding nothing, path settled" and started another. Each
// re-entered forget(), which clears the in-flight guard, so the guard could not stop them
// either: two fetches ran and absorb() merged both scenes' prims into one tree.

test('a load already in flight is not started again', () => {
  // The defect. Without the third state this returns 'reload' and the pane fetches twice.
  const settled = sim({ path: CUBE, loading: false, error: null });
  assert.equal(treeAction(null, settled, { now: 1000, retryAt: 0, loading: true }), 'keep');
});

test('the same poll starts a load when nothing is in flight', () => {
  const settled = sim({ path: CUBE, loading: false, error: null });
  assert.equal(treeAction(null, settled, { now: 1000, retryAt: 0, loading: false }), 'reload');
});

test('a scene switch during a load still clears the held tree', () => {
  // Being mid-load must not make the pane keep prims from a world being torn down --
  // that is the bug this whole function was written for, and it outranks the new guard.
  assert.equal(treeAction(TOWER, sim({ path: CUBE, loading: true, error: null }), { loading: true }), 'clear');
});

test('in-flight defaults to false, so existing callers are unaffected', () => {
  assert.equal(treeAction(null, sim({ path: CUBE, loading: false, error: null })), 'reload');
});

// The selection across a world replacement. Stop and reset build a new world of the same scene, and the host
// keeps the selection through them; the pane used to clear it on every replacement, which also removed the
// viewport outline until the user selected the prim again.

test('Stop of the same scene keeps the selection, mid-reset and after', () => {
  assert.equal(
    dropsSelection(CUBE, simulation({ resetting: true, scene: { path: CUBE, loading: false, error: null } })),
    false,
  );
  assert.equal(dropsSelection(CUBE, sim({ path: CUBE, loading: true, error: null })), false);
  assert.equal(dropsSelection(CUBE, sim({ path: CUBE, loading: false, error: null })), false);
});

test('a different scene drops the selection', () => {
  assert.equal(dropsSelection(TOWER, sim({ path: CUBE, loading: true, error: null })), true);
  assert.equal(dropsSelection(TOWER, sim({ path: CUBE, loading: false, error: null })), true);
});

test('a scene that failed to open drops the selection', () => {
  assert.equal(dropsSelection(CUBE, sim({ path: CUBE, loading: false, error: 'RuntimeError: nope' })), true);
});

test('preselection that no scene has loaded yet is kept', () => {
  assert.equal(dropsSelection(null, sim({ path: CUBE, loading: false, error: null })), false);
  assert.equal(dropsSelection(null, sim({ path: CUBE, loading: true, error: null })), false);
});

test('a poll without a scene block keeps the selection', () => {
  // @ts-expect-error A legacy host can omit its scene block at runtime.
  assert.equal(dropsSelection(CUBE, {}), false);
  // @ts-expect-error Exercise an absent runtime state.
  assert.equal(dropsSelection(CUBE, undefined), false);
});
