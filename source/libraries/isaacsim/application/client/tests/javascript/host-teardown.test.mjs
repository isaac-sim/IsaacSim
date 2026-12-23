// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// Tearing down the host tree. The bug these pin: the examples runner's `run` launches the real host
// as a further child and does not forward signals, so signalling only the direct child left
// a host holding port 8214 after every window close.
//
// Driven with a fake process table rather than real processes -- the real ones take a GPU
// and 40 s of shader compilation to start.

import { test } from 'node:test';
import assert from 'node:assert/strict';

import teardown from '../../dist/electron/host-teardown.cjs';

const { stopProcessTree, groupAlive, hasExited } = teardown;

/**
 * A fake process table shaped like the real tree:
 *
 *     pid 100 (launcher, group leader)  ->  pid 101 (host, same group)
 *
 * `kill` mimics POSIX: a negative pid signals the group, a positive pid one process.
 */
function makeTable({ stubborn = false, unkillable = false } = {}) {
  const table = {
    alive: new Map([[100, { pgid: 100 }], [101, { pgid: 100 }]]),
    signals: [],
    taskkills: [],
  };
  table.kill = (pid, signal) => {
    table.signals.push([pid, signal]);
    const targets = pid < 0
      ? [...table.alive].filter(([, p]) => p.pgid === -pid).map(([id]) => id)
      : (table.alive.has(pid) ? [pid] : []);
    if (targets.length === 0) {
      const error = new Error('no such process');
      error.code = 'ESRCH';
      throw error;
    }
    if (signal === 0) return;
    // SIGTERM is a request; a stubborn host ignores it. SIGKILL is not, unless we are
    // modelling the case where even that fails to clear it.
    if (signal === 'SIGTERM' && stubborn) return;
    if (signal === 'SIGKILL' && unkillable) return;
    for (const id of targets) table.alive.delete(id);
  };
  return table;
}

/** Injections that make the clock instant, so a 5 s grace period costs no wall time. */
function deps(table, extra = {}) {
  let clock = 0;
  return {
    platform: 'linux',
    kill: table.kill,
    spawn: (cmd, args) => { table.taskkills.push([cmd, ...args]); },
    now: () => clock,
    sleep: async (ms) => { clock += ms; },
    graceMs: 5000,
    killGraceMs: 2000,
    pollMs: 100,
    ...extra,
  };
}

const child = (pid = 100) => ({ pid, exitCode: null, signalCode: null });

test('the whole process group is signalled, not just the child Electron spawned', async () => {
  // The actual defect: `kill(100)` leaves pid 101 -- the host holding the port -- running.
  const table = makeTable();
  const outcome = await stopProcessTree(child(), deps(table));

  assert.equal(outcome, 'terminated');
  assert.deepEqual(table.signals.filter(([, s]) => s === 'SIGTERM'), [[-100, 'SIGTERM']]);
  assert.equal(table.alive.has(101), false, 'the host must not survive the launcher');
  assert.equal(table.alive.size, 0);
});

test('SIGTERM comes first so the host can release the GPU', async () => {
  const table = makeTable();
  await stopProcessTree(child(), deps(table));
  const delivered = table.signals.filter(([, s]) => s !== 0).map(([, s]) => s);
  assert.deepEqual(delivered, ['SIGTERM'], 'SIGKILL must not be used on a cooperative host');
});

test('a host that ignores SIGTERM is escalated to SIGKILL', async () => {
  const table = makeTable({ stubborn: true });
  const outcome = await stopProcessTree(child(), deps(table));

  assert.equal(outcome, 'killed');
  assert.deepEqual(table.signals.filter(([, s]) => s !== 0).map(([, s]) => s),
                   ['SIGTERM', 'SIGKILL']);
  assert.equal(table.alive.size, 0);
});

test('escalation waits out the full grace period first', async () => {
  // The old code escalated on `child.killed`, which Node sets when a signal is SENT. That
  // is true immediately, so the fallback fired against a host still shutting down --
  // or, as written, never fired at all.
  const table = makeTable({ stubborn: true });
  let clock = 0;
  const sleeps = [];
  await stopProcessTree(child(), deps(table, {
    now: () => clock,
    sleep: async (ms) => { sleeps.push(ms); clock += ms; },
  }));
  const beforeKill = sleeps.reduce((a, b) => a + b, 0);
  assert.ok(beforeKill >= 5000, `waited only ${beforeKill}ms before escalating`);
});

test('a tree that survives SIGKILL is reported, not passed off as a clean shutdown', async () => {
  // Reporting success here is how the next launch fails on a bound port with no explanation.
  const table = makeTable({ stubborn: true, unkillable: true });
  assert.equal(await stopProcessTree(child(), deps(table)), 'survived');
});

test('an already-dead tree is not an error', async () => {
  const table = makeTable();
  table.alive.clear();
  assert.equal(await stopProcessTree(child(), deps(table)), 'already-gone');
});

test('a child that never started is not an error', async () => {
  assert.equal(await stopProcessTree(null), 'already-gone');
  assert.equal(await stopProcessTree({ pid: undefined }), 'already-gone');
});

test('resolution waits for the tree, not for the launcher', async () => {
  // The launcher exits first and the host is still releasing the GPU behind it. Resolving
  // there would let app.quit() take the escalation away before the host had left.
  const table = makeTable();
  const launcher = child();
  table.kill = ((original) => (pid, signal) => {
    if (signal === 'SIGTERM') {
      table.signals.push([pid, signal]);
      table.alive.delete(100);          // launcher goes immediately
      launcher.exitCode = 0;
      setTimeout(() => table.alive.delete(101), 0);   // host lingers
      return;
    }
    return original(pid, signal);
  })(table.kill);

  const outcome = await stopProcessTree(launcher, deps(table, {
    sleep: (ms) => new Promise((resolve) => setTimeout(resolve, Math.min(ms, 1))),
    now: () => Date.now(),
  }));
  assert.equal(outcome, 'terminated');
  assert.equal(table.alive.size, 0, 'must not resolve while the host is still up');
});

test('Windows has no process groups, so the tree is walked with taskkill', async () => {
  const table = makeTable();
  const winChild = child();
  const outcome = await stopProcessTree(winChild, deps(table, {
    platform: 'win32',
    spawn: (cmd, args) => { table.taskkills.push([cmd, ...args]); winChild.exitCode = 0; },
  }));

  assert.equal(outcome, 'terminated');
  assert.deepEqual(table.taskkills, [['taskkill', '/pid', '100', '/T', '/F']]);
  assert.equal(table.signals.length, 0, 'no POSIX group signals on Windows');
});

test('Windows retained host PIDs are probed after taskkill completes', async () => {
  let alive = true;
  const taskkills = [];
  const outcome = await stopProcessTree(12345, {
    platform: 'win32',
    kill: (pid, value) => {
      assert.equal(pid, 12345);
      assert.equal(value, 0);
      if (!alive) throw Object.assign(new Error('gone'), { code: 'ESRCH' });
      return true;
    },
    spawn: (command, args) => {
      taskkills.push([command, ...args]);
      alive = false;
    },
  });
  assert.equal(outcome, 'terminated');
  assert.deepEqual(taskkills, [['taskkill', '/pid', '12345', '/T', '/F']]);
});

test('Windows skips taskkill for an absent retained host PID', async () => {
  const outcome = await stopProcessTree(12345, {
    platform: 'win32',
    kill: (pid, value) => {
      assert.equal(pid, 12345);
      assert.equal(value, 0);
      throw Object.assign(new Error('gone'), { code: 'ESRCH' });
    },
    spawn: () => assert.fail('an absent retained PID must not be passed to taskkill'),
  });
  assert.equal(outcome, 'already-gone');
});

test('groupAlive treats a group we may not signal as alive', () => {
  // EPERM means it is there and not ours. Calling that "gone" would have us quit while it
  // still holds the port.
  const eperm = () => { const e = new Error('denied'); e.code = 'EPERM'; throw e; };
  const esrch = () => { const e = new Error('gone'); e.code = 'ESRCH'; throw e; };
  assert.equal(groupAlive(100, { kill: eperm }), true);
  assert.equal(groupAlive(100, { kill: esrch }), false);
  assert.equal(groupAlive(100, { kill: () => {} }), true);
});

test('hasExited reads a real exit, not a sent signal', () => {
  assert.equal(hasExited({ exitCode: null, signalCode: null }), false);
  assert.equal(hasExited({ exitCode: 0, signalCode: null }), true);
  assert.equal(hasExited({ exitCode: null, signalCode: 'SIGTERM' }), true);
});

// -- Windows has no process groups, and the launcher exits first --------------
//
// `alive` on win32 can only ask whether the LAUNCHER exited, and it exits while host.py
// is still serving behind it -- the reparenting this module's header documents. Trusting
// it returned 'already-gone' without issuing a taskkill at all, leaving the orphan
// holding the port: the exact leak the POSIX path avoids by signalling the group.

test('windows signals the tree even when the launcher has already exited', () => {
  const spawned = [];
  const child = { pid: 4321, exitCode: 0, signalCode: null };   // launcher already gone
  const deps = {
    platform: 'win32',
    spawn: (cmd, args) => { spawned.push([cmd, ...args]); return { on() {} }; },
    kill: () => { throw new Error('kill must not be used on win32'); },
    sleep: async () => {},
  };
  stopProcessTree(child, deps);
  assert.equal(spawned.length, 1, 'taskkill was issued despite the launcher being gone');
  assert.deepEqual(spawned[0], ['taskkill', '/pid', '4321', '/T', '/F']);
});

test('a missing taskkill does not throw while the app is quitting', () => {
  // An unhandled 'error' event would crash the main process on the way out.
  let handler = null;
  const deps = {
    platform: 'win32',
    spawn: () => ({ on: (event, fn) => { if (event === 'error') handler = fn; } }),
    kill: () => {},
    sleep: async () => {},
  };
  stopProcessTree({ pid: 99, exitCode: null, signalCode: null }, deps);
  assert.equal(typeof handler, 'function', 'an error listener is attached');
  assert.doesNotThrow(() => handler(new Error('spawn taskkill ENOENT')));
});
