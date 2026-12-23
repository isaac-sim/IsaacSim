// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import { spawn } from 'node:child_process';
import type { ChildProcess } from 'node:child_process';
type ChildStatus = Pick<ChildProcess, 'pid' | 'exitCode' | 'signalCode'>;
type ProcessDependencies = ReturnType<typeof defaultDeps>;
//
// Killing the host means killing a process TREE, not a process.
//
// The examples runner's `run` does not exec the host -- it launches it as its own child
// (`subprocess.run`) and waits. So the thing Electron spawns is the
// launcher, and the thing that holds port 8214, the GPU context and the ovrtx renderer is
// its child, one level further down:
//
//     electron -> python3 source/cli/_run.py run ... -> python3 host.py --serve
//
// Signalling only the direct child kills the launcher and leaves the host running:
// `subprocess.run` does not forward signals to what it is waiting on. Measured directly --
// after SIGTERM to the launcher, the host was reparented to init and still held the port:
//
//     3444505  ppid 1227  host.py --serve --port 8219
//     LISTEN  127.0.0.1:8219  users:(("python3.12",pid=3444505))
//
// Every window close leaked one, and the next launch failed on the bound port.
//
// The fix is a process GROUP. The launcher is spawned detached, which makes it a group
// leader whose group id equals its pid, and teardown signals `-pid` so every descendant
// gets it. A group survives reparenting -- the orphan above kept group 3444252 -- so this
// works even for a tree that has already been half torn down.
//
// Kept apart from main.cts and free of Electron so it can be tested with fake processes;
// the alternative is asserting on process teardown by spawning real GPU hosts.

('use strict');

//: How long a host gets to shut down cleanly. It releases a GPU context and an ovrtx
//: renderer on the way out, which is worth waiting for -- SIGKILL can leave state that
//: wedges the next launch.
const GRACE_MS = 5000;

//: How long a SIGKILLed tree gets to actually disappear before we stop waiting. Only
//: reached by a process already ignoring SIGTERM.
const KILL_GRACE_MS = 2000;

//: Gap between liveness checks while waiting.
const POLL_MS = 100;

/** Node's default injections. Overridden in tests. */
function defaultDeps() {
  return {
    platform: process.platform,
    kill: process.kill.bind(process),
    spawn,
    sleep: (ms: number) => new Promise<void>((resolve) => setTimeout(resolve, ms)),
    now: () => Date.now(),
    graceMs: GRACE_MS,
    killGraceMs: KILL_GRACE_MS,
    pollMs: POLL_MS,
  };
}

/**
 * Is any process in `pid`'s group still alive?
 *
 * Signal 0 checks for existence without delivering anything. EPERM means the group exists
 * but is not ours to signal, which for this purpose is still "alive" -- reporting it gone
 * would have us quit while it holds the port.
 */
function groupAlive(pid: number, deps: ProcessDependencies) {
  return processAlive(-pid, deps);
}

/** Probe a PID, or a negative POSIX group ID, without relying on a child handle. */
function processAlive(pid: number, deps: ProcessDependencies) {
  try {
    deps.kill(pid, 0);
    return true;
  } catch (error) {
    return (error as NodeJS.ErrnoException | null)?.code === 'EPERM';
  }
}

/**
 * Send `signal` to the whole process group led by `pid`.
 *
 * Returns false when the group is already gone (ESRCH), which is a successful teardown and
 * not an error. Windows has no process groups: `taskkill /T` walks the tree instead, and
 * `/F` is required because a windowless Python child will not respond to a polite close.
 */
function signalTree(pid: number, signal: NodeJS.Signals, deps: ProcessDependencies) {
  if (deps.platform === 'win32') {
    const killer = deps.spawn('taskkill', ['/pid', String(pid), '/T', '/F'], { stdio: 'ignore' });
    // An unhandled 'error' event throws, and this runs while the app is quitting: a
    // machine without taskkill on PATH would crash the main process on the way out
    // instead of reporting a teardown it could not perform.
    if (killer && typeof killer.on === 'function') killer.on('error', () => {});
    return true;
  }
  try {
    deps.kill(-pid, signal);
    return true;
  } catch (error) {
    if ((error as NodeJS.ErrnoException | null)?.code === 'ESRCH') return false;
    throw error;
  }
}

/** Has this child object already reported an exit? */
function hasExited(child: ChildStatus) {
  return (
    (child.exitCode !== null && child.exitCode !== undefined) ||
    (child.signalCode !== null && child.signalCode !== undefined)
  );
}

/**
 * Terminate the host and everything it launched, and resolve only once the tree is gone.
 *
 * Resolving on the direct child's exit would be too early: the launcher exits first and
 * the host is still releasing the GPU behind it, so an immediate `app.quit()` would take
 * away the SIGKILL escalation before a wedged host ever reached it.
 *
 * @returns what happened: `already-gone`, `terminated` (exited on
 *   SIGTERM), `killed` (needed SIGKILL), or `survived` (still there afterwards -- the
 *   caller should say so rather than claim a clean shutdown).
 */
async function stopProcessTree(child: ChildStatus | number | null, overrides: Partial<ProcessDependencies> = {}) {
  const deps = { ...defaultDeps(), ...overrides };
  if (!child) return 'already-gone';
  const pid = typeof child === 'number' ? child : child.pid;
  if (!pid) return 'already-gone';

  // POSIX groups outlive their leaders. Windows uses the child handle or a retained
  // PID, but must still run taskkill /T when the direct child has already exited.
  const alive = () => {
    if (deps.platform !== 'win32') return groupAlive(pid, deps);
    // The outer launcher retains only host PIDs. Their original ChildProcess
    // objects live in Electron, so no local exit fields can report completion.
    return typeof child === 'number' ? processAlive(pid, deps) : !hasExited(child);
  };

  // Retained Windows PIDs have no ChildProcess exit state. Skip absent processes
  // before taskkill; this cannot distinguish a live PID that has already been reused.
  if ((deps.platform !== 'win32' || typeof child === 'number') && !alive()) return 'already-gone';
  if (!signalTree(pid, 'SIGTERM', deps)) return 'already-gone';

  if (await waitFor(alive, deps.graceMs, deps)) return 'terminated';

  // Refused to leave. An ovrtx context lost this way can wedge the next launch, which is
  // still better than leaking a process that holds the port forever.
  signalTree(pid, 'SIGKILL', deps);
  return (await waitFor(alive, deps.killGraceMs, deps)) ? 'killed' : 'survived';
}

/** Poll until `alive()` goes false. Resolves true if it did within `timeoutMs`. */
async function waitFor(alive: () => boolean, timeoutMs: number, deps: ProcessDependencies) {
  const deadline = deps.now() + timeoutMs;
  while (deps.now() < deadline) {
    if (!alive()) return true;
    await deps.sleep(deps.pollMs);
  }
  return !alive();
}

export { stopProcessTree, signalTree, groupAlive, hasExited, GRACE_MS, KILL_GRACE_MS };
