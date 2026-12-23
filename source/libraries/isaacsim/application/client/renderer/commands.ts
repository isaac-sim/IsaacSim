// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// Submitting a verb, with the error reporting attached, and the registry of verbs the
// client handles itself.
//
// The toolbar and both menus trigger the same verbs. They should all fail the same
// visible way, so the submit-and-report pair lives here rather than being repeated per
// caller. A verb with a registered handler runs locally (revealing a pane, opening a
// viewport); simulation controls are submitted through the host control API.

import * as api from './api.js';
import * as state from './state.js';
import { isSimulationAction } from './contracts.js';

//: Client-side handlers, by verb. The framework registers its own as panes mount; an app
//: adds more through its manifest's `commands`.
const handlers = new Map<string, () => unknown>();

/**
 * Submit a verb and surface any failure on the status bar.
 *
 * Never throws: a rejected command is a user-facing message, not a control-flow event.
 *
 * @returns True when the host accepted the command.
 */
export async function run(verb: string, args: Record<string, unknown> = {}) {
  if (!api.session()) return false;
  try {
    if (!isSimulationAction(verb)) throw new TypeError(`Unknown simulation action: ${verb}`);
    await api.submit(verb, args);
    state.clearError(verb);
    return true;
  } catch (error) {
    state.fail(verb, error);
    return false;
  }
}

/**
 * Handle `verb` in the client rather than submitting it to the host.
 *
 * @param handler Called with no arguments.
 * @returns Unregisters the handler.
 */
export function register(verb: string, handler: () => unknown) {
  if (typeof handler !== 'function') throw new TypeError(`handler for '${verb}' must be a function`);
  if (handlers.has(verb)) throw new Error(`'${verb}' already has a handler`);
  handlers.set(verb, handler);
  return () => {
    if (handlers.get(verb) === handler) handlers.delete(verb);
  };
}

/** Whether `verb` is handled in the client. */
export function handles(verb: string) {
  return handlers.has(verb);
}

/**
 * Route one verb to its registered client handler or the simulation control API.
 *
 * The native menu, the in-page menu and the toolbar all come through here, so a verb
 * cannot behave differently depending on which of them invoked it.
 */
export function dispatch(verb: string) {
  const handler = handlers.get(verb);
  if (handler) return handler();
  return run(verb);
}

/** Buffer menu input until startup has registered its client-side handlers. */
export function deferMenuCommands() {
  let pending: string[] | null = [];
  return {
    dispatch(verb: string) {
      if (pending) pending.push(verb);
      else dispatch(verb);
    },
    activate() {
      const queued = pending ?? [];
      pending = null;
      for (const verb of queued) dispatch(verb);
    },
  };
}
