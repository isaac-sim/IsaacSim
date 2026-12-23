// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// The client-side store and its notification bus.
//
// Panes never read each other and never poll the host themselves: they subscribe to a
// key here and re-render when it changes. That inversion is what lets a new pane be
// added without editing any pane that already exists -- which is the whole reason this
// file exists rather than a shared `ui` object.
//
// Keys:
//   host          {status, detail}   supervision state of the Python host process
//   capabilities  manifest | null    what the host advertises; null until connected
//   session       {session_id, role} | null
//   hostLatency   {roundTripMs, pendingSince} | null; client monotonic milliseconds
//   sim           /state payload | null
//   selection     readonly string[]  prim paths -- see selection.ts for the contract
//   focusedView   number             interactive View index of the focused viewport.
//                                    Keyboard navigation reaches only this one, so it
//                                    is shared state rather than each viewport's own.
//   viewportTransports  object       displayed transport and codec per pane focus index.
//   presentationChoices object       requested method and retry counter per pane focus index;
//                                    auto skips WebRTC for loopback host URLs.
//   navigating    string | null      active viewport gesture: orbit | pan | dolly.
//                                    Non-null means the pointer is captured, so the
//                                    viewport is consuming input the rest of the UI
//                                    would otherwise see.
//   transformTool 'Selection' | 'Move' | 'Rotate' | 'Scale'   active left-toolbar tool.
//   transformSpaces {Move, Rotate}  'World' | 'Local', remembered separately for each tool.
//   error         {source, message} | null   last user-facing error

import type { ApplicationState, DisplayTransport, Unsubscribe } from './contracts.js';
import { errorCode, errorMessage } from './errors.js';

/** Own a typed state snapshot and isolate subscriber failures from other panels. */
export class ApplicationStore<S extends object> {
  private readonly subscribers: { [K in keyof S]?: Set<(value: S[K]) => void> } = {};

  constructor(
    private readonly values: S,
    private readonly onError: (key: keyof S, error: unknown) => void = () => {},
  ) {}

  get<K extends keyof S>(key: K): S[K] {
    return this.values[key];
  }

  set<K extends keyof S>(key: K, value: S[K]): void {
    if (this.values[key] === value && (value === null || typeof value !== 'object')) return;
    this.values[key] = value;
    for (const listener of [...(this.subscribers[key] ?? [])]) this.deliver(key, listener, value);
  }

  subscribe<K extends keyof S>(
    key: K,
    listener: (value: S[K]) => void,
    select: ((value: S[K]) => unknown) | null = null,
  ): Unsubscribe {
    let previous: string | undefined;
    let initialized = false;
    const notify = select
      ? (value: S[K]) => {
          const current = JSON.stringify(select(value));
          if (initialized && current === previous) return;
          listener(value);
          previous = current;
          initialized = true;
        }
      : listener;
    const listeners = (this.subscribers[key] ??= new Set());
    listeners.add(notify);
    this.deliver(key, notify, this.values[key]);
    return () => {
      listeners.delete(notify);
    };
  }

  private deliver<K extends keyof S>(key: K, listener: (value: S[K]) => void, value: S[K]): void {
    try {
      listener(value);
    } catch (error) {
      console.error(`subscriber for "${String(key)}" threw:`, error);
      this.onError(key, error);
    }
  }
}

const store = new ApplicationStore<ApplicationState>(
  {
    host: { status: 'starting', detail: '' },
    capabilities: null,
    session: null,
    connectRefusal: null,
    sim: null,
    scene: null,
    hostLatency: null,
    selection: Object.freeze([]),
    focusedView: 0,
    viewportTransports: Object.freeze({}),
    viewportErrors: Object.freeze({}),
    managedViewportStatus: Object.freeze({}),
    presentationChoices: Object.freeze({}),
    navigating: null,
    transformTool: 'Selection',
    transformSpaces: Object.freeze({ Move: 'Local', Rotate: 'Local' }),
    error: null,
  },
  (key, error) => {
    if (key !== 'error')
      store.set('error', { source: 'ui', message: `ui: ${key} pane failed — ${errorMessage(error)}` });
  },
);

/** Keep a pane's transport failure until it shows a current frame, is offered no stream, or is unbound or disposed. */
export function setViewportError(index: number, error: string | null) {
  const current = store.get('viewportErrors');
  if ((current[index] ?? null) === error) return;
  const next = { ...current };
  if (error === null) delete next[index];
  else next[index] = error;
  store.set('viewportErrors', next);
}

export const get = store.get.bind(store);
export const set = store.set.bind(store);
export const subscribe = store.subscribe.bind(store);

/** Request a presentation, including retries of the same method; remove it when the pane closes. */
export function setPresentationChoice(index: number, method: 'auto' | 'webrtc' | 'images' | null) {
  const choices = { ...get('presentationChoices') };
  if (method === null) delete choices[index];
  else choices[index] = { method, request: (choices[index]?.request ?? 0) + 1 };
  set('presentationChoices', choices);
}

/** Publish or remove the transport currently displayed by one viewport. */
export function setViewportTransport(index: number, transport: DisplayTransport | null) {
  const current = get('viewportTransports');
  const previous = current[index];
  if (
    transport !== null &&
    previous?.method === transport.method &&
    previous?.encoding === transport.encoding &&
    previous?.fallback === transport.fallback &&
    previous?.imageCodec === transport.imageCodec &&
    previous?.webrtcOffered === transport.webrtcOffered
  )
    return;

  const next = { ...current };
  if (transport === null) delete next[index];
  else next[index] = Object.freeze({ ...transport });
  set('viewportTransports', Object.freeze(next));
}

/**
 * Report a failure, tagged with where it came from.
 *
 * The source matters because the error slot is shared and /state is polled several times
 * a second. An unscoped clear on a successful poll would wipe a message another pane had
 * just set -- a refused navigation, say -- before the user could read it.
 */
export function fail(source: string, error: unknown) {
  const code = errorCode(error);
  const detail = code ? `${code}: ${errorMessage(error)}` : errorMessage(error);
  set('error', { source, message: `${source}: ${detail}` });
}

/** Show a message the client itself produced, with no underlying host error. */
export function report(source: string, message: string) {
  set('error', { source, message });
}

/**
 * Clear the error, but only if it came from `source`.
 *
 * Called with no source it clears whatever is there, which is what disconnecting wants
 * and what nothing else should use.
 */
export function clearError(source?: string) {
  const current = get('error');
  if (!current) return;
  if (source !== undefined && current.source !== source) return;
  set('error', null);
}
