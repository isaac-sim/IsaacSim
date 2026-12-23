// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// THE SELECTION CONTRACT.
//
// Three separate pieces of work read "what is selected" -- the stage tree, the property
// inspector, and viewport picking. They are meant to land independently, so the contract
// is fixed here once rather than invented three times and reconciled later.
//
//   Identity     A prim path string. It is how `body_paths`, the stage adapter and
//                `create_property_adapter(paths)` all already address prims, so no
//                translation layer is needed anywhere.
//   Cardinality  An ordered list, never a scalar. ovui's StageWidget.get_selection()
//                returns many, and OvstagePropertyAdapter takes a list and reports
//                per-attribute ambiguity across it (`is_ambiguous`). Modelling
//                selection as a scalar would throw that away and be expensive to undo.
//   Ordering     Insertion order, de-duplicated. The last entry is the "active" prim
//                for panes that can only show one thing.
//   Home         The client. The host is stateless about selection today; when shared
//                selection (M2) arrives, this module gains a mirror to the session and
//                no pane has to change.
//   Notification Via state.ts under the `selection` key. Panes subscribe; they never
//                call each other.
//
// Content-compared before publishing: re-selecting the same prims must not cause the
// property inspector to refetch.

import * as state from './state.js';

function same(a: readonly string[], b: readonly string[]) {
  return a.length === b.length && a.every((path, index) => path === b[index]);
}

function normalise(paths: readonly unknown[]) {
  return Object.freeze([...new Set(paths.filter((path): path is string => typeof path === 'string' && Boolean(path)))]);
}

/** Currently selected prim paths, in insertion order. Read-only. */
export function get() {
  return state.get('selection');
}

/** The prim panes should show when they can only show one. Null when nothing is selected. */
export function active() {
  const paths = get();
  return paths.at(-1) ?? null;
}

/** Replace the selection. No-op when the contents are unchanged. */
export function set(paths: readonly string[]) {
  const next = normalise(paths);
  if (same(next, get())) return;
  state.set('selection', next);
}

/**
 * Add, remove or replace `path`.
 *
 * @param path Prim path.
 * @param additive True for a ctrl/cmd-click: toggle within the existing
 *   selection instead of replacing it.
 */
export function toggle(path: string, additive = false) {
  const current = get();
  if (!additive) {
    set(current.length === 1 && current[0] === path ? [] : [path]);
    return;
  }
  set(current.includes(path) ? current.filter((p) => p !== path) : [...current, path]);
}

/** Deselect everything. */
export function clear() {
  set([]);
}

/** Subscribe to selection changes. Returns an unsubscribe function. */
export function subscribe(listener: (paths: readonly string[]) => void) {
  return state.subscribe('selection', listener);
}
