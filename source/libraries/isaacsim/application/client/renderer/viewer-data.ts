// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

import type { DataValue } from './desktop-contracts.js';
import type { TreeNode } from './api-contracts.js';

// Adapt decoded world-state values for the viewer's property and stage panes.

/** Convert exact data into the property's existing display representation. */
export function displayValue(value: DataValue): DataValue;
export function displayValue(value: DataValue | undefined): DataValue | undefined;
export function displayValue(value: DataValue | undefined): DataValue | undefined {
  if (typeof value === 'bigint') return value.toString();
  if (!Array.isArray(value)) return value;
  const flat = ((value as unknown[]).flat(Infinity) as DataValue[]).map((item) => displayValue(item));
  return flat.length > 16 ? { elided: true, length: flat.length, head: flat.slice(0, 16) } : flat;
}

/** Build a stage-pane node, preserving the prim type supplied by the host. */
export function treeNode(path: string, row: Record<string, DataValue>, children: readonly string[]): TreeNode {
  const visibility = typeof row.visibility === 'string' ? row.visibility : '';
  return {
    path,
    name: path.split('/').at(-1) || '/',
    type_name: typeof row['usd-prim-type'] === 'string' ? row['usd-prim-type'] : '',
    schemas: [],
    visible: visibility !== 'invisible',
    visibility,
    has_visibility: Boolean(visibility),
    can_hide: Boolean(visibility),
    has_children: children.length > 0,
    children: children.length ? null : [],
  };
}
