// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import type { LayoutNode } from './contracts.js';

import * as model from './dock-model.js';
import { panelKey } from './panel-registry.js';

/** Compile public panel/split/tab declarations to the dock's immutable tree. */
export function compileLayout(layout: LayoutNode, known: (key: string) => boolean): model.DockNode {
  const seen = new Set<string>();
  function panel(value: string | { panel: string; instance?: string }) {
    const key =
      typeof value === 'string'
        ? value
        : value?.instance === undefined
          ? value?.panel
          : panelKey(value?.panel, value?.instance);
    if (typeof key !== 'string') throw new TypeError('Invalid layout panel');
    if (!known(key)) throw new Error(`Unknown layout panel '${key}'`);
    if (seen.has(key)) throw new Error(`Duplicate layout panel '${key}'`);
    seen.add(key);
    return key;
  }
  function visit(node: LayoutNode, depth = 0): model.DockNode {
    if (depth > 32 || !node || typeof node !== 'object') throw new TypeError('Invalid layout tree');
    if ('panel' in node) return model.leaf(panel(node));
    if (node.type === 'tabs') {
      if (!Array.isArray(node.panels) || !node.panels.length) throw new TypeError('Tabs need panels');
      const panes = node.panels.map(panel);
      if (
        node.active !== undefined &&
        (!Number.isInteger(node.active) || node.active < 0 || node.active >= panes.length)
      ) {
        throw new TypeError('Invalid active tab');
      }
      return model.tabs(panes, node.active ?? 0);
    }
    if (
      node.type !== 'split' ||
      !['horizontal', 'vertical'].includes(node.direction) ||
      !Array.isArray(node.children) ||
      node.children.length < 2
    )
      throw new TypeError('Invalid layout split');
    const sizes = node.children.map((child) => child.size ?? 1);
    if (sizes.some((size) => typeof size !== 'number' || !Number.isFinite(size) || size <= 0)) {
      throw new TypeError('Layout sizes must be positive numbers');
    }
    const total = sizes.reduce((a, b) => a + b, 0);
    if (!Number.isFinite(total)) throw new TypeError('Invalid layout sizes');
    return model.split(
      node.direction === 'horizontal' ? 'row' : 'col',
      node.children.map((child) => visit(child, depth + 1)),
      sizes.map((size) => size / total),
    );
  }
  return visit(layout);
}

/** Restore the current workspace format; unsupported or malformed data uses the default. */
export function restoreLayout(
  payload: unknown,
  known: (key: string) => boolean,
  fallback: model.DockTree,
): model.DockTree {
  if (
    !payload ||
    typeof payload !== 'object' ||
    !('version' in payload) ||
    payload.version !== 1 ||
    !('tree' in payload)
  )
    return fallback;
  if (payload.tree === null) return null;
  const tree = payload.tree;
  // deserialize validates depth and shape before we enumerate any user-controlled tree.
  const seen = new Set<string>();
  return (
    model.deserialize(tree, {
      has(key) {
        if (seen.has(key) || !known(key)) return false;
        seen.add(key);
        return true;
      },
    }) ?? fallback
  );
}

export function workspaceKey(base: string, name: string) {
  if (typeof name !== 'string' || !/^[\w.-]+$/.test(name)) throw new TypeError('Invalid workspace id');
  return `${base}.workspace.${name}`;
}
