// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// Stages at the size real ones are, shared so that scale is something tests can express.
//
// This exists because of a bug a user found and no test could have. The stage pane capped
// its rows at 2,000, and every test built trees of three to five nodes, so nothing ever
// went near it. `warehouse_carter.usda` holds 24,119 prims and one of them,
// `/World/Warehouse`, has 3,148 direct children -- expanding that single prim rendered
// 2,000 rows and silently dropped 1,152.
//
// A fixture with the real shape is what turns "does it work" into "does it work here".

import { treeNode } from '../helpers/host-fixtures.ts';
import type { TreeNode } from '../../dist/renderer/api-contracts.js';

//: Direct children of /World/Warehouse in warehouse_carter.usda, counted from a live host.
export const WAREHOUSE_SIBLINGS = 3148;

//: Prims in that scene at depth 6, counted from the same host.
export const WAREHOUSE_PRIMS = 24119;

/** A node in the shape `stage.readHierarchy()` returns. `children: null` means "not fetched yet". */
export function node(
  path: string,
  { children = [], type = 'Xform' }: { children?: TreeNode[] | null; type?: string } = {},
): TreeNode {
  return treeNode(path, { type_name: type, has_children: children === null || children.length > 0, children });
}

/**
 * The warehouse's real shape: one prim with thousands of siblings under it.
 *
 * @param siblings How many children the wide prim has.
 * @returns The root, every node by path, the paths expanded to show the wide prim, and the wide prim's path.
 */
export function warehouseStage(siblings = WAREHOUSE_SIBLINGS) {
  const props = Array.from({ length: siblings }, (_, i) => node(`/World/Warehouse/Prop_${i}`));
  const warehouse = node('/World/Warehouse', { children: props });
  const carter = node('/World/Carter', { children: null }); // deliberately unfetched
  const world = node('/World', {
    children: [
      carter,
      node('/World/FillLight', { type: 'DomeLight' }),
      node('/World/PhysicsScene', { type: 'PhysicsScene' }),
      warehouse,
    ],
  });
  const root = node('/', { children: [world] });

  const nodes = new Map<string, TreeNode>();
  const add = (n: TreeNode) => {
    nodes.set(n.path, n);
    (n.children || []).forEach(add);
  };
  add(root);
  return {
    root,
    nodes,
    expandedAll: new Set(['/World', '/World/Warehouse']),
    wide: '/World/Warehouse',
  };
}
