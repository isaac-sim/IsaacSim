// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import type { LayoutNode } from './contracts.js';
import * as p from './protocol.js';

function layout(value: unknown, path: string, depth = 0): LayoutNode {
  if (depth > 32) throw new TypeError(`${path}: layout exceeds 32 levels`);
  const input = p.record(value, path);
  const size = p.optional(p.number)(input.size, `${path}.size`);
  if (size !== undefined && size <= 0) throw new TypeError(`${path}.size: expected positive number`);
  const panel = p.object({ panel: p.text, instance: p.optional(p.text) });
  if ('panel' in input) return { ...panel(input, path), ...(size === undefined ? {} : { size }) };
  if (input.type === 'tabs')
    return p.object({
      type: p.oneOf('tabs'),
      panels: p.array((entry, at) => (typeof entry === 'string' ? entry : panel(entry, at))),
      active: p.optional(p.integer),
      size: p.optional(p.number),
    })(input, path);
  return p.object({
    type: p.oneOf('split'),
    direction: p.oneOf('horizontal', 'vertical'),
    children: p.array((entry, at) => layout(entry, at, depth + 1)),
    size: p.optional(p.number),
  })(input, path);
}

/** Only declarative fields can come from the host; executable extensions stay local. */
export function viewerConfiguration(value: unknown) {
  const {
    id,
    title,
    panels,
    initialSources,
    layout: tree,
    layoutEditing,
  } = p.object({
    id: p.text,
    title: p.text,
    panels: p.array(p.text),
    initialSources: p.array(p.text),
    layout,
    layoutEditing: p.boolean,
  })(value, '/viewer/config');
  return { id, title, panels, initialSources, layout: tree, layoutEditing };
}
