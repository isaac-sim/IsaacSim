// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import type { ManagedOutput, RenderVar, RenderVars } from '../api-contracts.js';
//
// Pure presentation policy for the per-viewport AOV menu.

/** Return the label and enabled state for one host render-var descriptor. */
export function optionState(entry: RenderVar, siblings: readonly RenderVar[] = []) {
  if (entry.source === 'presentation') {
    return {
      label: 'Viewport color',
      enabled: Boolean(entry.selectable),
      title: 'Interactive viewport color; navigation and renderer controls are available',
    };
  }
  const detail = [entry.product, entry.resolution.join(' × ')].filter(Boolean).join(' · ');
  const duplicate = siblings.some(
    (other) => other.output !== entry.output && other.name === entry.name && other.product === entry.product,
  );
  const name = `${entry.name}${duplicate ? ` (${entry.output})` : ''}`;
  const label = `${name}${detail ? ` — ${detail}` : ''}`;
  const state = entry.active || entry.selectable ? '' : 'Unsupported';
  return {
    label: state ? `${label} — ${state}` : label,
    enabled: Boolean(entry.selectable),
    title:
      entry.unsupported_reason ??
      [entry.output, entry.preview_description, 'Selecting previews this output'].filter(Boolean).join(' — '),
  };
}

/** Return the label and enabled state for one output of a managed source's product. */
export function managedOutputState(entry: ManagedOutput) {
  const label = entry.selectable ? entry.name : `${entry.name} — Unsupported`;
  return {
    label,
    enabled: entry.selectable,
    title: entry.reason ?? [entry.path, entry.preview].filter(Boolean).join(' — '),
  };
}

/** Split one viewport-scoped report into its presentation and stage groups. */
export function groupedOutputs(report: RenderVars) {
  const outputs = report.vars;
  return {
    presentation: !report.sources.presentation ? [] : outputs.filter((entry) => entry.source === 'presentation'),
    stage: outputs.filter(
      (entry) => entry.source === 'stage' && Boolean(report.camera) && entry.camera === report.camera,
    ),
  };
}
