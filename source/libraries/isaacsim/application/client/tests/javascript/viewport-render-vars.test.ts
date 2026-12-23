// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import { present } from '../helpers/assertions.ts';

import { renderVar, renderVars } from '../helpers/host-fixtures.ts';
import test from 'node:test';
import assert from 'node:assert/strict';

import { groupedOutputs, optionState } from '../../dist/renderer/panes/viewport-render-vars.js';

test('viewport color labels the free viewport output', () => {
  assert.deepEqual(
    optionState(renderVar({ source: 'presentation', name: 'LdrColor', active: true, selectable: true })),
    {
      label: 'Viewport color',
      enabled: true,
      title: 'Interactive viewport color; navigation and renderer controls are available',
    },
  );
});

test('an unsupported stage AOV stays visible and disabled', () => {
  assert.deepEqual(
    optionState(
      renderVar({
        source: 'stage',
        name: 'DepthSD',
        active: false,
        selectable: false,
        unsupported_reason: 'Depth preview requires a finite clipping range',
      }),
    ),
    {
      label: 'DepthSD — Unsupported',
      enabled: false,
      title: 'Depth preview requires a finite clipping range',
    },
  );
});

test('an RGB format with unusable product metadata is still labelled unsupported', () => {
  assert.deepEqual(
    optionState(
      renderVar({
        source: 'stage',
        name: 'LdrColor',
        selectable: false,
        unsupported_reason: 'Missing render product, camera, or resolution',
      }),
    ),
    { label: 'LdrColor — Unsupported', enabled: false, title: 'Missing render product, camera, or resolution' },
  );
});

test('one viewport report is split by publication source', () => {
  const presentation = renderVar({ name: 'LdrColor', source: 'presentation' });
  const depth = renderVar({ name: 'DepthSD', source: 'stage', camera: '/Front' });
  const other = { ...depth, camera: '/Back' };
  assert.deepEqual(groupedOutputs(renderVars({ camera: '/Front', vars: [presentation, depth, other] })), {
    presentation: [presentation],
    stage: [depth],
  });
});

test('an unconnected LdrColor is selectable and disambiguated by product and resolution', () => {
  assert.deepEqual(
    optionState(
      renderVar({
        name: 'LdrColor',
        source: 'stage',
        product: '/Render/Front',
        resolution: [640, 360],
        active: false,
        selectable: true,
      }),
    ),
    {
      label: 'LdrColor — /Render/Front · 640 × 360',
      enabled: true,
      title: 'Selecting previews this output',
    },
  );
});

test('scene cameras offer only their authored outputs, even with no matching product', () => {
  const presentation = renderVar({ source: 'presentation' });
  const stage = renderVar({ source: 'stage', camera: '/OtherCamera' });
  assert.deepEqual(
    groupedOutputs(
      renderVars({
        camera: '/CameraWithoutProduct',
        sources: { presentation: false, stage: true },
        vars: [presentation, stage],
      }),
    ),
    { presentation: [], stage: [] },
  );
  assert.deepEqual(
    groupedOutputs(
      renderVars({
        camera: '/OtherCamera',
        sources: { presentation: false, stage: true },
        vars: [presentation, stage],
      }),
    ),
    { presentation: [], stage: [stage] },
  );
});

test('an active authored output retains its product label', () => {
  assert.deepEqual(
    optionState(
      renderVar({
        name: 'LdrColor',
        source: 'stage',
        product: '/Render/Front',
        resolution: [640, 360],
        active: true,
        selectable: true,
      }),
    ),
    { label: 'LdrColor — /Render/Front · 640 × 360', enabled: true, title: 'Selecting previews this output' },
  );
});

test('SDK previews stay selectable and expose preview semantics in the tooltip', () => {
  for (const name of ['NormalSD', 'DistanceToCameraSD', 'DepthSD']) {
    const state = optionState(
      renderVar({
        name,
        source: 'stage',
        output: `/Vars/${name}`,
        selectable: true,
        preview_description: 'Preview, not numeric export',
      }),
    );
    assert.equal(state.enabled, true);
    assert.equal(state.label, name);
    assert.match(state.title, /Preview, not numeric export/);
    assert.match(state.title, /Selecting previews/);
  }
});

test('same-name vars within one product are distinguished by exact path', () => {
  const outputs = ['/Vars/One', '/Vars/Two'].map((output) =>
    renderVar({
      source: 'stage',
      name: 'NormalSD',
      product: '/Render/Product',
      output,
      selectable: true,
    }),
  );
  const states = outputs.map((entry) => optionState(entry, outputs));
  assert.notEqual(present(states[0]).label, present(states[1]).label);
  assert.match(present(states[0]).label, /\/Vars\/One/);
  assert.match(present(states[1]).label, /\/Vars\/Two/);
});

test('a malformed report is rejected', () => {
  // @ts-expect-error Exercise a malformed runtime report.
  assert.throws(() => groupedOutputs(null), TypeError);
});

test('managed outputs name their RenderVar and keep unsupported ones visible but disabled', async () => {
  const { managedOutputState } = await import('../../dist/renderer/panes/viewport-render-vars.js');
  const output = {
    path: '/Render/Front/DistanceToImagePlaneSD',
    name: 'DistanceToImagePlaneSD',
    source_name: 'DistanceToImagePlaneSD',
    active: false,
    selectable: true,
    preview: 'Distance in meters as grayscale',
    reason: null,
  };
  assert.deepEqual(managedOutputState(output), {
    label: 'DistanceToImagePlaneSD',
    enabled: true,
    title: '/Render/Front/DistanceToImagePlaneSD — Distance in meters as grayscale',
  });
  assert.deepEqual(
    managedOutputState({
      ...output,
      name: 'Id',
      selectable: false,
      preview: null,
      reason: 'uint32 output has no color preview',
    }),
    { label: 'Id — Unsupported', enabled: false, title: 'uint32 output has no color preview' },
  );
});
