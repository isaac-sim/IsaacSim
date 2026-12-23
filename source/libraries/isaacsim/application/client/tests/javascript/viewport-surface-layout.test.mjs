// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

import test from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { createCamera } from '../../dist/renderer/panes/viewport-camera.js';

const css = readFileSync(new URL('../../dist/renderer/style.css', import.meta.url), 'utf8')
  .replace(/\/\*[\s\S]*?\*\//g, '');

function ruleFor(selector) {
  return [...css.matchAll(/([^{}]+)\{([^}]*)\}/g)]
    .filter(([, found]) => found.trim() === selector)
    .map(([, , body]) => body).join(';');
}

test('the surface and its placeholder share one cell instead of creating two rows', () => {
  assert.match(ruleFor('.viewport-pane'), /grid-template:\s*minmax\(0,\s*1fr\)\s*\/\s*minmax\(0,\s*1fr\)/);
  assert.match(ruleFor('.viewport-image'), /grid-area:\s*1\s*\/\s*1\s*;/);
  assert.match(ruleFor('.viewport-pane > .placeholder'), /grid-area:\s*1\s*\/\s*1\s*;/);
});

test('the surface fills the pane with centered letterboxing', () => {
  const surface = ruleFor('.viewport-image');
  for (const dimension of ['width', 'height']) {
    assert.match(surface, new RegExp(`(?:^|[;\\s])${dimension}:\\s*100%`));
    assert.match(surface, new RegExp(`min-${dimension}:\\s*0`));
  }
  assert.match(surface, /object-fit:\s*contain/);
  assert.match(surface, /object-position:\s*center/);
});

test('disabling navigation does not mark the surface as loading', () => {
  const surface = () => {
    const classes = new Set();
    return {
      classes,
      addEventListener() {},
      classList: { toggle: (name, on) => on ? classes.add(name) : classes.delete(name) },
    };
  };
  const image = surface();
  const lockButton = surface();
  const camera = createCamera({ index: 0, element: surface(), imageCanvas: image, lockButton });
  camera.setEnabled(false);
  assert.equal(image.classes.has('navigation-disabled'), true);
  assert.equal(image.classes.has('renderer-switching'), false);
  assert.equal(lockButton.disabled, true);
  camera.setEnabled(true);
  assert.equal(image.classes.has('navigation-disabled'), false);
  camera.dispose();
});

test('read-only surfaces use the normal pointer, with wait reserved for a pending pane', () => {
  assert.match(ruleFor('.viewport-image.navigation-disabled'), /cursor:\s*default/);
  assert.match(ruleFor('.viewport-pane.renderer-switching .viewport-image'), /cursor:\s*wait/);
  assert.equal(ruleFor('.viewport-image.renderer-switching'), '');
});

test('a disabled renderer selector only shows a busy cursor while switching', () => {
  assert.match(ruleFor('.renderer-select:disabled'), /cursor:\s*default/);
  assert.match(ruleFor('.viewport-pane.renderer-switching .renderer-select:disabled'), /cursor:\s*wait/);
});
