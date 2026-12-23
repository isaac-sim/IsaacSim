// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// Renderer modes as the host publishes them.
//
// Each viewport's renderer block lists the modes the host offers, with their labels and the
// renderer of each, so the viewport menu and the status bar need no application-specific list.
// A token the block does not label is shown as is.

import type { RendererState, RendererView, RendererViewState } from './contracts.js';

/** Label a renderer token with the host's label for it, or the token itself; `name` picks among renderers. */
export function rendererLabel(
  mode: string | null | undefined,
  renderer: Pick<RendererState, 'modes'> | null | undefined = null,
  name: string | null | undefined = null,
) {
  const entry = renderer?.modes?.find(
    (entry) => entry.mode === mode && (!name || !entry.renderer || entry.renderer === name),
  );
  return entry?.label ?? String(mode || 'renderer');
}

/** Identify a mode together with its renderer, since two renderers may offer modes of the same name. */
export function rendererModeKey(renderer: string | null | undefined, mode: string | null | undefined) {
  return JSON.stringify([renderer ?? null, mode ?? null]);
}

/** Normalize the renderer block published with one host viewport. */
export function rendererViewState(view: RendererView | null | undefined): RendererViewState {
  if (!view)
    return {
      current: null,
      renderer: null,
      requested: null,
      requested_renderer: null,
      pending: false,
      phase: 'idle',
      error: null,
    };
  const renderer = view.renderer;
  return {
    current: renderer.current ?? null,
    renderer: renderer.renderer ?? null,
    requested: renderer.requested ?? null,
    requested_renderer: renderer.requested_renderer ?? null,
    pending: renderer.pending,
    phase: renderer.phase,
    error: renderer.error,
  };
}
