// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import type { EditingCapabilities } from './api-contracts.js';
import { required } from './dom.js';

import * as api from './api.js';
import * as state from './state.js';
import { showSaveAs } from './save-as.js';

/** Export the authored scene through the shared host API. */
export function mountAuthoringExport(report: (available: boolean) => void) {
  let current: EditingCapabilities | null = null;
  let dialog: HTMLDialogElement | null = null;
  let busy = false,
    reading = false;

  function availability(action: string) {
    if (action !== 'save-as') return null;
    const sim = state.get('sim');
    const canOpen = Boolean(
      !busy &&
      current?.authoring &&
      sim?.run_state === 'stopped' &&
      !sim.resetting &&
      !sim.scene?.loading &&
      required(current, 'editing capabilities').generation === sim.generation,
    );
    return { canOpen, short: '' };
  }

  function publish() {
    report(availability('save-as')!.canOpen);
  }

  async function refresh() {
    publish();
    if (reading || busy) return;
    const sim = state.get('sim');
    if (!api.base() || !sim || sim.scene.loading || sim.resetting) {
      current = null;
      publish();
      return;
    }
    reading = true;
    try {
      current = await api.editing();
    } catch {
      // Capability discovery is optional and may be unavailable while loading.
      // Keep Save As disabled; only a user-requested write reports an authoring error.
      current = null;
    } finally {
      reading = false;
      publish();
    }
  }

  function saveAs() {
    if (dialog?.open || !availability('save-as')!.canOpen) return;
    const generation = required(current, 'editing capabilities').generation;
    dialog = showSaveAs(required(state.get('sim'), 'simulation state').scene.path, async (path) => {
      if (!availability('save-as')!.canOpen || required(current, 'editing capabilities').generation !== generation) {
        throw new Error('The scene or simulation state changed. Close Save As and try again.');
      }
      busy = true;
      publish();
      try {
        await api.saveScene(generation, path);
        state.clearError('authoring');
      } finally {
        busy = false;
        void refresh();
      }
    });
  }
  state.subscribe('sim', refresh);
  refresh();
  return { availability, saveAs };
}
