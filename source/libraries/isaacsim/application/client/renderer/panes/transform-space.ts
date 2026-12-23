// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

import type { ApplicationState } from '../contracts.js';
type TransformTool = ApplicationState['transformTool'];
export type TransformSpace = ApplicationState['transformSpaces']['Move'];

import * as state from '../state.js';

export const canChangeSpace = (mode: TransformTool): mode is 'Move' | 'Rotate' => mode === 'Move' || mode === 'Rotate';

/** Scale always follows the object; Move and Rotate retain independent session choices. */
export function transformSpace(mode: TransformTool = state.get('transformTool')) {
  return canChangeSpace(mode) ? state.get('transformSpaces')[mode] : 'Local';
}

export function setTransformSpace(mode: TransformTool, space: TransformSpace) {
  if (!canChangeSpace(mode)) return;
  state.set('transformSpaces', Object.freeze({ ...state.get('transformSpaces'), [mode]: space }));
}

export function toggleTransformSpace(mode: TransformTool = state.get('transformTool')) {
  setTransformSpace(mode, transformSpace(mode) === 'World' ? 'Local' : 'World');
}

/** Re-selecting Move or Rotate toggles its space, as in Kit. */
export function activateTransformTool(mode: TransformTool) {
  if (state.get('transformTool') === mode) toggleTransformSpace(mode);
  else state.set('transformTool', mode);
}
