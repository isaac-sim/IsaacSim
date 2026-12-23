// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

import { startViewer } from '@isaacsim/application/renderer';

await startViewer({ panels: [{
  id: 'help', title: 'Controls',
  mount(container) {
    container.textContent = 'Right-drag to look; hold right mouse and WASD to fly.';
  },
}] });
