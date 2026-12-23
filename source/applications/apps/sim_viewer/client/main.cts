// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// Electron main process for the Isaac Sim Viewer: the framework's, with this app's manifest.

const { startMain } = require(
  process.env.ISAACSIM_APPLICATION_CLIENT
    ? require('node:path').join(process.env.ISAACSIM_APPLICATION_CLIENT, 'electron/index.cjs')
    : '@isaacsim/application/electron',
) as typeof import('@isaacsim/application/electron');
import { appManifest } from './main-manifest.cjs';

startMain(appManifest());
