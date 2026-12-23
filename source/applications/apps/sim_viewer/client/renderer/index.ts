// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// The shared shell resolves the public renderer SDK through its import map.

import { startApp } from '@isaacsim/application/renderer';
import manifest from './manifest.js';

await startApp(manifest);
