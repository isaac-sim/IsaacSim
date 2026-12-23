// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

/** Public Electron API for application main processes. */
export { startMain } from './main.cjs';
export type { MainManifest, HostLaunch } from '../renderer/desktop-contracts.js';
