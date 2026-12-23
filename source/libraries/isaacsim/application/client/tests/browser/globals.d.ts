// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import type { startApp } from '../../dist/renderer/app.js';
import type { startViewer } from '../../dist/renderer/viewer.js';
declare global {
  interface Window {
    application: Awaited<ReturnType<typeof startApp>>;
    viewer: Awaited<ReturnType<typeof startViewer>>;
    worldStateMethods: string[];
    mounted: string[];
    cleaned: string[];
    aborted: string[];
    customAborted: boolean;
    customDisposed: boolean;
  }
}
