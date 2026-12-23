// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// The framework's lint rules, applied to this app's own files.

import framework from '@isaacsim/application/eslint.config.js';

export default framework.map(config => ({
  ...config,
  ...(config.files && { files: config.files.map(pattern =>
    pattern.replace(/^electron\//, '').replace(/^tests\//, 'test/')) }),
}));
