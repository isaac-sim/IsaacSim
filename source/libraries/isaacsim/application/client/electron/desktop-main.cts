// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// The Python launcher supplies the same manifest that an npm application would.
import { startMain } from './main.cjs';
startMain(JSON.parse(process.env.ISAACSIM_APPLICATION_MANIFEST ?? 'null'));
