// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// Check the browser and Electron sources separately, then emit the checked sources once.

import { execFileSync } from 'node:child_process';
import fs from 'node:fs';
import { createRequire } from 'node:module';

const root = new URL('.', import.meta.url);
const compiler = createRequire(import.meta.url).resolve('typescript/bin/tsc');
const tsc = (...options) => execFileSync(process.execPath, [compiler, ...options], { cwd: root, stdio: 'inherit' });
tsc('-p', 'tsconfig.renderer.json');
tsc('-p', 'tsconfig.electron.json');
fs.rmSync(new URL('dist', root), { recursive: true, force: true });
tsc('-p', 'tsconfig.build.json', '--noCheck');
