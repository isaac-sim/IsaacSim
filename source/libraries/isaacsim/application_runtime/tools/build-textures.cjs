// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
const { spawnSync } = require('node:child_process');
const path = require('node:path');
const fs = require('node:fs');
if (process.platform !== 'linux') throw new Error('Native texture transport requires Linux');
const output = path.resolve(process.argv[2] || path.join(__dirname, '../.build/textures'));
fs.mkdirSync(output, { recursive: true });
for (const name of ['binding.gyp', 'TextureTransport.cpp']) {
  fs.copyFileSync(path.join(__dirname, '../runtime/src', name), path.join(output, name));
}
const result = spawnSync(process.execPath, [require.resolve('node-gyp/bin/node-gyp.js'), 'rebuild'], {
  cwd: output, stdio: 'inherit',
});
if (result.error) throw result.error;
process.exitCode = result.status ?? 1;
