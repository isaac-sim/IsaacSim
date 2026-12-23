// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// npm development counterpart of the installed Python runtime resource locator.
const path = require('node:path');
const fs = require('node:fs');
module.exports = {
  executable: () => {
    const prefix = process.env.ISAACSIM_PIXI_BUILD_PREFIX || path.resolve(__dirname, '../../../../../.pixi/envs/build-driver');
    const dist = process.env.ISAACSIM_ELECTRON_DIST ?? path.join(prefix, 'electron');
    const executable = path.join(dist, process.platform === 'win32' ? 'electron.exe' : 'electron');
    if (!dist || !fs.existsSync(executable)) {
      const build = process.platform === 'win32' ? '.\\build.bat' : './build.sh';
      throw new Error(`Electron is unavailable. Run ${build} libraries -r to install the Pixi runtime.`);
    }
    return executable;
  },
  textureTransport: () => {
    const addon = path.join(__dirname, '../.build/textures/build/Release/texture_transport.node');
    if (process.platform === 'linux' && !fs.existsSync(addon)) {
      console.warn('GPU texture transport unavailable. Run npm run build:textures -w @isaacsim/application-runtime.');
    }
    return addon;
  },
};
