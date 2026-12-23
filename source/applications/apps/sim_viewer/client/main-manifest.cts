// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// The main-process manifest for the Isaac Sim Viewer: its identity, how its host starts,
// and its native menus. The menus come from renderer/menus.js, which the renderer half
// (renderer/manifest.js) also uses.
//
// Its own file, apart from main.cjs, so it can be tested without Electron.

import path = require('node:path');
import type { MainManifest, HostLaunch } from '@isaacsim/application/electron';

// The page's menu data, shared rather than copied; require() loads the ES module synchronously.
import menus = require('./renderer/menus.js');

// Emitted in source/applications/apps/sim_viewer/client/dist: six levels below the repository root.
const REPO_ROOT = path.join(__dirname, '..', '..', '..', '..', '..', '..');

/**
 * Build the manifest from the environment.
 *
 * | Variable              | Effect                                                       |
 * |-----------------------|--------------------------------------------------------------|
 * | SIM_VIEWER_PORT       | Host port (framework, through `envPrefix`). Default 8214.    |
 * | SIM_VIEWER_ATTACH_URL | Attach to a running host instead of starting one (framework).|
 * | SIM_VIEWER_SCENE      | USD scene the host opens.                                    |
 * | SIM_VIEWER_HOST_LAUNCH | Prepared command/launcher/extraArgs JSON from the Python desktop launcher. |
 * | SIM_VIEWER_PYTHON     | Interpreter that runs the CLI adapter source/cli/_run.py.    |
 *
 * @param {object} [env] Environment to read, normally process.env.
 * @param {string} [platform] Normally process.platform.
 * @returns {object} See the framework's app-manifest.cjs for the schema.
 */
function appManifest(env: NodeJS.ProcessEnv = process.env, platform: NodeJS.Platform = process.platform): MainManifest {
  const input: unknown = env.SIM_VIEWER_HOST_LAUNCH ? JSON.parse(env.SIM_VIEWER_HOST_LAUNCH) : null;
  const prepared = input === null ? null : preparedLaunch(input);
  const command =
    env.SIM_VIEWER_PYTHON ||
    (platform === 'win32' ? env.ComSpec || 'cmd.exe' : path.join(REPO_ROOT, 'isaacsim-cli.sh'));
  const launcher = env.SIM_VIEWER_PYTHON
    ? [path.join(REPO_ROOT, 'source', 'cli', '_run.py')]
    : platform === 'win32'
      ? ['/d', '/s', '/c', path.join(REPO_ROOT, 'isaacsim-cli.bat')]
      : [];
  const scene = env.SIM_VIEWER_SCENE || null;
  return {
    title: 'Isaac Sim Viewer',
    rendererDir: path.join(__dirname, 'renderer'),
    rendererEntry: 'index.js',
    envPrefix: 'SIM_VIEWER',
    defaultPort: 8214,
    host: {
      // A desktop handoff reuses the validated interpreter and paths. Direct npm
      // launches use the supported wrapper to locate Pixi before preparing the host.
      command: prepared?.command || command,
      launcher: prepared?.launcher || [...launcher, 'run', 'applications.sim_viewer', '--'],
      cwd: prepared ? process.cwd() : REPO_ROOT,
      // Writing .pyc into the examples tree makes the runner refuse to run it next time.
      env: { PYTHONDONTWRITEBYTECODE: '1' },
      extraArgs: prepared?.extraArgs || [...(scene ? ['--scene', scene] : [])],
    },
    menus: menus.MENUS,
  };
}

function preparedLaunch(value: unknown): HostLaunch {
  if (
    typeof value !== 'object' ||
    value === null ||
    !('command' in value) ||
    typeof value.command !== 'string' ||
    !value.command ||
    !('launcher' in value) ||
    !Array.isArray(value.launcher) ||
    !value.launcher.length ||
    !('extraArgs' in value) ||
    !Array.isArray(value.extraArgs) ||
    ![...value.launcher, ...value.extraArgs].every((item) => typeof item === 'string')
  ) {
    throw new TypeError('SIM_VIEWER_HOST_LAUNCH must contain a command, launcher and extraArgs');
  }
  return { command: value.command, launcher: value.launcher, extraArgs: value.extraArgs };
}

export { appManifest };
