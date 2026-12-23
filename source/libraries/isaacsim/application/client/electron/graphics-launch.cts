// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

import { existsSync } from 'node:fs';

const ORIGINAL_ENV = 'ISAACSIM_EGL_ORIGINAL_ENV';
const ENABLED = 'ISAACSIM_EGL_ACTIVE';
const DRIVER_VARIABLES = ['LD_PRELOAD', 'GBM_BACKEND', '__EGL_VENDOR_LIBRARY_FILENAMES'];

/** Select the NVIDIA EGL import path before Electron loads its graphics libraries. */
function graphicsLaunch({
  env = process.env,
  args = [],
  platform = process.platform,
  exists = existsSync,
}: { env?: NodeJS.ProcessEnv; args?: readonly string[]; platform?: NodeJS.Platform; exists?: typeof existsSync } = {}) {
  const environment = { ...env };
  delete environment[ENABLED];
  delete environment[ORIGINAL_ENV];
  const unchanged = { env: environment, args: [...args] };
  if (
    platform !== 'linux' ||
    !env.DISPLAY ||
    env.WAYLAND_DISPLAY ||
    env.XDG_SESSION_TYPE === 'wayland' ||
    env.ISAACSIM_EGL_PRESENTATION === '0' ||
    args.some((arg) => /^--(?:use-gl|use-angle|ozone-platform|disable-gpu)(?:=|$)/.test(arg))
  )
    return unchanged;
  // Respect explicitly selected graphics drivers, including mixed-GPU configurations.
  const vendor = '/usr/share/glvnd/egl_vendor.d/10_nvidia.json';
  if (
    (env.GBM_BACKEND && env.GBM_BACKEND !== 'nvidia-drm') ||
    (env.__EGL_VENDOR_LIBRARY_FILENAMES && env.__EGL_VENDOR_LIBRARY_FILENAMES !== vendor) ||
    !exists('/proc/driver/nvidia/version') ||
    !exists(vendor)
  )
    return unchanged;
  const library = [
    '/usr/lib/x86_64-linux-gnu/gbm/nvidia-drm_gbm.so',
    '/usr/lib/aarch64-linux-gnu/gbm/nvidia-drm_gbm.so',
    '/usr/lib64/gbm/nvidia-drm_gbm.so',
    '/usr/lib/gbm/nvidia-drm_gbm.so',
  ].find(exists);
  if (!library) return unchanged;

  environment[ORIGINAL_ENV] = JSON.stringify(
    Object.fromEntries(DRIVER_VARIABLES.map((key) => [key, env[key] ?? null])),
  );
  environment[ENABLED] = '1';
  // Loading the installed driver before the GPU sandbox starts avoids a denied dlopen.
  environment.LD_PRELOAD = [env.LD_PRELOAD, library].filter(Boolean).join(':');
  environment.GBM_BACKEND = 'nvidia-drm';
  environment.__EGL_VENDOR_LIBRARY_FILENAMES = vendor;
  return {
    env: environment,
    args: ['--use-gl=angle', '--use-angle=gl-egl', '--ozone-platform=x11', ...args],
  };
}

/** Keep Electron's driver workaround out of the simulation host's environment. */
function restoreHostGraphicsEnvironment(env: NodeJS.ProcessEnv) {
  const result = { ...env };
  if (env[ENABLED] === '1' && env[ORIGINAL_ENV]) {
    const original: Record<string, unknown> = JSON.parse(env[ORIGINAL_ENV]);
    for (const key of DRIVER_VARIABLES) {
      if (original[key] === null) delete result[key];
      else if (typeof original[key] === 'string') result[key] = original[key];
    }
  }
  delete result[ENABLED];
  delete result[ORIGINAL_ENV];
  return result;
}

export { graphicsLaunch, restoreHostGraphicsEnvironment, ENABLED };
