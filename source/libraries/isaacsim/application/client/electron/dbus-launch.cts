// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

import { statSync } from 'node:fs';

const ADDRESS = 'DBUS_SYSTEM_BUS_ADDRESS';
const ORIGINAL_ADDRESS = 'ISAACSIM_ELECTRON_ORIGINAL_DBUS_SYSTEM_BUS_ADDRESS';
const ORIGINAL_VALUE_PREFIX = 'value:';
const SYSTEM_SOCKETS = ['/run/dbus/system_bus_socket', '/var/run/dbus/system_bus_socket'];

function isSocket(path: string) {
  try {
    return statSync(path, { throwIfNoEntry: false })?.isSocket() ?? false;
  } catch {
    return false;
  }
}

function isOverlongUnixPath(address: string) {
  // Keep address lists and other transports intact.
  if (!address.startsWith('unix:') || address.includes(';')) return false;
  const path = address
    .slice('unix:'.length)
    .split(',')
    .find((option) => option.startsWith('path='));
  // libdbus rejects paths of 100 bytes or more. An escape such as `%20` represents one byte.
  return path !== undefined && Buffer.byteLength(path.slice('path='.length).replace(/%[0-9a-f]{2}/gi, 'x')) >= 100;
}

/** Resolve the system bus before Electron loads a libdbus that defaults to a Pixi-relative socket. */
function configureElectronSystemBus(env: NodeJS.ProcessEnv, platform = process.platform, socketExists = isSocket) {
  delete env[ORIGINAL_ADDRESS];
  if (platform !== 'linux') return;
  const original = env[ADDRESS];
  if (original && !isOverlongUnixPath(original)) return;
  const socket = SYSTEM_SOCKETS.find(socketExists);
  if (!socket) return;
  env[ORIGINAL_ADDRESS] = original === undefined ? 'unset' : ORIGINAL_VALUE_PREFIX + original;
  env[ADDRESS] = `unix:path=${socket}`;
}

/** Restore the caller's bus address in the simulation host's environment. */
function restoreHostSystemBus(env: NodeJS.ProcessEnv) {
  const original = env[ORIGINAL_ADDRESS];
  delete env[ORIGINAL_ADDRESS];
  if (original === 'unset') delete env[ADDRESS];
  else if (original?.startsWith(ORIGINAL_VALUE_PREFIX)) env[ADDRESS] = original.slice(ORIGINAL_VALUE_PREFIX.length);
}

export { configureElectronSystemBus, restoreHostSystemBus };
