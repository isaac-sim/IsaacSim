// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

import assert from 'node:assert/strict';
import { spawnSync } from 'node:child_process';
import { statSync } from 'node:fs';
import { createRequire } from 'node:module';
import { test } from 'node:test';
import { fileURLToPath } from 'node:url';

const require = createRequire(import.meta.url);
const { configureElectronSystemBus } = require('../../dist/electron/dbus-launch.cjs');
const { hostEnvironment } = require('../../dist/electron/host-args.cjs');

const key = 'DBUS_SYSTEM_BUS_ADDRESS';
const systemSocket = '/run/dbus/system_bus_socket';
const systemAddress = `unix:path=${systemSocket}`;
const overlongAddress = `unix:path=/${'λ'.repeat(54)}/system_bus_socket`;
const token = 'a'.repeat(32);
const marker = 'ISAACSIM_ELECTRON_ORIGINAL_DBUS_SYSTEM_BUS_ADDRESS';
const launcher = fileURLToPath(new URL('../../dist/electron/launch.cjs', import.meta.url));

test('Electron uses the Linux system bus for unset and empty defaults and preserves each for the host', () => {
  const session = { DBUS_SESSION_BUS_ADDRESS: 'unix:abstract=session' };
  for (const env of [session, { ...session, [key]: '' }]) {
    const electron = { ...env };
    configureElectronSystemBus(electron, 'linux', (path) => path === systemSocket);
    assert.equal(electron[key], systemAddress);
    assert.deepEqual(hostEnvironment(electron, {}, token), { ...env, ISAACSIM_APP_TOKEN: token });
  }
});

test('Electron replaces a single overlong Unix path and the host recovers the original address', () => {
  for (const address of [
    overlongAddress,
    `unix:path=/${'%20'.repeat(99)},guid=test`,
    `unix:guid=0123456789abcdef0123456789abcdef,path=/${'x'.repeat(107)}`,
  ]) {
    const electron = { [key]: address };
    configureElectronSystemBus(electron, 'linux', (path) => path === '/var/run/dbus/system_bus_socket');
    assert.equal(electron[key], 'unix:path=/var/run/dbus/system_bus_socket');
    assert.deepEqual(hostEnvironment(electron, {}, token), { [key]: address, ISAACSIM_APP_TOKEN: token });
    assert.equal(hostEnvironment(electron, { [key]: 'unix:abstract=host' }, token)[key], 'unix:abstract=host');
  }
});

test('Electron respects valid explicit addresses and address lists', () => {
  for (const address of [
    'unix:path=/custom/system_bus_socket',
    `unix:path=/${'%20'.repeat(98)}`,
    'unix:abstract=custom',
    'tcp:host=127.0.0.1,port=1234',
    `${overlongAddress};unix:abstract=fallback`,
  ]) {
    const env = { [key]: address };
    configureElectronSystemBus(env, 'linux', () => assert.fail('no fallback expected'));
    assert.deepEqual(env, { [key]: address });
  }
});

test('Electron retains the original configuration if no Linux system socket is available', () => {
  for (const env of [{ [key]: overlongAddress }, {}]) {
    const original = { ...env };
    configureElectronSystemBus(env, 'linux', () => false);
    assert.deepEqual(env, original);
  }
});

test('Electron leaves the bus address alone outside Linux even when a system socket exists', () => {
  for (const platform of ['darwin', 'win32']) {
    for (const env of [{}, { [key]: overlongAddress }]) {
      const original = { ...env };
      configureElectronSystemBus(env, platform, () => true);
      assert.deepEqual(env, original);
    }
  }
});

function launchedEnvironment(env) {
  const script = `process.stdout.write(JSON.stringify({ address: process.env.${key} ?? null, marker: process.env.${marker} ?? null }))`;
  const result = spawnSync(process.execPath, [launcher, '-e', script], {
    env: { ...env, ISAACSIM_EGL_PRESENTATION: '0', ISAACSIM_ELECTRON_EXECUTABLE: process.execPath },
    encoding: 'utf8',
    timeout: 10000,
  });
  assert.equal(result.error, undefined);
  assert.equal(result.status, 0, result.stderr);
  return JSON.parse(result.stdout);
}

test('the launcher configures the system bus in the environment Electron starts with', () => {
  const inherited = { ...process.env, [marker]: 'value:/stale' };
  delete inherited[key];
  const socket = ['/run/dbus/system_bus_socket', '/var/run/dbus/system_bus_socket'].find((path) =>
    statSync(path, { throwIfNoEntry: false })?.isSocket(),
  );
  const expected =
    process.platform === 'linux' && socket
      ? { address: `unix:path=${socket}`, marker: 'unset' }
      : { address: null, marker: null };
  assert.deepEqual(launchedEnvironment(inherited), expected);
});
