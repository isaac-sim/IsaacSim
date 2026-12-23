// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// The argument vector main.cts starts the host with.
//
// Its own file so the vector is testable: main.cts pulls in Electron, so anything decided
// inside it can only be checked by reading it. Same reason host-teardown.cts is separate.
//
// The app supplies HOW its host is launched (`launcher`, through its manifest); the
// framework supplies the flags every host speaking this HTTP protocol takes. One of those
// is load-bearing in a way that is invisible from here. `--ui-backend` defaults to
// `native` on the host, which makes it launch a client of its own; a window that spawns a
// host that spawns a second window is not a failure anything reports -- both windows
// work, both talk to the same host, and the only symptom is that there are two of them.

import { restoreHostSystemBus } from './dbus-launch.cjs';
import { restoreHostGraphicsEnvironment } from './graphics-launch.cjs';

/**
 * Build the argv for the app's host.
 *
 * @param options
 * @param options.launcher Leading arguments after the interpreter, from the
 *   app manifest -- e.g. `[source/cli/_run.py, 'run', '<example>', '--']`.
 * @param options.port Host port.
 * @param options.extra App-specific host arguments, appended last.
 * @returns Arguments after the interpreter.
 */
function hostArgs({
  launcher,
  port,
  extra = [],
}: {
  launcher: readonly string[];
  port: number;
  extra?: readonly string[];
}) {
  if (!Array.isArray(launcher) || launcher.length === 0) {
    throw new TypeError('hostArgs: launcher must be a non-empty array');
  }
  return [
    ...launcher.map(String),
    '--serve',
    '--port',
    String(port),
    // THIS window is the client, so the host must not open another. `web` is the host's
    // own name for "serve, open no window".
    '--ui-backend',
    'web',
    ...extra.map(String),
  ];
}

//: Environment variable carrying the launch token to a host this window starts. The host
//: requires it at /connect for the authoring role, so another local process that finds the
//: port cannot connect as the app and delete files through the content browser.
const TOKEN_VARIABLE = 'ISAACSIM_APP_TOKEN';

/**
 * The environment for the app's host.
 *
 * @param base The inherited environment, normally process.env.
 * @param appEnv The app manifest's host environment.
 * @param token The launch token.
 * @returns The merged environment, with the token last so nothing overrides it.
 */
function hostEnvironment(base: NodeJS.ProcessEnv, appEnv: NodeJS.ProcessEnv = {}, token: string) {
  if (typeof token !== 'string' || token.length < 16) {
    throw new TypeError('hostEnvironment: token must be a string of at least 16 characters');
  }
  const inherited = restoreHostGraphicsEnvironment(base);
  restoreHostSystemBus(inherited);
  return { ...inherited, ...appEnv, [TOKEN_VARIABLE]: token };
}

export { hostArgs, hostEnvironment, TOKEN_VARIABLE };
