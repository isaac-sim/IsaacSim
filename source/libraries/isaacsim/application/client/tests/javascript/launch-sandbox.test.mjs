// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

import assert from 'node:assert/strict';
import { spawnSync } from 'node:child_process';
import { test } from 'node:test';
import { fileURLToPath } from 'node:url';

const launcher = fileURLToPath(new URL('../../dist/electron/launch.cjs', import.meta.url));

function launchFixture(script, executable = process.execPath) {
  return spawnSync(process.execPath, [launcher, '-e', script], {
    env: { ...process.env, ISAACSIM_EGL_PRESENTATION: '0', ISAACSIM_ELECTRON_EXECUTABLE: executable },
    encoding: 'utf8', timeout: 10000,
  });
}

test('launcher preserves a split Chromium sandbox error and adds administrator setup guidance', {
  skip: process.platform !== 'linux',
}, () => {
  const result = launchFixture(`
    process.stderr.write('The SUID sandbox helper binary was found, but is not ');
    setTimeout(() => {
      process.stderr.write('configured correctly. Rather than run without sandboxing I am aborting now.\\n');
      process.exitCode = 23;
    }, 20);
  `);
  assert.equal(result.error, undefined);
  assert.equal(result.status, 23);
  assert.match(result.stderr, /The SUID sandbox helper binary was found, but is not configured correctly/);
  assert.match(result.stderr, /one-time administrator setup/);
  assert.ok(result.stderr.includes(`Electron executable: ${process.execPath}`));
  assert.match(result.stderr, /See "Set up the Electron runtime"/);
  assert.match(result.stderr, /\/docs\/security\/apparmor-userns-restrictions\.md/);
  assert.doesNotMatch(result.stderr, /source\/libraries\/.*(?:README\.md|setup\.rst)/);
  assert.match(result.stderr, /--ui-backend web/);
});

test('launcher explains missing namespace sandbox support', { skip: process.platform !== 'linux' }, () => {
  const result = launchFixture("process.stderr.write('No usable sandbox!'); process.exitCode = 1;");
  assert.equal(result.status, 1);
  assert.match(result.stderr, /Electron could not initialize its Linux sandbox/);
});

test('launcher preserves unrelated failures without suggesting AppArmor changes', () => {
  const result = launchFixture("process.stderr.write('Host startup failed'); process.exitCode = 7;");
  assert.equal(result.status, 7);
  assert.equal(result.stderr, 'Host startup failed');
});

test('launcher does not suggest AppArmor changes after a successful launch', () => {
  const result = launchFixture("process.stderr.write('No usable sandbox! (test log)');");
  assert.equal(result.status, 0);
  assert.equal(result.stderr, 'No usable sandbox! (test log)');
});

test('launcher reports a missing executable without suggesting AppArmor changes', () => {
  const result = launchFixture('', `${process.execPath}.missing-isaacsim-test`);
  assert.equal(result.status, 1);
  assert.match(result.stderr, /ENOENT/);
  assert.doesNotMatch(result.stderr, /AppArmor/);
});
