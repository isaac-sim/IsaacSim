// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// Reading the host's startup markers.
//
// The window appears in under a second and the first pixel takes another eleven. Blank
// for that long reads as broken; naming the phase reads as loading. The ovui viewers look
// better here mostly because they show no window until they are nearly ready — this app
// keeps its fast start and says what it is doing instead.

import { present } from '../helpers/assertions.ts';
import { test } from 'node:test';
import assert from 'node:assert/strict';

import phase from '../../dist/electron/startup-phase.cjs';

const { parseStartupMarker, LABELS } = phase;

test('a marker yields its phase, offset and label', () => {
  assert.deepEqual(parseStartupMarker('STARTUP scene 9.46'), { phase: 'scene', seconds: 9.46, label: LABELS.scene });
});

test('ordinary host output is not a marker', () => {
  // Host stdout is mostly cmake and component installs; none of it may be mistaken for
  // a phase, or the window would show build noise as its status.
  for (const line of [
    '[host] serving http://127.0.0.1:8214',
    'Install developer component: isaacsim_common-runtime',
    'SERVICE_READY',
    '-- Configuring done (0.4s)',
  ]) {
    assert.equal(parseStartupMarker(line), null, line);
  }
});

test('a marker with no user-facing label is still parsed', () => {
  // Some phases are emitted for diagnostics only. By then pixels are on screen, and
  // narrating them would be noise -- but they must still parse, or the caller cannot
  // tell "not a marker" from "nothing to say".
  const parsed = parseStartupMarker('STARTUP diagnostics_ready 16.52');
  assert.equal(present(parsed).phase, 'diagnostics_ready');
  assert.equal(present(parsed).label, null);
});

test('every labelled phase is one a user could believe', () => {
  // The labels describe the WAIT, not the internals. A phase called "runtime" explains
  // nothing to someone watching an empty window.
  for (const label of Object.values(LABELS)) {
    assert.match(label, /…$/, `${label} should read as in-progress`);
    assert.ok(!/runtime host|ovrtx|nvenc|cmake/i.test(label), `${label} leaks internals`);
  }
});

test('the phases cover the whole wait, in order', () => {
  // Each is a real boundary in the measured startup: runtime open, scene open, the wait
  // for the Store's first world, HTTP up, first frame. A gap would leave the window
  // showing a stale phase for seconds -- and `world` can be a minute on a scene whose
  // references are downloaded, which is the longest silence of the lot.
  assert.deepEqual(Object.keys(LABELS), ['runtime', 'scene', 'world', 'service', 'first_frame']);
});

test('malformed markers are rejected rather than half-read', () => {
  for (const line of ['STARTUP', 'STARTUP scene', 'STARTUP scene abc', 'STARTUPscene 1.0']) {
    assert.equal(parseStartupMarker(line), null, line);
  }
});

test('surrounding whitespace does not defeat it', () => {
  // Chunks are split on newlines and may carry indentation or a stray carriage return.
  assert.equal(present(parseStartupMarker('  STARTUP first_frame 11.89  ')).phase, 'first_frame');
});

// Before the host reaches its own phases. Measured: `STARTUP runtime` does not arrive
// until ~11.7 s, so the markers alone label only the last two seconds of an eleven-second
// wait -- the launcher's own output is all the window has for the rest of it.

test('launcher output is recognised while the host is still starting', () => {
  const { launcherPhase } = phase;
  assert.equal(
    launcherPhase('Install developer component: isaacsim_common-runtime'),
    'Preparing the environment\u2026',
  );
  assert.equal(launcherPhase('[1/52] Building CXX object'), 'Building\u2026');
  assert.equal(launcherPhase('-- Configuring done (0.4s)'), 'Configuring\u2026');
  assert.equal(launcherPhase('[1/3] Staging the domain-separated ov.runtime package'), 'Staging the runtime\u2026');
});

test('lines that say nothing useful produce no label', () => {
  // Most host output is noise; a label per line would make the window flicker through
  // meaningless states.
  const { launcherPhase } = phase;
  assert.equal(launcherPhase('--   Libraries: ovphysx::ovphysx'), null);
  assert.equal(launcherPhase(''), null);
  assert.equal(launcherPhase('SERVICE_READY'), null);
});

test('launcher labels read like the host phases', () => {
  // Same voice, since they appear in the same place, one after another.
  for (const [, label] of phase.LAUNCHER_PHASES) {
    assert.match(label, /\u2026$/, label);
  }
});

test('an unexpected line cannot throw', () => {
  // These patterns describe someone else's output and will drift. A wrong-but-plausible
  // phase is recoverable; an exception in the host's stdout handler is not.
  const { launcherPhase, parseStartupMarker } = phase;
  for (const odd of ['', '   ', ' ', 'STARTUP '.repeat(50)]) {
    assert.doesNotThrow(() => {
      launcherPhase(odd);
      parseStartupMarker(odd);
    });
  }
});

// -- the door closes at ready ------------------------------------------------
//
// `first_frame` is marked from the render loop and SERVICE_READY is printed by the main
// thread once the service is up, so which lands first is a genuine race. When it lost, the
// label was applied to a host that was already running: status went ready -> starting, the
// renderer took that for the host going away and closed the session, and nothing ever set
// ready again. Stage tree, content browser and play button all dead on a healthy host.

test('a startup marker after ready does not relabel a running host', () => {
  assert.equal(phase.startupLabel('STARTUP first_frame 12.4', true), null);
});

test('the same marker before ready still labels the wait', () => {
  assert.equal(phase.startupLabel('STARTUP first_frame 12.4', false), 'Rendering…');
});

test('launcher chatter after ready does not relabel a running host', () => {
  assert.equal(phase.startupLabel('[  9%] Building CXX object foo.o', true), null);
});

test('every labelled phase is silenced once settled', () => {
  for (const name of Object.keys(phase.LABELS)) {
    assert.equal(phase.startupLabel(`STARTUP ${name} 1.0`, true), null, `${name} must not relabel a running host`);
  }
});

test('markers with no label say nothing either way', () => {
  assert.equal(phase.startupLabel('STARTUP diagnostics_ready 7.3', false), null);
});

test('an ordinary log line is not a phase', () => {
  assert.equal(phase.startupLabel('serving  http://127.0.0.1:8214', false), null);
});

// -- the wait for the first world ---------------------------------------------
//
// A View cannot open until the Store publishes a world, and that is a property of the
// scene: 0.57 s local, 53.7 s for one whose references the resolver downloads. The window
// has to say something during that, or a minute of silence reads as a hang -- which is
// the whole reason these phases exist.

test('the world wait is a named phase', () => {
  assert.equal(phase.startupLabel('STARTUP world 12.0', false), 'Loading scene assets…');
});

test('it is still silenced once the host is up', () => {
  assert.equal(phase.startupLabel('STARTUP world 12.0', true), null);
});
