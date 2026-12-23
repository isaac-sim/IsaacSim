// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// Turning the host's startup markers into something to show the user.
//
// The window appears in under a second and the first pixel takes another eleven. A blank
// window for that long reads as broken; the same wait with the current phase named reads
// as loading. The ovui viewers look better here largely because they show NO window until
// they are nearly ready -- this app cannot do that without giving up its fast start, so
// it says what it is doing instead.
//
// Its own file, and not inside main.cts, because main.cts pulls in Electron and so cannot
// be imported by a test.

//: Marker prefix agreed with the host: `STARTUP <phase> <seconds>` on stdout.
const MARKER = 'STARTUP';

//: What each phase is called in the window. Deliberately about the WAIT, not the
//: internals: "starting the renderer" is a thing a user can believe takes ten seconds,
//: where "runtime" is jargon that explains nothing.
const LABELS: Record<string, string> = {
  runtime: 'Starting the simulation runtime…',
  scene: 'Opening the scene…',
  //: The wait for the Store's first world. Named for what takes the time -- a scene
  //: composing remote references downloads them here, measured at 53.7 s cold, and a
  //: minute of silence reads as a hang.
  world: 'Loading scene assets…',
  service: 'Connecting…',
  first_frame: 'Rendering…',
};

//: What the host is doing BEFORE it reaches its own phases, recognised from the launcher's
//: output. Measured: `STARTUP runtime` does not arrive until ~11.7 s, so without these the
//: window has nothing to say for the great majority of the wait it is meant to explain.
//:
//: Ordered, first match wins. Deliberately coarse -- these describe someone else's output
//: and will drift; a wrong-but-plausible phase is recoverable, a crash on an unexpected
//: line is not.
const LAUNCHER_PHASES: readonly (readonly [RegExp, string])[] = [
  [/Install developer component|Examples environment/, 'Preparing the environment…'],
  [/Building CXX|Linking|nvcc/, 'Building…'],
  [/Configuring done|Generating done|Build files have been written/, 'Configuring…'],
  [/Staging the domain-separated/, 'Staging the runtime…'],
];

/**
 * What the window should say, given one line of host output that is not a marker.
 *
 * @param line One line of the host's stdout.
 * @returns A label, or null if the line says nothing useful.
 */
function launcherPhase(line: string) {
  for (const [pattern, label] of LAUNCHER_PHASES) {
    if (pattern.test(line)) return label;
  }
  return null;
}

/**
 * The phase named by one line of host output, or null if it is not a marker.
 *
 * @param line One line of the host's stdout.
 */
function parseStartupMarker(line: string) {
  const match = /^\s*STARTUP\s+(\w+)\s+([0-9.]+)\s*$/.exec(line);
  if (!match) return null;
  const phase = match[1]!;
  const seconds = match[2]!;
  // A phase with no label is still a valid marker -- some are emitted for diagnostics
  // and deliberately say nothing to the user, because by then there are already pixels
  // on screen.
  return { phase, seconds: Number(seconds), label: LABELS[phase] ?? null };
}

/**
 * The label the window should show for one line of host output, or null to leave it alone.
 *
 * `settled` is the whole point of this function. Startup labels describe a wait, and once
 * the host has reported ready that wait is over -- but the host keeps talking. `first_frame`
 * is marked from the render loop, which genuinely races SERVICE_READY, so on an unlucky run
 * it prints AFTER the host is up. Applied blindly that walked the status backwards from
 * ready to starting, and the renderer reads any non-ready status as the host going away:
 * it closed the session, stopped polling, and nothing ever set ready a second time. The
 * stage tree, the content browser and the play button all went dead on a working host.
 *
 * So this is the door: once startup is over, nothing on stdout may reopen it.
 *
 * @param line One line of the host's stdout.
 * @param settled Whether the host has already reported ready (or died).
 * @returns A label to show, or null to leave the status alone.
 */
function startupLabel(line: string, settled: boolean) {
  if (settled) return null;
  const marker = parseStartupMarker(line);
  // A marker line is never also a launcher line, so a marker without a label means
  // "say nothing", not "keep looking".
  if (marker) return marker.label;
  return launcherPhase(line);
}

export { startupLabel, parseStartupMarker, launcherPhase, MARKER, LABELS, LAUNCHER_PHASES };
