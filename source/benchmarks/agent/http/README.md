# Agent HTTP benchmark

Measure scripted calls to a local sim_viewer host without a model in the loop.
Each run starts a fresh host, opens one visible viewport, and starts physics playback.
The default scene is the viewer's `falling_cube.usda`.
No Electron build or window is needed.

## Run

This benchmark declares `applications.sim_viewer.host` as a target dependency.
Install {ref}`isaacsim-cli <isaacsim-libraries-cli>`, then run these commands from the workspace directory:

```text
isaacsim-cli build benchmarks.agent.http
isaacsim-cli run benchmarks.agent.http -- --operation health --output /tmp/agent-health.json
isaacsim-cli run benchmarks.agent.http -- --operation state --output /tmp/agent-state.json
isaacsim-cli run benchmarks.agent.http -- --operation frame --output /tmp/agent-frame.json
isaacsim-cli test benchmarks.agent.http
```

These commands download missing sources first.
`isaacsim-cli download benchmarks.agent.http` downloads the same sources without a build.
The sources are the benchmark, the host, and the host's sample scenes. The viewer frontend is not included.
A download does not install packages or start a process.
In a source checkout, use `./isaacsim-cli.sh` or `.\isaacsim-cli.bat` from the repository root instead.

The workspace includes `source/applications/apps/sim_viewer/host/` at its original relative path.
The CLI makes each dependency's directory importable automatically.
The benchmark imports `sim_viewer` from the host dependency to locate its script.
The benchmark does not modify Python import paths.

For manual execution, install compatible Isaac Sim libraries and the declared external packages in the active Python environment.
Acquire both targets, then set the host import root outside the example:

```text
PYTHONPATH=/absolute/workspace/source/applications/apps/sim_viewer/host python /absolute/workspace/source/benchmarks/agent/http/main.py --operation health
```

On Windows, set `PYTHONPATH` in the shell before running Python.
Use absolute paths when running from another working directory.

## Workloads and boundaries

| `--operation` | One completed operation |
| --- | --- |
| `health` | GET `/health`, decode JSON, require `ok=true`. |
| `state-poll` | GET `/state` and decode host/lifecycle JSON. |
| `capabilities` | GET `/capabilities` and decode JSON. |
| `state` | Read typed world state at the owner's latest sealed time in one request, decode columns, require every requested path and attribute. |
| `frame` | Long-poll `/frame` with the previous frame ID, decode the image, require a strictly newer ID and the requested dimensions. |

The benchmark retries a state read if the host returns `416`. When you request the latest
state, this can happen only before the host finishes its first step. Retries count toward
the operation's latency and stop at the `--timeout` deadline. A request already in progress
can finish after that deadline. The benchmark never retries control commands. Other failures,
including frame timeouts, invalidate the run.

All workloads renew the managed viewport through GET `/managed-viewports` every 20 seconds between calls.
This also covers warmup and viewport readiness waits, before the viewport's 60-second inactivity lease expires.
Renewal stays outside individual call latency and host CPU probes; measured-batch throughput includes its overhead.
A missing viewport or failed renewal invalidates the run; the benchmark never reopens it or retries frame 404s.

The standard benchmark JSON contains per-sample latency and summaries.
`operation.latency` measures the call through JSON/image decoding and validation, in milliseconds.
`operation.throughput` reports completed operations per second across the measured batch, including probes and gaps between samples.
It excludes setup, warmup and the final status read, and appears once in the last sample.
Only valid runs establish successful-operation throughput; failures invalidate the result.
Workflow sample time also includes metric recording and host resource probes.
The last sample also includes a final status read, outside `operation.latency`.
Setup, warmup, and teardown are outside measured samples.
The harness reads simulation time after warmup and at the end of the last operation.
Validation requires progress between these snapshots, not during collector cleanup or a later wait.
A short run can finish before physics advances, especially under CPU contention; increase `--measured-frames`.
A failed progress check reports both simulation-clock values in nanoseconds.

`host.cpu_time` reports host CPU milliseconds consumed during each sample.
`host.rss` reports the host resident bytes after each sample, not a peak.
These measure the subprocess, not the caller. They do not include GPU time or GPU memory.
`response.bytes` reports encoded frame bytes.
`state.retention_retries` reports retried `416` reads.
`frame.skipped_publications` reports frame-ID gaps, not stale images or encoder drops.

## Options

- `--renderer lite.gl|full.rtx`: rendering backend; default OpenGL.
- `--scene PATH`: another USD scene; empty uses the viewer sample scene.
- `--paths /World/Cube,...` and `--attributes size,...`: explicit world-state read projection.
  Every requested attribute must exist on every requested prim. Increase the projection or use a larger scene for scaling tests.
- `--width 320 --height 240`: viewport and expected image dimensions.
- `--timeout 10`: request limit for warmup and measurement and the frame wait limit, in seconds (positive and at most 30).
- `--startup-timeout 300`: host and viewport readiness budget in seconds.
  The host can start accepting connections while the renderer is still loading.
  During setup, each socket timeout is the lesser of 60 seconds and the remaining startup budget.
  The server-side frame wait still uses `--timeout`.
- `--warmup-frames 5 --measured-frames 100`: operation counts, not simulation-frame counts.
- `--output PATH`: standard benchmark result destination.

Compare matching scene, projection, resolution, renderer, warmup, and cache conditions.
Use ten fresh-process runs for comparisons. Smoke tests use five warmup calls and no performance thresholds.
Polling smoke tests measure 2,000 calls to overlap playback under load; state and image tests measure 100 calls.

## Limits

This is one local caller using a new HTTP connection per request, with one operator controlling playback.
It measures usable client responses, not server-only service latency or actual agent call frequencies.
Polling and state reads keep a viewport active, so they include the same background rendering load as image capture.
PNG is fixed to keep decoding and validation reproducible; these results do not represent other codecs or transports.

A newer frame ID does not measure observation age at use. The host does not expose an aligned capture wall timestamp.
Simulation slowdown needs a matched idle-host baseline and is not inferred from request latency.
The default state projection reads the static `size` attribute.
Remote access, TLS/authentication review, other APIs, concurrent observers, step-and-read, writes, startup,
reset, and streaming remain future workloads. Do not expose the loopback host directly on a network.
Host launch output is discarded because it can contain credentials; a readiness timeout reports only its deadline failure.
