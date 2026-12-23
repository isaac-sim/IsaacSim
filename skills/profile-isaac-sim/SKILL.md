---
name: profile-isaac-sim
description: "Use while writing or modifying substantial standalone Isaac Sim Python/C/C++ library operations to add ovperf instrumentation, and when measuring benchmark timings or tracing NVTX ranges."
license: Apache-2.0
metadata:
  author: Chris Dodd <info@nvidia.com>
---

# Profile standalone Isaac Sim libraries

## Purpose

Make substantial library operations observable and measure their cost without adding unnecessary work to hot paths.

## Prerequisites

Use a configured standalone library environment and the pinned `ovperf-collector` package. Native annotations
also need its matching SDK. Capture NVTX traces with Nsight Systems; local timings and collected duration series
do not require an attached profiler.

## Instrument library code

When generating or modifying substantial work in `source/libraries`, add profiling regions at useful operation
boundaries: simulation steps, batched sensor updates, rendering submissions, asset conversion, and expensive I/O.
Instrument production library implementations only. Do not add profiling annotations to tests, fixtures, test
helpers, or test runners. Tests may exercise instrumented production code and verify its behavior. When a test
target compiles production sources directly, link `${ISAACSIM_INSTRUMENTATION_TARGET}` so it uses the same
instrumentation headers and enable/disable choice as the owning production target.
Read [instrumentation.md](instrumentation.md) for the Python and C++ patterns, mode selection,
dependency requirements, and lifecycle constraints before adding annotations.
For permanent Python annotations, import `ovpc` from `isaacsim.common.profiling`. It supports
`NVTX`, `RECORD`, and their combination without requiring the collector at runtime.
Use the `isaacsim.common.profiling` native header `<isaacsim/common/profiling/Profiling.hpp>` and its
CMake target for native annotations; the collector behind them is optional. Preserve this optional
dependency contract throughout the libraries.
`isaacsim-common[profiling]` is the single opt-in for the pinned collector; do not add profiling extras
or required collector dependencies to other distributions. Benchmarking retains its required collector
dependency. Applications and benchmark runners use the collector's public API directly to own its lifecycle.

Prefer a few stable scopes around meaningful work. Skip trivial accessors, scalar math, per-element loops, and
duplicate Python/native scopes around the same operation. Keep instrumentation proportional to the operation;
do not expand an ordinary feature change into a repository-wide annotation sweep.

Use explicit modes. `NVTX` is the default choice for trace-only annotations; add `RECORD` when collected duration
series are needed. Request `NVTX | RECORD` at operations that support either capture policy; independent runtime
filters select which output is active. Complete captured NVTX ranges also preserve individual durations, so
RECORD is not required to recover a distribution from an Nsight trace. Do not use the upstream default `ALL` for
permanent annotations: its `TIMING` bit reads the clock even without collector initialization. Runtime filtering
is cheap but is not zero overhead, especially through Python's ctypes boundary. Verify overhead before making
a stronger claim.

The application or benchmark runner owns collector initialization, filters, collection, and shutdown. Instrumented
library functions only open and close regions. Prefer `@ovpc.profile` for whole synchronous Python functions,
with string categories and explicit modes. To enable profiling, the application must call `ovpc.configure`
before the first decorated import. The first decoration freezes configuration, including when disabled; later
`configure` calls fail.
Disabled decorators return the original callable and cannot be enabled later in that process. Configure
both modes at startup when runtime switching is required; filters cannot add a capability that decoration
excluded. Explicit `Region` contexts require an installed collector, so reserve them for profiling tools and
benchmark runners that already depend on it; libraries use the decorator from `isaacsim.common.profiling`.
For compiled-out C/C++ annotations, use the shared macros with `OVPC_ENABLE_INSTRUMENTATION=0`; direct API calls
are unaffected.

## Review instrumentation coverage

Before committing or handing off production library changes, inspect the changed operations even when the diff
contains no profiling annotations. For each substantial operation, add an appropriate scope, identify an existing
scope that already measures the intended work, or explain why instrumentation is unsuitable. A scope on a caller
does not cover an independently callable operation unless all relevant entry paths pass through it.

Confirm stable subsystem categories and operation names, explicit modes, balanced lifetimes, and application-owned
collection. Follow the naming conventions in [instrumentation.md](instrumentation.md). Keep trivial operations,
duplicate forwarding scopes, per-element loops, and all test code excluded. Briefly report coverage and any
deliberate omissions in the change summary; no separate coverage manifest is required.

Formatting and clang-tidy do not check whether meaningful work is observable. This review is a required agent
workflow step, not a claim that an automated coverage checker exists. Run focused behavior and mode checks when
annotations change; routine code development does not require the full live-agent evaluation pipeline.

## Measure performance

Use the configured or installed library environment and the `ovperf-collector` Python API
in a normal process. `isaacsim.performance.benchmarking` owns benchmark lifecycle, named
measurements, and reports; read its module docs and public examples before selecting calls. Before running an
existing benchmark, inspect its manifest and entry-point arguments or safe `--help` output for the accepted inputs.
Enable NVTX or automatic profiler detection when markers are needed. NVTX is the supported tracing backend.

Record the workload, build profile, dependency versions, inputs, warmup, and measurement count.
Compare the same workload and environment before and after a change. A CPU-only benchmark does
not require a GPU or GPU frame-time measurement.

For instrumentation changes, compare uninstrumented, disabled, and enabled execution in the same optimized build.
Warm registration and native loading before timing steady-state calls; report startup separately when relevant.
Check that scopes close on exceptions and early returns, filtered lazy labels are not evaluated, and enabling
capture produces the expected labels. Keep resource sampling and GPU synchronization out of hot paths. A CPU
region around GPU submission measures host submission time; use GPU events or Nsight for device execution time.

Use `validation-diff-gifs` when a performance change also affects captured images.

For sensor benchmark setup and commands, see `docs/isaacsim_libraries/benchmarks.rst`.

## Limitations

Runtime category filtering still executes annotation checks; it does not prove zero overhead. CPU regions do not
measure asynchronous GPU execution. Compare timings only for equivalent workloads and capture settings.

## Troubleshooting

| Symptom | Check |
|---|---|
| Native library cannot load | Verify the pinned wrapper, native library, and SDK match. |
| No trace ranges or duration series | Check requested modes, category filters, and the application's NVTX/collection gates. |
| Collector already initialized | Use the existing lifecycle owner; do not initialize a second collector inside a benchmark. |
