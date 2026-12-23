..
   SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
   SPDX-License-Identifier: Apache-2.0

   Licensed under the Apache License, Version 2.0 (the "License");
   you may not use this file except in compliance with the License.
   You may obtain a copy of the License at

   http://www.apache.org/licenses/LICENSE-2.0

   Unless required by applicable law or agreed to in writing, software
   distributed under the License is distributed on an "AS IS" BASIS,
   WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
   See the License for the specific language governing permissions and
   limitations under the License.

.. _isaacsim-performance-library:

======================
isaacsim-performance
======================

Use ``isaacsim.performance.benchmarking`` to write and run benchmarks without Kit. The module
comes with ``isaacsim-performance`` (CMake group ``isaacsim_performance``). Use the ``benchmark``
API to define benchmarks for operations, subsystems, or workflows, collect named measurements, and
save the results as JSON.

Operation benchmarks calibrate their batch size before measurement. Subsystem and workflow
benchmarks run one unit of work per sample or frame. Every scope supports warmup, deterministic
random seeds, synchronous or asynchronous targets, lifecycle hooks, validation, and optional
process, GPU, and simulation metrics.

.. literalinclude:: snippets/operation.py
   :language: python
   :start-after: # [start-operation]
   :end-before: # [end-operation]

To select the default result root, set ``ISAACSIM_BENCHMARK_OUTPUT_DIR``. To select a specific path,
pass it with ``output``. For in-memory results, use ``save=False``. Request the ``process``,
``gpu``, or ``simulation`` metric profile from a benchmark decorator. For GPU metrics, an NVIDIA GPU
must be visible to NVIDIA Management Library (NVML), loaded by ``ovperf-collector``.

.. _isaacsim-performance-resource-collection:

Resource collection
===================

``ovperf-collector`` is a required dependency on Linux x86_64/aarch64 and Windows x86_64. Use the
version pinned in the project's dependency settings. For native Linux wheels, glibc 2.35 or newer is
necessary. A missing package, version mismatch, initialization failure, or unavailable required GPU
observation makes the run invalid. There is no backend selector or fallback provider.

Unless you request capture, benchmarks without process or GPU profiles skip resource queries. The
``ovperf-collector`` still initializes its native domain for tracing. The benchmark runner owns
lifecycle, timing, statistics, and metric reduction. CPU time keeps ``time.process_time()``
precision. Resource observations occur outside each sample's stopwatch interval. GPU utilization
uses NVML utilization. Device memory includes NVML reserved memory. The runner omits unavailable
optional RSS or process VRAM values. Process activity is independent of VRAM availability. Unknown
GPU activity makes the run invalid because device metrics cannot be attributed reliably. When both
boundaries confirm that the process is inactive on every GPU, process VRAM is zero and device
metrics are omitted. Incomplete GPU discovery fails before calibration or warmup. A GPU is not
necessary for benchmarks without GPU metrics.

``device_gpu_utilization`` and ``device_vram_used_mib`` can include activity and allocations from
other processes on the selected GPUs, so control background load before benchmarking.

For GPU profiles, ``environment.collector.gpu_memory_architecture`` maps NVML device indices to
``"unified"``, ``"dedicated"``, or ``"unknown"``. During initialization, the runner queries the CUDA
integrated-device attribute once. It matches devices by PCI bus ID without a CUDA context. An
unavailable driver, device mapping, or attribute gives ``"unknown"``. A failed memory query alone
does not identify unified memory.

On confirmed unified-memory devices such as GB10, the CPU and GPU share system memory. Device VRAM
is not applicable, so ``device_vram_used_mib`` is omitted while the benchmark continues to collect
timing and other requested metrics. If selected devices mix unified and dedicated memory, the
aggregate device VRAM metric is also omitted rather than reporting a partial total. System RAM is
not substituted for VRAM. ``process_vram_used_mib`` keeps the NVML per-process GPU allocation value
when available. On unified devices, those allocations are in shared system memory. Required
utilization and PID-attribution checks still apply.

By default, native collection uses fresh boundary snapshots without a periodic sampler. For
continuous sampling during warmup and measurement, set ``capture_collector=True``. This also writes
a JSON artifact beside the result. ``WARMUP`` and ``MEASURE`` ranges distinguish the phases.
``lifecycle.warmup_ms`` reports warmup duration. Measured KPI statistics and the sidecar's boundary
``samples`` exclude warmup. For capture, you must use ``save=True``.

Native collection keeps the collector's enabled-by-default CPU, frequency, memory, I/O, and GPU
metrics. GPU KPIs use the default utilization metric with GPM disabled, preserving NVML utilization
semantics. Capture includes GPU sources even without a GPU KPI profile, and its sidecar keeps the
collected series independently of the result's requested KPI fields. Nsight captures can mirror
these series as NVTX counters when ``OVPC_NVTX_COUNTERS=1`` is set before starting the process.

.. _isaacsim-performance-collector-example:

Run and inspect a capture
=========================

This example runs on Linux x86_64/aarch64 and Windows x86_64 with the required ``ovperf-collector``
dependency installed. Replace the sleep with completed application work. The runner does not
synchronize GPU work on the application's behalf.

.. literalinclude:: snippets/capture.py
   :language: python
   :start-after: # [start-capture]
   :end-before: # [end-capture]

Add ``"gpu"`` to ``metrics`` when GPU observations are necessary. In an existing event loop, use
``await benchmark.run_async(...)`` with the same options.

The capture example writes:

.. code-block:: text

   result.json                         # KPI samples, statistics, named regions, status
   result.<unique-id>.collector.json    # native history and exact boundary observations

``result.json`` contains three measured KPI samples. Metric samples and all statistical summaries
exclude warmup. Named timing regions keep warmup observations with ``phase="warmup"`` alongside
``phase="measurement"`` observations. Their ``sample`` indices start at zero within each phase, so
use both fields when plotting regions across warmup and measurement. ``metrics.items`` contains the
recorded values, and ``regions.update`` contains the named timing region. Repeated
``benchmark.record()`` calls with the same name and unit are averaged within each sample. Nested
``benchmark.measure()`` names form paths such as ``update/physics`` in ``regions``. They do not
create files.

.. _isaacsim-performance-collector-output:

Result and capture files
========================

Results use ``isaacsim.performance.benchmarking.result.v3``. The field layout is unchanged. The
version distinguishes corrected CPU boundaries and GPU attribution from historical v2 results.
Consumers that validate the schema must accept v3. The optional artifact's basename is in
``environment.collector.artifact``. When you move files, keep the artifact beside the result. Its
``isaacsim.performance.benchmarking.collector.v1`` document contains the native run and the exact
before/after inputs used for each result sample. Fresh snapshot timestamps use absolute monotonic
seconds. Native run timestamps are relative to collector initialization. Do not substitute periodic
averages for the result's boundary-based metrics.

When GPU metrics are enabled, collector artifacts can contain GPU memory series for other
NVML-visible PIDs. More recorded process series and longer captures can increase artifact size.

The ``before.process_cpu_seconds`` and ``after.process_cpu_seconds`` values bracket the workload
stopwatch interval. The runner takes their attached resource snapshots outside that interval. CPU
KPIs exclude synchronous resource queries. They include CPU consumed by all process threads during
the workload, including the periodic sampler when capture is enabled. Compare runs with the same
capture setting.

Each captured run writes a separate artifact. Overwriting an explicit result path keeps earlier
artifacts so readers holding the previous result can still open them. When you keep run history, you
should use the unique default result paths. Remove old results and artifacts together according to
your retention policy.

.. _isaacsim-performance-collector-tracing:

Tracing and collector ownership
===============================

``ovperf-collector`` emits native NVTX ranges for ``MEASURE`` and each ``sample/<index>`` in the
``isaacsim.performance.benchmarking`` domain, including with the default ``metrics=()``. Timing-only
runs initialize the native domain without querying resources or starting periodic collection.

The runner owns initialization for one run and rejects an already initialized collector. Before you
request the benchmark runner, close the application's existing collector.

NVTX is enabled automatically under ``nsys profile``. This is independent of ``capture_collector``:
Nsight can show the ranges with periodic capture disabled. The runner does not mirror
``benchmark.record()`` values as NVTX counters or ``benchmark.measure()`` regions as NVTX ranges.
Both remain in ``result.json``.

Use one ``benchmark.run()`` call per result. Its optional capture covers the warmup and MEASURE
phases and ends before validation and teardown. Do not start a second collector inside the benchmark
to create sessions or exports.

See the `collector usage guide
<https://github.com/NVIDIA-Omniverse/ovperf/blob/main/packages/ovperf-collector/docs/usage.md>`_ for
direct collector sessions, scoped exports, custom NVTX counters, and timing helpers when using the
collector independently of this runner.
