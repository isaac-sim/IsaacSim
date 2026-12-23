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

.. _isaacsim-libraries-benchmarking:

==========
Benchmarks
==========

Compare simulation and control throughput on reference hardware. Then use the commands below to
measure your own workloads with ``isaacsim.performance.benchmarking``.

.. include:: benchmarks/_catalog.txt

.. _isaacsim-libraries-benchmarking-kpis:

Simulation and control KPIs
===========================

Rendering is disabled and physics uses a 0.005 s timestep (200 Hz of simulated time). Each
configuration uses ten fresh-process trials, each with 100 excluded warmup frames and 1,000 measured
frames.

.. tab-set::

   .. tab-item:: GeForce RTX 5090

      .. list-table:: Simulation and control throughput
         :header-rows: 1
         :widths: 18 38 22 22

         * - KPI
           - Definition
           - CPU physics (FPS)
           - GPU physics (FPS)
         * - Manipulator SIL
           - One Franka with cuMotion control in the loop.
           - 1,990.2 ± 55.1
           - 345.5 ± 1.9
         * - Differential robot
           - One TurtleBot with differential control in the loop.
           - 2,337.0 ± 71.7
           - 518.7 ± 4.2
         * - OV Sim API (single process)
           - Falling cube with in-process physics stepping and position readback.
           - 10,626.7 ± 722.3
           - 4,979.5 ± 291.6
         * - OV Sim API (multi-process)
           - Falling cube with physics stepping and position readback over loopback gRPC.
           - 2,033.6 ± 271.6
           - 1,809.1 ± 120.0

      Values are mean FPS ± sample standard deviation across the ten trials.

      Physics published body poses to the stage on every step in these measurements. Since
      2026-12-10, the in-process benchmarks behind the "Manipulator SIL", "Differential robot" and
      "OV Sim API (single process)" rows (``benchmarks.robot_motion.cumotion.follow_target``,
      ``benchmarks.robot_motion.controllers.differential_drive`` and ``benchmarks.physics.manager.falling_cube``)
      leave publication off, because nothing renders, under the same result IDs. Do not compare their results
      from that date on with these rows.

      .. dropdown:: Measurement environment

         * Intel Core Ultra 9 285K, Ubuntu 24.04.4 LTS.
         * NVIDIA driver 580.178.04, Release build.
         * Python 3.12.13, OvPhysX 0.6.3, Warp 1.16.0, ovperf-collector 0.3.1.
         * Sequential trials with profiling disabled and existing asset and kernel caches.
           Desktop applications continued to run. No other benchmarks ran concurrently.
         * Robot assets from the NVIDIA S3 Isaac 6.1 root used for these measurements.

.. _isaacsim-libraries-benchmarking-run:

Run a benchmark
===============

Install :ref:`isaacsim-cli <isaacsim-libraries-cli>`. Then use the same workspace directory for the
commands below. Browse the :ref:`benchmark entries <isaacsim-libraries-benchmarking-entries>` for all
workloads.

The ``--`` separator passes the remaining arguments to the benchmark. For example, this command
lists the differential-drive benchmark's options:

.. code-block:: bash

   isaacsim-cli run benchmarks.robot_motion.controllers.differential_drive -- --help

.. note::

   Robot and joint-state benchmarks default to the `Isaac Sim 6.3 assets
   <https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/6.3>`_. The 6.1 and
   6.2 asset collections contained identical robot files for the measurements above. To use a local copy or mirror, set
   ``ISAACSIM_ASSET_ROOT`` to its root directory or URL. Keep the asset directory structure.

For options to compare package versions, run ``isaacsim-cli run --help``.

Simulation and control
----------------------

These commands measure TurtleBot3 differential control and physics without rendering, a
0.005 s timestep, 100 excluded warmup frames, and 1,000 measured frames. Each command runs one
trial. Use separate output paths for each device and trial. To reproduce the KPI sampling procedure,
repeat each configuration ten times.

.. tab-set::
   :sync-group: example-platform

   .. tab-item:: Linux
      :sync: linux

      .. code-block:: bash

         isaacsim-cli run benchmarks.robot_motion.controllers.differential_drive -- \
             --physics-device cpu --time-step 0.005 --warmup-frames 100 \
             --measured-frames 1000 --output /tmp/differential-cpu.json
         isaacsim-cli run benchmarks.robot_motion.controllers.differential_drive -- \
             --physics-device gpu --time-step 0.005 --warmup-frames 100 \
             --measured-frames 1000 --output /tmp/differential-gpu.json

   .. tab-item:: Windows
      :sync: windows

      .. code-block:: powershell

         isaacsim-cli run benchmarks.robot_motion.controllers.differential_drive -- `
             --physics-device cpu --time-step 0.005 --warmup-frames 100 `
             --measured-frames 1000 --output "$env:TEMP/differential-cpu.json"
         isaacsim-cli run benchmarks.robot_motion.controllers.differential_drive -- `
             --physics-device gpu --time-step 0.005 --warmup-frames 100 `
             --measured-frames 1000 --output "$env:TEMP/differential-gpu.json"

``--physics-device`` selects physics execution. CPU physics does not imply that all work runs on the
CPU: cuMotion still uses CUDA.

Agent HTTP calls
----------------

Measure local sim_viewer polling, typed world-state reads, or fresh decoded PNG frames.
Each run starts a separate host with one active viewport and physics playback.
The default workload uses the local falling-cube scene.
This benchmark declares the sim_viewer host as a target dependency.
The CLI downloads the host sources and sample scenes with the benchmark. It does not download or build the viewer frontend.
A download does not install packages or start a process.
Run from the workspace directory:

.. code-block:: bash

   isaacsim-cli run benchmarks.agent.http -- --operation health --output agent-health.json
   isaacsim-cli run benchmarks.agent.http -- --operation state --output agent-state.json
   isaacsim-cli run benchmarks.agent.http -- --operation frame --output agent-frame.json

``operation.latency`` includes request transport, response decoding, and validation.
The host CPU and resident-memory metrics measure the subprocess, not the caller.
These results do not measure server-only latency, observation age, or simulation slowdown.
They are not a numerical continuation of the historical gRPC stepping KPI above.
The benchmark launches ``source/applications/apps/sim_viewer/host/host.py`` from the workspace.
See the benchmark catalog entry for projection, resolution, timeout, and comparison options.

Sensor rendering
----------------

The camera, depth, lidar, and radar benchmarks measure rendering and optional sensor readback.
CPU readback maps output to host memory. It does not select CPU rendering. This command measures one
1280 × 720 camera with CPU readback.

.. tab-set::
   :sync-group: example-platform

   .. tab-item:: Linux
      :sync: linux

      .. code-block:: bash

         isaacsim-cli run benchmarks.sensors.camera -- \
             --num-sensors 1 --resolution 1280 720 --readback cpu \
             --warmup-frames 1 --num-frames 1000 --output /tmp/camera-benchmark.json

   .. tab-item:: Windows
      :sync: windows

      .. code-block:: powershell

         isaacsim-cli run benchmarks.sensors.camera -- `
             --num-sensors 1 --resolution 1280 720 --readback cpu `
             --warmup-frames 1 --num-frames 1000 --output "$env:TEMP/camera-benchmark.json"

The result is written to the selected JSON file, beside ``camera_ovrtx.log``. Resolution, sensor
count, render variables, readback device, and scan cadence affect the measured work. Before you
compare results, refer to each sensor's catalog page.

Choose a native or participant workflow
---------------------------------------

Use ``--driver`` to select the API that advances the workload. Each command below runs one trial
and writes a benchmark JSON file. From a source checkout, replace ``isaacsim-cli`` with
``./isaacsim-cli.sh`` on Linux or ``isaacsim-cli.bat`` on Windows.

For example, run two O3dyn robots through a physics participant, with transform publication:

.. code-block:: bash

   isaacsim-cli run benchmarks.physics.robots.o3dyn -- \
       --driver participant --publish-transforms --physics-device gpu --num-robots 2 \
       --time-step 0.016666666666666666 --warmup-frames 20 --num-frames 600 \
       --output results/o3dyn-participant.json

Change the driver and publication arguments to select another execution path. Other workload
arguments remain the same. Repeat each configuration with a separate output path for each trial.

.. list-table:: Execution paths
   :header-rows: 1
   :widths: 23 29 48

   * - Benchmark ID
     - Arguments
     - Work in a measured update
   * - ``benchmarks.physics.robots.o3dyn``
     - ``--driver manager --publish-transforms``
     - ``PhysicsManager.step()`` and transform publication; the default.
   * - Same
     - ``--driver manager --no-publish-transforms``
     - Manager physics step without transform publication.
   * - Same
     - ``--driver participant --publish-transforms``
     - ``simulation.step()`` with a physics participant, including transform publication.
   * - Same
     - ``--driver participant --no-publish-transforms``
     - Simulation scheduling and physics participant execution without transform publication.
   * - Same
     - ``--driver ovphysx``
     - Synchronous native ``PhysX.step_sync()``. Transform publication is unsupported and disabled.
   * - ``benchmarks.sensors.camera`` or ``benchmarks.sensors.lidar``
     - ``--driver direct``
     - Direct OVRTX renderer stepping and selected readback; the default.
   * - Same
     - ``--driver ovsensors``
     - Native OVSensors with the OVRTX provider, output retrieval, and selected readback.
   * - Same
     - ``--driver sensor-participant``
     - Simulation scheduling, sensor participant execution, output publication, and selected readback.
   * - ``benchmarks.sensors.physics``
     - ``--sensor imu --engine physx --mode full``
     - Existing physics and sensor participants plus sensor readback. Also accepts
       ``--sensor contact`` or ``--sensor joint_state`` and ``--engine newton``.

The O3dyn modes share scene population and robot placement. The manager retains two initialization
steps before reset. The participant initializes at time zero; direct OvPhysX calls the native
engine's warmup before reset. All modes keep wheel targets zero during benchmark warmup, then set
rotation targets before the first measured call. Participant commands apply during the next
activation. These startup and scheduling differences mean that timing differences are not a pure
measurement of wrapper overhead. Validate robot states when comparing integrations.
Direct modes still use Isaac Sim for benchmark orchestration and stage preparation; they select the
native API for measured stepping, not a process without Isaac Sim imports.

This camera command uses the warehouse, one camera, CPU readback, and ten excluded warmup updates:

.. code-block:: bash

   isaacsim-cli run benchmarks.sensors.camera -- \
       --driver ovsensors --workload warehouse --num-sensors 1 --resolution 1280 720 \
       --readback cpu --warmup-frames 10 --num-frames 600 --output results/camera-provider/result.json

For LiDAR, select the model independently of the execution path:

.. code-block:: bash

   isaacsim-cli run benchmarks.sensors.lidar -- \
       --driver sensor-participant --workload warehouse --lidar-model core --lidar-type Rotary \
       --num-sensors 1 --resolution 1 1 --readback cpu --warmup-frames 10 --num-frames 600 \
       --output results/lidar-core-participant/result.json

This driver-comparison example does not match the 6.3 workload. For 6.3 LiDAR comparisons,
use ``--driver direct --readback none --step-physics --coords-type SPHERICAL --motion-bvh disable``
and the shared warehouse and Core sensor snapshot described in the
:doc:`LiDAR benchmark <examples/items/benchmarks.sensors.lidar>`.
The participant publishes outputs in host memory and uses renderer defaults, so these flags do not
make its measured work identical to the direct path or 6.3.

.. list-table:: Workload arguments
   :header-rows: 1
   :widths: 28 72

   * - Argument
     - Selection
   * - ``--num-robots``, ``--max-in-line``
     - O3dyn robot count and grid width. Use 2 or 10 robots for the comparison workloads.
   * - ``--physics-device cpu|gpu``
     - O3dyn or physics-sensor dynamics device. Does not change the timestep.
   * - ``--time-step``, ``--warmup-frames``, ``--num-frames``
     - Simulated update duration, excluded updates, and measured updates. Physics sensors use
       ``--measured-frames`` for the last option. Camera and LiDAR retain a default of one warmup
       update but accept larger positive counts; inspect samples for remaining startup transients.
   * - ``--workload warehouse``, ``--scene``
     - Camera/LiDAR warehouse rig and optional scene override. O3dyn always uses its robot grid
       and accepts ``--scene`` to replace its environment. Set ``ISAACSIM_ASSET_ROOT`` for a shared
       asset snapshot; O3dyn also accepts ``--asset-root``.
   * - ``--num-sensors``, ``--resolution WIDTH HEIGHT``
     - Camera/LiDAR sensor count and render product dimensions. LiDAR dimensions do not set point count.
   * - ``--lidar-model core --lidar-type Rotary|Solid_State``
     - Core scan configuration. Use ``--lidar-model wpm`` for WPM. Keep scan cadence and
       sensor configuration fixed when comparing execution paths.
   * - ``--readback none|cpu|cuda``
     - Camera/LiDAR output mapping. Direct OVRTX defaults to CUDA; OVSensors and participant
       modes default to CPU and support ``none`` or ``cpu``. Participant ``none`` still publishes
       outputs; it skips the benchmark's subsequent tensor readback.
   * - ``--step-physics``
     - Camera/LiDAR optional CPU PhysX and transform publication. The participant driver uses a
       physics participant; direct and OVSensors drivers use the manager. Disabled by default.
   * - ``--mode physics|sensors|full``
     - Physics-sensor benchmark: physics alone, physics with sensors, or both with readback.
   * - ``--output``
     - Result JSON path. Use a separate directory for each sensor trial to retain logs and audits.

All timings are host wall-clock durations, not isolated GPU kernel times. For workload throughput,
compute ``1000 / metrics.duration_ms.statistics.mean`` from each result. This is equivalent to the
number of measured updates divided by the sum of their durations in seconds. The result's
``throughput_per_s.statistics.mean`` averages individual update rates; it is not overall throughput.
These values can differ substantially when only some LiDAR updates complete a scan and read its output.
For repeated runs, compute one throughput per run, then report the median and the run range.

``duration_ms`` measures the selected workflow call, including its configured physics, rendering,
publication, and readback. Camera and LiDAR also record ``update_start_interval_ms`` between
consecutive workload starts. These intervals include work outside the workflow stopwatch, such as
the runner's resource snapshots and result bookkeeping, even without ``--capture-collector``.
``N`` measured updates retain ``N - 1`` start intervals and ``N`` workflow durations.
Use ``1000 / mean(update_start_interval_ms)`` only when reporting throughput including that harness work.

Use the same timing boundary and workload when comparing drivers. For version comparisons, 6.3
application-update intervals include its application and graph work; neither 7.x metric reproduces
that work exactly. Report the boundary and remaining workload differences rather than treating a
ratio as isolated renderer speedup.
Renderer configuration support differs: the sensor participant uses its provider defaults, while
direct and OVSensors modes accept renderer GPU/profiling options and LiDAR Motion BVH selection.


.. list-table:: Default sampling settings
   :header-rows: 1
   :widths: 26 28 14 14 18

   * - Workload family
     - Simulated interval
     - Warmup frames
     - Measured frames
     - Output option
   * - Physics and robot control (except the H1 policy)
     - 0.005 s (``--time-step``)
     - 100
     - 1,000
     - ``--output``
   * - Camera, depth, lidar, and radar
     - 1/60 s (``--time-step``)
     - 1 readiness request
     - 1,000
     - ``--output``
   * - Physics sensors
     - 0.005 s (``--time-step``)
     - 100
     - 1,000
     - ``--output``
   * - Camera scene updates
     - 1/30 s (two physics steps at 60 Hz)
     - 10
     - 120
     - ``--output``

.. _isaacsim-libraries-benchmarking-viewer:

Measure the viewer stack
========================

The :ref:`pyramid viewer benchmark <isaacsim-libraries-example-benchmarks.viewer.pyramid>` measures
explicit physics, renderer and viewer participants with ``full.rtx``, ``lite.gl``, or ``lite.vk``. It opens
Electron by default. To diagnose producer bottlenecks, use ``--uncapped``. For CPU-output smoke runs, use
``--headless``. Its fixed 1/60 s simulated timestep and 60 Hz default limiter are independent of the physics-only
benchmark defaults above.

.. code-block:: bash

   isaacsim-cli run benchmarks.viewer.pyramid -- --output /tmp/viewer-lite-gl.json
   isaacsim-cli run benchmarks.viewer.pyramid -- --renderer full.rtx --output /tmp/viewer-full-rtx.json
   isaacsim-cli run benchmarks.viewer.pyramid -- --uncapped --output /tmp/viewer-uncapped.json

From a source checkout, build the libraries. Then use the source runner. On Linux:

.. code-block:: bash

   ./isaacsim-cli.sh build benchmarks.viewer.pyramid
   ./isaacsim-cli.sh run benchmarks.viewer.pyramid -- --output /tmp/viewer-lite-gl.json
   ./isaacsim-cli.sh test benchmarks.viewer.pyramid

Use ``isaacsim-cli.bat`` on Windows. The runner's ``run nsys`` command supports GPU/CPU trace
attribution, as described in the profiling section.

Both benchmarks use ``scenes/pyramid.usda`` from ``applications.sim_viewer.host``.
To compare the results with ``sim_viewer``, open this scene explicitly. The viewer starts
with a different scene.

By default, the benchmarks use GPU dynamics and a fixed camera. They disable the projectile
camera, its render product, and the kinematic sphere. Both benchmarks render only RGB
(``LdrColor``) at 1280 by 720 pixels. Validation checks that the output contains only
``LdrColor``.

* ``--chase-camera`` uses the projectile camera and its render product. It replaces the
  four RenderVars in the file with ``LdrColor``.
* ``--kinematic-sphere`` keeps the sphere in the scene.
* ``--usd-animation`` moves the sphere along its animated path. This option requires
  ``--kinematic-sphere``. Only the single-process benchmark supports it. In a separate
  process, physics would not receive the sphere's animated pose.
* ``--physics-device cpu``, ``--width``, and ``--height`` override the scene settings.

Compare runs with the same camera, sphere, and animation settings. If you enable the
projectile camera or the sphere, the renderer reads the entire stage each frame to find
changes. Otherwise, it can use the faster transform journal, a record of the transforms
that changed.

On 2026-12-11, the benchmarks switched from a scene built in code to the USD file.
Do not compare results across that change.

The :ref:`multiprocess viewer pyramid benchmark
<isaacsim-libraries-example-benchmarks.viewer.pyramid_multiprocess>` measures the same scene with
PhysX in a second process whose ``RemoteContext`` joins the run. Compare its frame
durations with the single-process benchmark at matching options; its process metrics cover only the
benchmark process.

.. code-block:: bash

   isaacsim-cli run benchmarks.viewer.pyramid_multiprocess -- --output /tmp/viewer-multiprocess.json

Both pyramid benchmarks accept ``--renderer none``, which runs physics alone, and in the
single-process benchmark the USD animation with ``--kinematic-sphere --usd-animation``, without a
renderer or viewer.
Their results have their own IDs, ``benchmarks.viewer.pyramid.no_renderer`` and
``benchmarks.viewer.pyramid_multiprocess.no_renderer``, so they never mix with rendered runs. From
2026-12-08 until PhysX moved back to its own process,
``benchmarks.viewer.pyramid_multiprocess.no_renderer`` results measured PhysX in the benchmark
process, so do not compare them with results from before or after that period.

.. _isaacsim-libraries-benchmarking-sensor-preparation:

Prepare sensor benchmarks
=========================

Camera, depth, lidar, and radar share the same renderer readiness controls and reuse existing cache
paths. No renderer or operating-system caches are cleared. Each invocation does a single run.
Result JSON and ``renderer-settings.json`` record ``cache_policy=shared``. This does not show that
the cache was prewarmed.

In the default OVRTX path, each RenderProduct declares ``bool omni:rtx:rt:ecoMode:enabled = 0``,
``omni:rtx:waitForEvents=["AllLoadingFinished", "OnlyOnFirstRequest"]``, and
``omni:rtx:quality=100``. The benchmarks leave process-global renderer settings at their runtime
defaults. Quality is an integer percentage. The global ``enableRenderQuality`` gate must keep its
default ``true`` for quality/streaming readiness. Inspect ``render_product_authored`` in
``renderer-settings.json`` for the controls used in a run. The warehouse camera workload also records
its explicit rendering controls there. The audit covers settings authored on the RenderProduct.

The default warmup is one blocking render request. It waits for initial streaming and initial
quality work, including the renderer's internal accumulation iterations. ``lifecycle.warmup_ms``
measures that request and readback. Setup and renderer creation remain separate lifecycle
measurements.

These four benchmarks accept only ``--warmup-frames 1``. Keep GPU temperature and clock conditions
consistent across runs when comparing throughput.

Use ``--capture-collector`` to sample the collector's default metrics continuously across ``WARMUP``
and ``MEASURE``. This option requires the project's pinned ``ovperf-collector`` dependency. The
result links its native collector sidecar through ``environment.collector.artifact``. Warmup
duration and resource samples are kept without adding warmup frames to KPI statistics. Collector
sampling does not change the readback mode or sensor scan rates.

LiDAR defaults to ``--motion-bvh enable``, creating motion BVH before measurement instead of
allowing ``auto`` to rebuild it during a measured frame. Explicit ``auto`` and ``disable`` overrides
remain available for diagnostics. The recorded ``sensor_options`` identifies the mode. Compare runs
with matching motion BVH settings. Default instant LiDAR and partial outputs produce one full scan
per step.

Frame-time changes do not invalidate a run. Every measured sample remains in
``metrics.duration_ms.samples``, including isolated slow frames, with the original mean/p50/p99 and
collector sidecars for later time-series analysis. Execution errors and missing sensor data still
fail the run.

The ovrtx/ovstage versions declared in each example manifest provide the required renderer APIs. An
additional settings package is not required. ``--print-stage`` authors USD without creating a
renderer. The USD and client authoring dependencies are still required.

All benchmark runs use the required ``ovperf-collector`` dependency. Runs without
``--capture-collector`` omit periodic sampling and the native sidecar. CPU and GPU power policies
remain under the caller's control.

.. _isaacsim-libraries-benchmarking-results:

Read and compare results
========================

Before you use a result, check ``status.valid``. Inspect ``status.errors`` for an invalid run.
Keep the raw JSON with the command that produced it. Validation checks the workload's output or
simulation state outside the timed samples. A completed process alone does not establish a valid
measurement.

One measured sample covers one completed call to the workload's ``run`` method. Setup, warmup,
validation, and teardown are outside those samples. Warmup advances the same workload state used for
measurement. Measurement does not reset the scene.

The completion boundary depends on the workload:

* Simulation and control workloads include their physics step and the state
  reads, controller work, or stage publication described on the workload page.
* The falling-cube benchmark steps physics and reads the cube's position in one process. The
  historical multi-process KPI above also included loopback gRPC round trips for those operations.
* Camera, depth, lidar, and radar workloads complete one renderer step and the requested readback
  for all configured sensors. A scanning sensor can take several steps to complete a scan.
  Renderer frames and completed scans are different quantities.

Compute mean frames per second (FPS) from the mean measured duration:

.. code-block:: text

   mean_frame_ms = result["metrics"]["duration_ms"]["statistics"]["mean"]
   mean_fps = 1000 / mean_frame_ms
   real_time_factor = mean_fps * simulated_interval_seconds

Compute throughput from mean duration. The average of per-frame FPS values gives a different result.

A 0.005 s timestep configures 200 Hz of simulated time. It does not limit wall-clock throughput to
200 FPS. A real-time factor of 1 means that timed work advances simulated time at the same rate as
wall time. These values exclude startup, warmup, and resource collection outside each sample. They
are not whole-process throughput.

For a reproducible comparison:

1. Run ten fresh processes per configuration, sequentially, without competing
   simulations or benchmarks.
2. Except for the variable under comparison, keep these settings identical:

   * Timestep and physics device.
   * Rendering and sensor configuration.
   * Warmup, sample count, and collector settings.

3. Keep each valid result under a separate path. Calculate FPS for each trial. Then report the mean
   trial FPS ± sample standard deviation across the ten trials.
4. Record the source revision, CPU and GPU models, driver, dependencies and
   compiler versions, asset source, and cache state. Keep shader and asset cache
   conditions consistent across trials.

Simulation and control workloads request simulation metrics. Camera, depth, lidar, radar, and camera
scene update workloads also request process and GPU metrics. Missing GPU metrics do not demonstrate
that a GPU or remote server was idle. For resource attribution and the complete result format, see
:ref:`Resource collection <isaacsim-performance-resource-collection>` and
:ref:`Result and capture files <isaacsim-performance-collector-output>`.

.. _isaacsim-libraries-benchmarking-nsight:

Capture an Nsight Systems profile
=================================

For profiling, use a source checkout and complete the source-build setup in
:ref:`isaacsim-libraries-source-guide`. Run these commands from the repository root. Build the
benchmark to prepare its dependencies. Then use the source launcher with ``run nsys`` before the
workload ID to record a profile.

The launcher's Pixi environment supplies the Nsight Systems CLI. A system-wide CLI installation is
not necessary. These commands write a native ``.nsys-rep`` report. On Linux x86-64, the command
captures the measured phase. On Linux aarch64, add ``--scope full`` to capture the full workload
process. The Windows command also uses full scope.

.. tab-set::
   :sync-group: example-platform

   .. tab-item:: Linux x86-64
      :sync: linux

      .. code-block:: bash

         ./isaacsim-cli.sh build benchmarks.robot_motion.controllers.differential_drive
         ./isaacsim-cli.sh run nsys \
             --output /tmp/differential-profile \
             --trace=nvtx,cuda,vulkan --sample=none \
             benchmarks.robot_motion.controllers.differential_drive -- \
             --physics-device cpu --output /tmp/differential-profile.json

   .. tab-item:: Windows
      :sync: windows

      .. code-block:: powershell

         .\isaacsim-cli.bat build benchmarks.robot_motion.controllers.differential_drive
         .\isaacsim-cli.bat run nsys --scope full `
             --output "$env:TEMP/differential-profile" `
             --trace=nvtx,cuda,vulkan --sample=none `
             benchmarks.robot_motion.controllers.differential_drive -- `
             --physics-device cpu --output "$env:TEMP/differential-profile.json"

Select a capture scope:

* ``--scope benchmark`` is the default. It captures the measured phase,
  excluding setup and warmup, using NVIDIA Tools Extension (NVTX) ranges from
  the collector. The ovperf backend on Linux x86-64 is currently necessary for this.
* ``--scope full`` captures the entire workload process, including setup
  and warmup. Use it on platforms without the collector's NVTX support or when
  profiling an ordinary example.

Both scopes exclude runner builds and environment preparation. Put runner options such as
``--no-build`` before ``nsys``. Put profiler options before the workload ID. Put workload arguments
after the workload ID.

Profiling uses the usual build behavior. ``--no-build`` is optional. The exact selector ``nsys`` is
reserved for profiling. If an example has that ID, use the relative example path.

Forward options to ``nsys profile`` as ``--NAME=VALUE`` before the workload ID. The equals sign is
necessary for forwarded options. Short aliases are not supported.

Runner controls ``--scope`` and ``--output`` also accept separate values. A custom ``--trace=...``
replaces the default ``nvtx,cuda`` selection. For benchmark scope, keep ``nvtx``. Use ``--output``
and ``--scope`` for output and capture range configuration.

Set ``--trace`` only once. Malformed options, repeated trace selections, and forwarded options that
conflict with runner-owned settings are rejected before environment preparation. Other option names
and values are passed to Nsight for validation. Quote option values containing spaces so each
remains one argument.

Relative report paths use the runner's working directory, which is the repository root with the
source launchers. Workload output paths use the example directory. Use ``run nsys --help`` for
profiler help. Use ``run EXAMPLE -- --help`` for workload help, which follows the normal build and
launch path.

Without ``--output``, the runner creates a fresh report directory under the workload's build
directory. An explicit output accepts a prefix or a path ending in ``.nsys-rep``. Existing reports
are not overwritten. Open the report in the Nsight Systems desktop application to inspect the
timeline. Pixi supplies the capture CLI. It does not supply the desktop viewer.

Profiling changes execution cost. Use uncaptured runs for throughput comparisons. The default CUDA
and NVTX trace does not show all Vulkan renderer work. An empty CUDA lane does not show that the
renderer was idle. A separate capture is necessary for an independently running gRPC server. See
:ref:`Tracing and collector ownership <isaacsim-performance-collector-tracing>` for the measured
NVTX ranges.

.. _isaacsim-libraries-benchmarking-authoring:

Add a benchmark
===============

Put a targeted workload under ``source/benchmarks/``. Declare its dependencies and smoke
test in ``isaacsim.toml``. Use a small workflow with ``setup``, ``run``, ``validate``, and
``teardown``. Prepare invariant state in setup. Complete one frame in run. Check meaningful output
outside timing.

Use public library APIs and the existing sampler, result format, and resource collector. Test
correctness rather than machine-dependent FPS thresholds. See the :ref:`benchmarking API
<isaacsim-performance-library>` for lifecycle and measurement options.
