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

.. _isaacsim-libraries-development-build:

.. _isaacsim-libraries-development-libraries:

===============================
Build and configure libraries
===============================

To change an API or test a local implementation, build the libraries from source. The launcher
prepares dependencies and configures CMake, the tool that generates the native build. Start with the
commands below. Then select a profile or adjust the configuration for your work.

.. _isaacsim-libraries-build-layers:

How the build runs
==================

A build passes through five layers. Each layer starts the next one and prepares one kind of input:

.. figure:: ../images/isim_7.0_base_development_build_layers.svg
   :alt: Five layers from top to bottom, each running the next. The launcher, build.sh or build.bat,
         runs the Pixi bootstrap, tools/pixi.sh, which downloads the pinned Pixi release into
         _build/cache/pixi and checks its SHA-256 digest. The environment runner, tools/pixi_run.py,
         installs the locked Pixi environments under .pixi/envs. The library build driver,
         source/libraries/tools/build.py, pulls the Packman dependencies. CMake and Ninja configure
         and compile source/libraries into the build tree under _build.
   :align: center
   :width: 100%

   The build layers and what each one prepares.

#. **Launcher.** ``build.sh`` or ``build.bat`` passes the command line to the environment runner
   through Pixi.
#. **Pixi bootstrap.** ``tools/pixi.sh`` or ``tools/pixi.bat`` downloads the Pixi release that the
   repository pins, checks its SHA-256 digest, and keeps it under ``_build/cache/pixi``.
#. **Environment runner.** ``tools/pixi_run.py`` selects the Pixi environments that the profile and
   options need, installs them from ``pixi.lock``, and prepares the OVRTX schema resources. It then
   starts the build driver in the ``build-driver`` environment, and passes the other environments'
   paths to it in ``ISAACSIM_PIXI_*`` variables.
#. **Library build driver.** ``source/libraries/tools/build.py`` runs the build steps in order.
#. **CMake and Ninja.** CMake configures ``source/libraries`` for the selected profile, and Ninja
   compiles it into the build tree.

The steps run in this order:

.. figure:: ../images/isim_7.0_base_development_build_steps.svg
   :alt: Eight steps from top to bottom. 1, prepare the Pixi environments. 2, pull the native Packman
         dependencies, skipped with --no-pull. 3, configure CMake with the Ninja generator. 4,
         compile, which --generate skips. 5, stage the developer environment, for the standard
         profile with locked dependencies and no --target. 6, run CTest with --test. 7, assemble
         wheels with --wheel. 8, build the source examples when build.sh has no target.
   :align: center
   :width: 100%

   The steps of a build. Steps 6 and 7 run only when you ask for them.

``./build.sh libraries`` stops after step 7. ``./build.sh`` without a target name builds the
libraries, then builds the source examples against the developer environment. ``--test-only``
skips configure and compile: it restores the developer environment if necessary and runs CTest
from the existing build tree.

.. _isaacsim-libraries-build-prerequisites:

Check build prerequisites
==========================

Check the :ref:`supported platforms <isaacsim-libraries-install-prerequisites>`. Make sure that you
have :ref:`dependency access <isaacsim-libraries-dependency-access>` for the selected revision.

CMake 3.26 or newer and Ninja are necessary for the project. The library build installs and
uses the locked Pixi CMake 4.3.2 and Ninja 1.13.2 packages. Linux host prerequisites are
standard shell and archive utilities, ``flock`` (from ``util-linux``), ``sha256sum``, CA certificates,
and either ``curl`` or ``wget`` for the Pixi and Packman downloads. On Windows 11, install Visual
Studio 2022 and the Windows SDK. Windows 10 is not supported. The build reuses an initialized
developer environment or finds Visual Studio with
``vswhere``.

The locked Pixi environment supplies Python, Python headers, and the Linux compiler. A separate
Pixi installation is not necessary. The build launcher bootstraps the repository-pinned release.

.. _isaacsim-libraries-development-libraries-build-and-test:

Build and test
================

Run these commands from the repository root. Use ``.\build.bat libraries`` on Windows. The
launcher prepares the pinned Pixi and Packman dependencies. A Kit application build is not
necessary. With no target name on the command line, the root launcher builds libraries and then
examples. Use ``./build.sh cli`` to package the CLI, or ``./build.sh cli --test`` to test it too.

.. code-block:: bash

   ./build.sh libraries -r
   ./build.sh libraries -r --test-only --test-regex '^tests-(python-)?isaacsim-viewports-manager$'

The standard Release build is under ``_build/isaacsim-libraries-release``. A successful full
build also prepares its ``developer-environment``, which source examples use. Before you run an
example, build its dependencies with the :ref:`source runner
<isaacsim-libraries-development-examples-advanced-example-runner>`. The library build does not
prepare example-specific dependencies.

.. list-table::
   :header-rows: 1

   * - Task
     - Guide
   * - Select a build profile or run the full test suite
     - :ref:`Configuration <isaacsim-libraries-development-libraries-configuration>`
   * - Add a module or dependency
     - :ref:`Add a module <isaacsim-libraries-development-add-a-module>` and :ref:`CMake
       helpers <isaacsim-libraries-development-cmake>`
   * - Write tests or diagnose an installation failure
     - :ref:`Testing <isaacsim-libraries-development-testing>`
   * - Build wheels or native SDK archives
     - :ref:`Packaging <isaacsim-libraries-development-packaging>`
   * - Use the renderer participant
     - :ref:`Renderer participant <isaacsim-rendering-manager>` and :ref:`OVRTX <isaacsim-rendering-full-rtx>`
   * - Add scene editing or a viewer
     - :ref:`Authoring <isaacsim-viewports-authoring>` and :ref:`viewer <isaacsim-viewer>`

.. _isaacsim-libraries-development-build-environment:

Prepare the build environment
===============================

Generated build outputs share ``<repo>/_build``. Library builds use the
``isaacsim-libraries-`` prefix; examples and documentation use separate subdirectories.
The root Pixi environments are under ``<repo>/.pixi``; Pixi's package download cache uses its
per-user default location unless ``PIXI_CACHE_DIR`` is set. The build launchers keep the Pixi
executable and downloaded schema archives under ``_build/cache``.
The client build lock is under ``_build/locks``.

Generated files are not source files. Standard build trees are under
``<repo>/_build/isaacsim-libraries-<configuration>``. Release trees for the other profiles are
under ``<repo>/_build/isaacsim-libraries-<profile>``. Debug appends ``-debug`` to these profile
names. The minimum dependency profile appends ``-minimum`` to the directory name. Populated
dependencies are under ``<repo>/_build/isaacsim-libraries-target-deps``, and the documented
packaging commands put default wheel and native artifacts under
``<repo>/_build/isaacsim-libraries-artifacts/<configuration>``.

CMake build trees contain absolute paths. If you have an existing build under
``_cmake_build``, run the build command again to create a new tree under ``_build``.
Keep the old tree until you no longer need its outputs. Moving it does not make it reusable.

Keep generated files inside a build tree. These include the editable Python stage, export headers,
nanobind binaries, stubs, package manifests, and installation test files. Never treat tool-created
caches, bytecode, or packaging staging directories as source structure. Do not include them in an
installed package.

Repository-provided native dependencies belong in ``deps/isaacsim-libraries.packman.xml`` and are
installed under ``_build/isaacsim-libraries-target-deps``. The OVPhysX and cuMotion SDKs use Pixi
recipes pinned by checksum.

Standalone USD packages use USD Exchange 3.1.0 and USD Optimize 1.4.0 with OpenUSD 26.08. The native
OpenUSD packages match that runtime. They use the conda-forge oneTBB 2021.13.0 from Pixi and a
separately pinned MaterialX 1.39.5 package.

The root ``pixi.toml`` and ``pixi.lock`` define build and Python packages. Exact versions of Python,
CMake, Ninja, the CUDA 12.8 compiler and runtime, DLPack, doctest, fmt, nanobind, oneTBB, SDL, stb,
and tsl-robin-map are recorded in ``pixi.lock``. Pixi uses conda-forge binaries when they are compatible with the standalone modules
and builds selected packages from checksum-pinned official archives where necessary. CMake uses
those installed native and Python dependencies.

OpenGL runs per-pixel work on oneTBB. It links the same conda-forge oneTBB 2021.13.0 library as
OpenUSD, and its wheel packages that library. OVStage and OVRTX load the same release.

The managed Python and native build environments use OpenSSL 3.5.10 and zlib 1.4. Pixi builds
zlib from the pinned source recipe in ``deps/recipes/zlib``.

Viewport video uses libvpx 1.17.0 for CPU VP8 encoding and the MIT-licensed NVENC API header from
the conda-forge ffnvcodec-headers 13.0.19.0 package for GPU H.264 encoding. Linux uses the
conda-forge libvpx shared library.
Windows builds the upstream VP8 encoder as a static library because conda-forge does not supply a
Windows package. Its MSYS2 and NASM tools are build dependencies only. NVENC loads the installed
NVIDIA driver. Viewport wheels package libvpx and the native WebRTC transport dependencies without
FFmpeg or CUDA driver binaries.

Pixi installs Node.js with npm and the Electron runtime. When dependencies are missing or npm
manifests change, full Python-enabled builds and application-client targets automatically run
``npm ci --include=dev``. This command installs the locked TypeScript tools and Electron type
declarations. Subsequent builds reuse them. CMake packages the Electron runtime from Pixi. Unrelated
targets and configure-only runs do not invoke npm or access the npm registry.

Linux builds target Ubuntu 24.04 and 26.04 on x86-64 and aarch64. Library and native SDK consumers
must have glibc 2.39 or newer. Linux compilation uses the locked GCC/G++ 13.4 toolchain with an
explicit glibc 2.39 sysroot, including on Ubuntu 26.04. Runtime containers use their native libc.
Libraries from the Pixi environment, such as gRPC, need a newer GNU C++ runtime than OVStage
bundles. The ``isaacsim-common`` packages ship that runtime, ``libstdc++.so.6`` and
``libgcc_s.so.1``. Every distribution with locally built native code uses it through its dependency
on ``isaacsim-common``.

Python bindings and examples must use the managed Python 3.12 environment. They cannot use the
default Python 3.14 from Ubuntu 26.04. Windows builds target Windows 11 on x86-64.

You can build the array CUDA kernels on a machine without a GPU. By default, they include
machine code for compute capabilities 7.5, 8.0, 8.6, 8.7, 8.9, 9.0, 10.0, 10.1, and 12.0
(Turing through Blackwell). They also include compute 12.0 PTX for future GPUs.

To target other architectures that the pinned toolkit supports, set ``CUDAARCHS`` before a
clean build. For example, run ``CUDAARCHS=86 ./build.sh libraries -r --rebuild``. If you run
CMake directly, set ``CMAKE_CUDA_ARCHITECTURES``. These settings override the defaults.
Existing builds keep the cached selection until you run ``--rebuild``.

DLPack headers are installed with their development component so the SDK is self-contained. Locked
and minimum dependency environments are under ``.pixi/envs``. For local development, set
``PIP_EXTRA_INDEX_URL`` only when an additional package source is necessary.

Pixi installs use the explicit sources in ``pixi.toml`` and ``pixi.lock``, independently of pip
index settings.

When you change dependencies or install rules, follow the :ref:`dependency notice requirements
<isaacsim-libraries-development-packaging-dependency-notices>`.

A successful full ``standard`` build with locked dependencies also creates a
``developer-environment`` in its build tree. It contains the runtime, development, and Python
components of every complete package. Source examples use these installed library components
directly. Concurrent examples hold a shared read lock. Cleanup or replacement waits for the examples
to finish.

Subsequent builds reuse this environment when its installation inputs and installed files are
unchanged. Changes to sources, generated outputs, configuration, or dependency files trigger a
transactional refresh. Missing or modified installed files also trigger a refresh. ``--rebuild``
removes the build tree and creates a fresh environment.

Windows Debug builds keep debug symbols and unoptimized code. They use the Release CRT (``/MD``) to
match the prebuilt OpenUSD and TBB dependencies. The private Carbonite static dependency also uses
its Release binaries. All library modules, Python bindings, and native tests must use this same CRT
and STL layout when exchanging C++ values across DLL boundaries. Exported CMake targets propagate
``/MD`` to C++ SDK consumers, including Debug consumers.

See :ref:`CMake helper reference <isaacsim-libraries-development-cmake>` for the complete public
helper reference and generated-name rules.

.. _isaacsim-libraries-build-update-dependencies:

Update dependencies
=====================

Use the :ref:`dependency model <isaacsim-libraries-dependencies>` to find the declaration that owns
each dependency. Keep the build environment, consumer metadata, and native SDK recipes consistent
when changing versions.

Prefer an exact public conda package on each supported platform. Use a checksum-pinned Pixi source
recipe only when a platform package is unavailable or conflicts with a runtime that the host
provides. Update ``pixi.toml``, then regenerate and review ``pixi.lock`` in the same change. CMake
uses prepared dependencies. Do not add a configure-time download fallback.

For repository-provided packages, update the version in the standalone Packman manifest. Declare
native links in the consuming module. Before you link distribution targets, register dependencies
between the distributions. Follow :ref:`isaacsim-libraries-development-packaging-dependencies` for
wheel runtime requirements. Build and test tools belong only in the build environment.

Carbonite is a private implementation dependency with extra restrictions. Public APIs and package
dependencies must not expose its types or headers. A host-integration header can accept an opaque
native handle. As a result, a host adapter can use a host-owned backend, and feature consumers do
not include or link Carbonite.

``isaacsim.common.logging`` contains the shared Carbonite logging implementation. Feature modules
link to its public API instead of compiling their own copy. An infrastructure module can link
Carbonite privately only when CMake identifies it as a static library. The result must still pass
binary-dependency and exported-symbol tests. Call ``find_package(Carbonite REQUIRED MODULE)`` only
in modules that use it.

Python timing, recorded duration series, and NVTX instrumentation use **ovperf-collector**.
It is optional for normal library operations; select ``isaacsim-common[profiling]``
to install it. **isaacsim.performance.benchmarking** requires it for process and GPU observations.

.. _isaacsim-libraries-capture-operations:

Capture library operations
===========================

Substantial production library operations expose NVTX ranges through the shared collector. Categories
follow public subsystem names, such as ``isaacsim.physics.manager`` and ``isaacsim.rendering.manager``.
Region labels identify a method (``PhysicsManager.step``) or free function
(``content.list_directory``). Python and native implementations share subsystem categories. A CPU
range around GPU submission measures host work, not GPU execution time.

For Python decorators, configure instrumentation before importing any instrumented library. Start
the collector in the application or benchmark runner that owns its lifecycle:

.. code-block:: python

   import ovperf_collector as ovpc

   ovpc.configure(modes=ovpc.InstrumentationMode.NVTX)
   # Import instrumented libraries after configuration.
   from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig

   ovpc.init(component="example", nvtx=True, gpu=False, metrics={"*": False})
   try:
       importer = URDFImporter(URDFImporterConfig(urdf_path="robot.urdf"))
       output_path = importer.import_urdf()
   finally:
       ovpc.shutdown()

Run the application under Nsight Systems with NVTX capture enabled to view the ranges. If a runner
already owns the collector, use its lifecycle instead of initializing another one. Permanent library
annotations do not initialize the collector or start resource sampling.

Select tracing and recorded durations
-------------------------------------

Simulation steps, the physics manager step, PhysX simulate/fetch/publication operations, the Newton
step, and renderer execution and backend steps request both ``NVTX`` and ``RECORD``. Other
annotations can request NVTX only. Recording measures host elapsed time. A submission scope does
not establish GPU completion, and a publication scope does not establish that a consumer received
the output.

To permit runtime selection for Python operations that request both modes, replace the startup
``configure`` call above with the following calls, before importing instrumented libraries:

.. code-block:: python

   modes = ovpc.InstrumentationMode
   ovpc.configure(modes=modes.NVTX | modes.RECORD)
   ovpc.set_category_filter(modes.RECORD, include=[])

This installs both capabilities but initially disables recording. The first decorated import freezes
``configure``. Runtime filters select only capabilities that the annotation and startup configuration
both permit. They also control native regions, which do not use Python's ``configure`` call.

The lifecycle owner can change filters during execution. For example, select recorded physics
durations and disable NVTX ranges with these calls:

.. code-block:: python

   ovpc.set_category_filter(modes.NVTX, include=[])
   ovpc.set_category_filter(modes.RECORD, include=["isaacsim.physics", "isaacsim.physics_engines"])

Check each filter call's status in application error handling. ``include=None`` permits all categories;
``include=[]`` permits none. Filters apply when a region starts. Separate filter calls are not one
atomic switch, so change them at a phase boundary when measurements need a consistent policy.

RECORD also requires active collection. For a custom application, the lifecycle owner starts
collection and stops it after the workload finishes. Read or export ``ovpc.run()`` before shutdown. When using
``isaacsim.performance.benchmarking``, select its ``capture_collector`` option and keep the runner as
the lifecycle owner. Configure decorators and filters in the entry script before workload imports.
The capture contains warm-up and measurement data; use its phase metadata to select measured samples.

A complete NVTX capture also retains individual range durations. Use those events or the collector's
duration samples to calculate operation distributions. A summary containing only aggregate values
does not preserve all samples. If both outputs are enabled, select one as the source for each
distribution. Nested operation durations overlap and must not be summed as independent work.

Python instrumentation defaults to disabled. Disabled decorators return the original function; the
first decoration fixes that choice for the process. Restart with configuration before imports to
enable capture. Native annotations use runtime filtering and do not depend on Python configuration.

Native builds enable annotations by default. To compile them out, configure the existing Release
build with the CMake option below, then rebuild:

.. code-block:: bash

   .pixi/envs/build-driver/bin/cmake -S source/libraries \
       -B _build/isaacsim-libraries-release -DOVPC_ENABLE_INSTRUMENTATION=OFF
   ./build.sh libraries -r

Use ``ON`` to restore annotations. A clean build resets the option to its default. Compiled-out
native libraries have no collector link dependency from these annotations. Python decorators and
benchmarks use the collector independently of this build option. Use ``isaacsim-common[profiling]``
to install it for library profiling. ``isaacsim-performance`` requires it for benchmarking.
Installed Python packages share the collector wheel's runtime; native SDK installations obtain
one runtime from ``isaacsim-common``. Native library annotations load that runtime
optionally at their first profiled operation, so they also work when it is absent.
Source builds still require the pinned collector SDK, including when annotations are compiled out.

.. _isaacsim-libraries-build-windows-diagnostics:

Diagnose Windows setup failures
=================================

Windows setup failures automatically record diagnostics for dependency installation and MSVC
activation. To capture a successful setup for comparison, set ``ISAACSIM_WINDOWS_DIAGNOSTICS=1``
before running ``build.bat``. The log reports the diagnostic file location.

The snapshots record PATH search order, missing or quoted path entries, selected compiler and SDK
variables, and candidate tools. They use an explicit variable allowlist and redact credential values
and URLs. They do not dump the full environment or enable ``VSCMD_DEBUG``. ``VSCMD_DEBUG`` is not
necessary for this diagnostic workflow.

After a failed Pixi installation, the report also inspects recent generated ``build_env.bat`` files
for allowlisted ``SET`` assignments without executing them. These entries identify paths in the
recipe. They do not evaluate changes from activation scripts that the file calls.

.. _isaacsim-libraries-development-libraries-configuration:

Configuration
===============

Use ``./build.sh libraries`` on Linux and ``.\build.bat libraries`` on Windows. These
scripts start the verified Pixi release through ``tools/pixi.sh`` or ``tools/pixi.bat``, then run the
build in the locked Python 3.12.16 environment. Pixi supplies CMake, Ninja, and DLPack. Profiles
without Python APIs still use the Python build driver, native runtime dependencies, and schema
generation tools.

Run these commands from the repository root. The launcher resolves path arguments relative to that
root:

.. code-block:: text

   # Linux
   ./build.sh libraries -r
   ./build.sh libraries -r --test
   ./build.sh libraries -r --test --coverage
   ./build.sh libraries -r --test-only
   ./build.sh libraries -r --wheel
   ./build.sh libraries -r --test --wheel --dependency-profile minimum --output-dir _build/minimum-wheelhouse

   # Windows
   .\build.bat libraries -r
   .\build.bat libraries -r --test
   .\build.bat libraries -r --test-only
   .\build.bat libraries -r --wheel

The scripts download the repository-pinned Pixi release from its official GitHub URL, verify its
committed SHA-256 digest, and install only locked environments. Pixi supplies the Python interpreter.
Packman supplies the remaining repository-provided native dependencies.

Release is the default when neither ``-r`` nor ``-d`` is present. Passing both builds both
configurations. The remaining entry-point options are:

.. list-table::
   :header-rows: 1

   * - Option
     - Purpose
   * - ``-c``, ``--clean``
     - Remove the selected profile and configuration build trees. Then exit.
   * - ``-x``, ``--rebuild``
     - Remove the selected build trees before configuring and building.
   * - ``-g``, ``--generate``
     - Configure without building.
   * - ``-t``, ``--target <name>``
     - Build one CMake target.
   * - ``-j``, ``--jobs <count>``
     - Limit parallel build jobs (default: allocated CPUs).
   * - ``--profile <name>``
     - Select ``standard``, ``cpp-tests``, ``python-modules``, ``cpp-library``, or ``werror``.
   * - ``--skip-developer-environment``
     - Skip local developer staging for artifact production. This option is available only with
       ``--rebuild`` without test actions. Later ``--test-only`` runs reconstruct it.
   * - ``--test``
     - Run CTest after the build. Python-enabled configurations always record locked test
       dependencies for later test-only runs.
   * - ``--coverage``
     - Instrument native targets for coverage. GCC or Clang is necessary for this option.
   * - ``--test-only``
     - Restore test dependencies. Run CTest from the matching existing build tree without a rebuild.
   * - ``--junit-output <path>``
     - Write CTest results as JUnit XML. This option is available only with ``--test`` or
       ``--test-only``.
   * - ``--test-timeout <seconds>``
     - Set the default per-test CTest timeout. This option is available only with ``--test`` or
       ``--test-only``.
   * - ``--test-regex <pattern>`` / ``--exclude-test-regex <pattern>``
     - Include or exclude CTest names by regular expression.
   * - ``--test-verbose``
     - Stream test output.
   * - ``--test-jobs <count>``
     - Limit parallel CTest jobs (default: allocated CPUs). This option is available only with
       ``--test`` or ``--test-only``.
   * - ``--wheel``
     - Assemble wheels from a completed ``standard`` build without invoking CMake from the PEP 517
       backend.
   * - ``--validate-wheelhouse <path>``
     - Install and validate an existing wheelhouse without building.
   * - ``--install-metrics-output <path>``
     - Record metrics from wheelhouse validation.
   * - ``--install-requirement <name[extras]>``
     - Select a local wheel and its extras for ``--validate-wheelhouse``. Repeat to combine roots.
   * - ``--forbid-distribution <name>``
     - If this dependency is installed, fail wheelhouse validation. Repeat as necessary.
   * - ``--wheel-jobs <count>``
     - Limit parallel wheel assembly (default: up to four allocated CPUs). This option is available
       only with ``--wheel``.
   * - ``--group <name>``
     - Limit ``--wheel`` to a distribution. Repeat to select more than one.
   * - ``--output-dir <path>``
     - Override the wheel output directory for ``--wheel``.
   * - ``--dependency-profile <name>``
     - Select ``locked`` (default) or ``minimum`` external Python dependencies.
   * - ``--no-pull``
     - Use current local Packman and locked Pixi environments without network access. Fail if
       they are missing.
   * - ``--pull-only``
     - Populate Packman and every supported Pixi environment, including locked source-recipe
       packages, then exit.

Build, CTest, and packaging worker counts are capped by the available CPU allocation, including
process affinity and visible Linux cgroup quotas. Explicit job counts are capped too. Fractional
allocations round down, with a minimum of one worker.

Without a command-line override, builds and CTest use ``CMAKE_BUILD_PARALLEL_LEVEL`` and
``CTEST_PARALLEL_LEVEL`` within that allocation. CTest divides the compiler budget among concurrent
test workers. The serial example suite shares the full allocation across its example builds and
compiler workers, keeping their product within the budget. These settings limit build and test
workers. They do not limit threads that the tested libraries create internally.

.. _isaacsim-libraries-build-dependency-profiles:

Choose a dependency profile
----------------------------

The ``locked`` dependency profile uses the exact versions selected for normal and release builds.
The ``minimum`` profile uses pinned lower-bound selections for Python runtime, test, and wheel-build
dependencies. Ordinary builds never resolve floating versions. Dependency updates change
``pixi.toml`` and ``pixi.lock`` together.

Build profiles use separate CMake trees and share the Pixi environments selected for their enabled
features. The ``minimum`` dependency profile selects separate ``minimum-runtime``, ``minimum-test``,
and ``minimum-wheel-build`` environments. Tests and wheel builds use the selected dependencies on
``PYTHONPATH``. Dependency profiles do not change the requirements written into wheel metadata. Pixi
recreates an environment when its locked contents change.

.. _isaacsim-libraries-build-test-only:

Run tests from an existing build
---------------------------------

``--test-only`` restores the matching locked test environments and runs CTest from an existing
configured build without recompiling. Use ``--junit-output`` for machine-readable reports. To stop
hung tests, use ``--test-timeout``. To select or exclude CTest tests, use the test regex options.

Test-only runs use ``build-driver`` and ``native-runtime``. Python-enabled profiles also use the
selected runtime and test environments (``runtime`` and ``test`` for locked dependencies, or
``minimum-runtime`` and ``minimum-test``). An exact ``--test-regex '^tests-examples$'`` selection
omits the test environment. ``--test-only`` skips ``schema-build``. Pixi uses its available package
cache to prepare these environments.

Add ``--test-verbose`` to show test output as it arrives. Example reports are updated during a run
so completed results survive a later timeout.

.. _isaacsim-libraries-build-feature-profiles:

Choose build features
-----------------------

The profile names have the same feature selections as the CMake presets:

.. code-block:: text

   ./build.sh libraries -r --profile standard --test
   ./build.sh libraries -r --profile cpp-tests --test
   ./build.sh libraries -r --profile python-modules --test
   ./build.sh libraries -r --profile cpp-library
   ./build.sh libraries -r --profile werror --test

The supported CMake options are:

.. list-table::
   :header-rows: 1

   * - Option
     - Default
     - Purpose
   * - ``BUILD_TESTING``
     - ``ON``
     - Build unit tests and the install contract.
   * - ``ISAACSIM_ENABLE_PYTHON``
     - ``ON``
     - Stage, install, and test Python modules.
   * - ``ISAACSIM_ENABLE_PYTHON_BINDINGS``
     - ``ON``
     - Build, stage, install, and test nanobind APIs. Python is necessary.
   * - ``ISAACSIM_WARNINGS_AS_ERRORS``
     - ``OFF``
     - Promote compiler warnings to errors.
   * - ``ISAACSIM_ENABLE_COVERAGE``
     - ``OFF``
     - Add native coverage instrumentation. GCC or Clang is necessary.
   * - ``ISAACSIM_PACKAGE_GROUP``
     - empty
     - The named group must be complete and packageable. Configuration fails if it is not.
   * - ``ISAACSIM_ENFORCE_COMPLETE_PACKAGES``
     - ``OFF``
     - Fail configuration if any registered group is incomplete.
   * - ``ISAACSIM_TARGET_DEPS_DIR``
     - ``<repo>/_build/isaacsim-libraries-target-deps``
     - Override library dependencies.
   * - ``ISAACSIM_NATIVE_RUNTIME_DEPS_DIR``
     - empty
     - Native-support schema packages selected by the Pixi launcher.
   * - ``ISAACSIM_PUBLIC_DEPS_ROOT``
     - empty
     - Pixi prefix containing pinned public build tools, headers, and sources.
   * - ``ISAACSIM_PYTHON_RUNTIME_DEPS_DIR``
     - empty
     - Python runtime packages selected by the Pixi launcher.
   * - ``ISAACSIM_PYTHON_TEST_DEPS_DIR``
     - empty
     - Test packages selected by the Pixi launcher.
   * - ``ISAACSIM_PYTHON_INSTALL_DIR``
     - ``python``
     - Set the import-package root for a direct component install.

Configure sanitizers and release portability requirements through the toolchain rather than module
CMake options.

The presets describe the CMake settings for each profile, but they do not prepare dependencies. Use
``build.sh`` or ``build.bat`` for normal builds so Packman and Pixi paths are set consistently.

``standard`` builds the C and C++ libraries, Python modules and bindings, and all tests except C++
tests declared ``REQUIRES_NO_BINDINGS``. ``werror`` is ``standard`` with compiler warnings treated
as errors. ``cpp-tests`` proves that the libraries and native C and C++ tests do not depend on
Python or nanobind. ``python-modules`` builds the compiled libraries and pure Python packages and
runs the applicable tests with nanobind disabled. ``cpp-library`` builds only the independently
consumable C and C++ libraries.

.. _isaacsim-libraries-development-libraries-install-components:

Install components
====================

Every complete group owns four group-specific components. Replace ``<group>`` below with a
registered distribution name:

.. code-block:: text

   cmake --install <build> --prefix <prefix> --component <group>-runtime
   cmake --install <build> --prefix <prefix> --component <group>-development
   cmake --install <build> --prefix <prefix> --component <group>-python
   cmake --install <build> --prefix <prefix> --component <group>-documentation

- ``<group>-runtime`` contains the package's versioned shared libraries, registered runtime data,
  and explicitly registered third-party runtime libraries.
- ``<group>-development`` contains public headers, import libraries, and the relocatable
  ``find_package(<group> CONFIG)`` export. Install it with the runtime component for a native SDK.
- ``<group>-python`` contains the package's Python APIs, implementation, typing, bindings, and
  same-group shared-library closure. It excludes Python distribution metadata and source tests.
  Install the exact-version dependency packages' Python components into the same prefix when their
  Python APIs or native libraries are necessary.
- ``<group>-documentation`` contains the shared version, every module changelog, necessary
  distribution docs, and optional module docs.

Each component includes ``share/isaacsim/packages/<group>/package.json`` and ``VERSION``, allowing
an installer to identify it without inspecting file names. The manifest records modules, Python
imports, component names, and exact dependencies between Isaac Sim distributions. Python metadata
and requirements remain in ``pyproject.toml``.

The four components are selectable parts of one versioned package, not separate packages. A native
runtime archive usually contains ``runtime``. An SDK contains ``runtime`` and ``development``. A
Python installation contains ``python`` plus necessary dependency packages. Documentation can ship
separately or with any of them.

Use the matching workflow for each release format. Build native runtime and SDK archives without
bindings (``cpp-library`` to assemble them and ``cpp-tests`` to validate them), so they never rely
on Python. Build a Python distribution by packaging the installed ``<group>-python`` component with
its PEP 517 backend. Wheel assembly does not compile CMake targets.

Use the ``cpp-library`` and ``cpp-tests`` profiles to verify native-only consumption independently
of Python bindings. The ``standard`` profile verifies the Python-enabled configuration. Packaging
keeps the configured build profile.

Generated CMake configuration finds dependency packages and checks their versions before loading
their targets. Follow :ref:`Python dependency metadata
<isaacsim-libraries-development-packaging-dependencies>` for wheel requirements.

.. _isaacsim-libraries-build-install-native-sdk:

Install a native SDK from a local build
----------------------------------------

Build the native-only profile. Then install runtime and development components into the same prefix.
Run these commands from the repository root:

.. tab-set::
   :sync-group: example-platform

   .. tab-item:: Linux
      :sync: linux

      .. code-block:: bash

         ./build.sh libraries -r --profile cpp-library
         .pixi/envs/build-driver/bin/cmake --install _build/isaacsim-libraries-cpp-library \
             --prefix _build/libraries/sdk --component isaacsim_common-runtime
         .pixi/envs/build-driver/bin/cmake --install _build/isaacsim-libraries-cpp-library \
             --prefix _build/libraries/sdk --component isaacsim_common-development

   .. tab-item:: Windows
      :sync: windows

      .. code-block:: powershell

         .\build.bat libraries -r --profile cpp-library
         .\.pixi\envs\build-driver\Library\bin\cmake.exe --install _build/isaacsim-libraries-cpp-library `
             --prefix _build/libraries/sdk --component isaacsim_common-runtime
         .\.pixi\envs\build-driver\Library\bin\cmake.exe --install _build/isaacsim-libraries-cpp-library `
             --prefix _build/libraries/sdk --component isaacsim_common-development

Replace ``isaacsim_common`` with the necessary distribution. Install both components for each
dependency on its library page. CMake distribution names use underscores, such as
``isaacsim_common``. Python distribution names use hyphens, such as ``isaacsim-common``.

See :ref:`SDK consumer setup <isaacsim-libraries-install-cmake>` for compiler and runtime paths, or
:ref:`native packaging <isaacsim-libraries-development-packaging-native-archives>` to create SDK
archives.
