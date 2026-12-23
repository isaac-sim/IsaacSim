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

.. _isaacsim-libraries-development-library-layout:

==============
Library layout
==============

Use this guide to choose a package for a new feature, find its source directory, and check
which files the package installs.

.. _isaacsim-libraries-development-distributions-and-modules:

Distributions and modules
===========================

A *distribution package* is one unit that you can install and ship independently. Its CMake name
usually comes from its source path under ``source/libraries``. For example, ``isaacsim/common``
becomes ``isaacsim_common``. Namespace distribution roots can be two to four directories deep.
For example, ``isaacsim/rendering/lite/gl`` becomes ``isaacsim_rendering_lite_gl``. A flat
distribution directory declares ``MODULE_PREFIX``. For example, ``isaacsim_deprecated`` declares
``MODULE_PREFIX isaacsim.deprecated``. See :ref:`distribution registration
<isaacsim-libraries-development-cmake-package-registration>` for the rules.

The CMake API uses the term *group* for a distribution package, so helper names and placeholders
use ``group``. One package can contain several C, C++, header-only, pure Python, or Python-bound
modules. For example, ``isaacsim/common/logging`` defines the logical module
``isaacsim.common.logging``. A single module can also occupy the distribution root, as
``isaacsim.rendering.lite.gl`` does. A module does not have to expose a Python API.

Each module has its own changelog, but all packages and modules use the version in
``source/libraries/VERSION``. The native runtime, development files, Python files, and documentation
are installable parts of the same package, not separately versioned packages.

Use underscores in CMake group, component, manifest, and native archive names. Use canonical
hyphenated names, such as ``isaacsim-common``, in Python project metadata and requirements. Use
dotted names for logical modules and imports.

.. _isaacsim-libraries-development-libraries-terminology:

Terminology
=============

Two kinds of integration code appear in the guides:

.. list-table::
   :header-rows: 1

   * - Term
     - Meaning
   * - **Host adapter**
     - Code that connects a module to services or lifecycle events owned by the host application.
       For example, a host adapter can connect a logging backend or handle startup and shutdown.
   * - **Compatibility wrapper (shim)**
     - An optional API layer that keeps or translates an older API during a migration. This is one
       specific type of wrapper. The codebase also uses *wrapper* for ordinary object and
       binding wrappers. Packaging an unchanged module alone does not create a compatibility
       wrapper.

Adapters for external hosts such as Kit belong in those applications or their extensions. The
standalone application framework owns its adapters in ``isaacsim.application.host``. Add a
compatibility wrapper only when the public API differs from the underlying module API.

.. _isaacsim-libraries-development-libraries-runtime-responsibilities:

Find the package that owns a capability
=========================================

.. list-table::
   :header-rows: 1

   * - Package or namespace
     - Responsibility
   * - ``isaacsim.common``
     - Shared arrays, interfaces, errors, logging, math, and other foundational types.
   * - ``isaacsim.usd`` and ``isaacsim.client``
     - Stage access and scene APIs.
   * - ``isaacsim.simulation``
     - Local simulation execution, views, and Python participants.
   * - ``isaacsim.physics`` and ``isaacsim.physics_engines``
     - Physics interfaces and shared engine setup. PhysX and Newton have separate distributions.
   * - ``isaacsim.context``
     - Local contexts that author through OpenUSD and simulate through OVStage and physics.
   * - ``isaacsim.context.remote``
     - Remote contexts that join a simulation that another process serves.
   * - ``isaacsim.server.simulation``
     - Simulation server that serves a local simulation to other processes.
   * - ``isaacsim.protocol.ovsim``
     - OV Sim protocol messages and the connection and listener interfaces that transports implement.
   * - ``isaacsim.transport.grpc``
     - gRPC connections and listeners for the OV Sim protocols, with the gRPC runtime.
   * - ``isaacsim.sensors``
     - Separate distributions supply :ref:`measurement models <isaacsim-sensors-models>`,
       :ref:`shared contracts <isaacsim-sensors-interfaces>`, and
       :ref:`output attributes and their reader <isaacsim-sensors-outputs>`. The simulation
       :ref:`participant <isaacsim-sensors-participant-library>` runs providers for
       :ref:`physics sensors <isaacsim-sensors-physics-library>` and
       :ref:`rendered sensors <isaacsim-sensors-rendered-library>`.
   * - ``isaacsim.rendering``
     - The renderer participant, library configuration, and shared native image presentation.
       The renderer distributions are ``isaacsim-rendering-full-rtx`` (RTX),
       ``isaacsim-rendering-lite-gl`` (OpenGL), and ``isaacsim-rendering-lite-vk`` (Vulkan).
       See :ref:`isaacsim-rendering-compare`.
   * - ``isaacsim.viewports``
     - Source adapters, subscriptions, presentation, video transport, visualizers, and authoring.
   * - ``isaacsim.viewer``
     - An attached viewer for a local simulation loop owned by a Python program.
   * - ``isaacsim.storage``
     - Asset-root configuration through ``isaacsim.storage.native`` and SimReady asset retrieval through
       ``isaacsim.storage.retrieve``.
   * - ``isaacsim.performance``
     - Benchmarking with the necessary ``ovperf-collector`` dependency.

Viewport management, presentation, video, visualizers, and the core authoring controllers have
native C++ APIs with Python bindings. USD authoring and application adapters also use Python.
The Electron and application lifecycle code is in :ref:`isaacsim/application
<isaacsim-application>`, with the necessary Electron binary distribution in
:ref:`isaacsim/application_runtime <isaacsim-application-runtime>`. Concrete apps are in
``source/applications/apps``.

The root ``source/libraries/CMakeLists.txt`` adds the distributions, including asset utilities,
robot motion, USD schemas, and deprecated Python imports. The renderer distributions under
``isaacsim/rendering`` are added by that parent distribution instead.

.. _isaacsim-libraries-development-libraries-structure:

Find the source files
=======================

Run library builds and tests from the repository root with ``./build.sh libraries``
(``.\build.bat libraries`` on Windows). This tree shows a distribution with modules below its root.
The same module files can also live at the root of a single-module distribution.

.. code-block:: text

   source/libraries/
   ├── CMakeLists.txt              # Explicit distribution inventory.
   ├── CMakePresets.json           # Feature profiles; dependencies come from the launcher.
   ├── VERSION                     # Shared package version.
   ├── system_requirements.toml    # Language and tool version requirements.
   ├── cmake/                      # Module, install, and test helpers.
   ├── packaging/                  # Wheel and native archive tools.
   ├── tools/                      # Build orchestration, version checks, and tooling tests.
   ├── testing/                    # Shared test infrastructure.
   ├── licenses/                   # Notices for redistributed native dependencies.
   ├── isaacsim_deprecated/        # Compatibility imports.
   ├── isaacsim_usd_schemas/       # Schema distributions with explicit module prefixes.
   └── isaacsim/<distribution>/    # Example namespace distribution root.
       ├── CMakeLists.txt, pyproject.toml
       ├── docs/                   # Package user documentation.
       └── <module>/
           ├── CMakeLists.txt, CHANGELOG.md
           ├── include/            # Explicitly registered public C/C++ headers.
           ├── src/                # Native implementation and private headers.
           ├── bindings/python/    # Nanobind definitions.
           ├── python/             # __init__.py, impl/, and py.typed.
           ├── tests/              # c/, cpp/, python/ as applicable.
           ├── resources/          # Explicitly registered runtime or test data.
           ├── abi/                # Optional stable C symbol baseline.
           └── docs/               # Module user documentation and API reference.

For registration and module variants, follow
:ref:`isaacsim-libraries-development-add-a-module`.

.. _isaacsim-libraries-build-system:

Build responsibilities
=======================

The standalone CMake project under ``source/libraries`` registers distributions and modules
explicitly. The root ``CMakeLists.txt`` adds each distribution. The build does not find distribution
and module directories implicitly. Follow :ref:`Choose a module implementation
<isaacsim-libraries-development-module-variants>` to select the helper for compiled, header-only,
Python, binding, or schema code.

CMake owns compiled targets, installed headers and libraries, runtime closure, install components,
and native SDK package configuration. A distribution's ``pyproject.toml`` owns its Python project
metadata. Wheel assembly installs the Python component of the completed distribution build into a
staging directory. It packages that payload without another CMake configuration or compilation.

The :ref:`build guide <isaacsim-libraries-development-build>` explains how the source entry points
prepare the pinned tools and dependencies, configure a preset, and run compilation and tests. Use
the instructions in :ref:`packaging <isaacsim-libraries-development-packaging>` to produce wheels
and SDKs.

.. _isaacsim-libraries-dependencies:

Dependency model
================

Declare each dependency at the layer that consumes it. Use this table to find the declaration to
change. Then follow the :ref:`dependency update workflow
<isaacsim-libraries-build-update-dependencies>`.

.. list-table::
   :header-rows: 1
   :widths: 24 34 42

   * - Dependency type
     - Authoritative declaration
     - Contract
   * - Toolchain and public build dependencies
     - Root ``pixi.toml`` and ``pixi.lock``
     - Pin the reproducible Python, CMake, Ninja, binding, test, CUDA, and other public native
       build environment used by the standalone build.
   * - Repository-provided native and runtime packages
     - ``deps/isaacsim-libraries.packman.xml``
     - Pin packages such as Carbonite and OpenUSD under
       ``_build/isaacsim-libraries-target-deps``. Public packages and
       checksum-pinned source recipes selected through Pixi remain in the Pixi environment.
   * - Native target dependencies
     - Each module's ``CMakeLists.txt``
     - ``PUBLIC_DEPENDENCIES`` propagate through public headers,
       ``PRIVATE_DEPENDENCIES`` remain implementation details, and
       ``PACKAGE_DEPENDENCIES`` are found by an installed CMake package.
   * - Isaac Sim distribution dependencies
     - ``isaacsim_add_group_dependency``
     - Permit cross-distribution target links. The dependency must use the exact shared version from
       ``source/libraries/VERSION``.
   * - External Python runtime dependencies
     - ``[project.dependencies]`` in ``pyproject.toml``
     - Declare supported PEP 508 ranges that become wheel ``Requires-Dist``
       metadata.
   * - Dependencies between Isaac Sim Python distributions
     - The shared dynamic metadata provider configured by ``pyproject.toml``
     - Follow the :ref:`wheel dependency contract
       <isaacsim-libraries-development-packaging-dependencies>`.
   * - Language and tool requirements
     - ``source/libraries/system_requirements.toml``
     - Define the repository-wide C, C++, Python, and CMake version contract.

CMake uses prepared dependencies and does not download them during configuration. Configure-time
validation rejects undeclared cross-distribution links and inconsistent package metadata.
Install-contract and wheel tests then verify that dependencies, versions, public headers, native
targets, Python imports, and typing information remain valid after relocation.
