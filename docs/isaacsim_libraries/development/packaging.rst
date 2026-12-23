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

.. _isaacsim-libraries-development-packaging:

.. _isaacsim-libraries-development-libraries-package-artifacts:

===================
Package libraries
===================

Create a Python wheel for Python consumers or a native SDK archive for C and C++ consumers. A wheel
is an installable Python package. An SDK archive contains the headers, libraries, and CMake metadata
necessary to build a separate application.

Start with the matching workflow below. When you change dependencies, also review the shared
:ref:`dependency metadata <isaacsim-libraries-development-packaging-dependencies>` and :ref:`notice
requirements <isaacsim-libraries-development-packaging-dependency-notices>`.

Wheels and native archives built from public source omit the generated third-party
notices because the checkout excludes some supplier files. Use these packages for
local testing only. Do not redistribute them.

.. _isaacsim-libraries-development-packaging-python-wheels:

Build Python wheels
=====================

Build the libraries. Then assemble their wheels:

.. code-block:: text

   ./build.sh libraries -r --wheel

Run the commands in this guide from the repository root. Use ``.\build.bat libraries`` on Windows.
The build launcher resolves relative path arguments from the repository root. Direct
``source/libraries/packaging/package.py`` arguments are relative to your current directory. To select
distributions, repeat ``--group``. If necessary, override the output directory:

.. code-block:: text

   ./build.sh libraries -r --wheel --group isaacsim_common --output-dir _build/my-wheelhouse

Exercise the supported lower bounds with separate environments and build trees. Use a
separate output directory to keep these wheels apart from the default build's artifacts:

.. code-block:: text

   ./build.sh libraries -r --test --wheel --dependency-profile minimum --output-dir _build/minimum-wheelhouse

See :ref:`dependency profiles <isaacsim-libraries-build-dependency-profiles>` for the locked and
minimum environments and their effect on building and testing.

.. _isaacsim-libraries-packaging-wheel-metadata:

Configure the wheel's contents
--------------------------------

Every shippable distribution has a ``pyproject.toml`` at its package root. This works for the normal
two-directory layout, such as ``isaacsim/common/pyproject.toml``, nested roots up to four directories
deep, such as ``isaacsim/rendering/lite/gl/pyproject.toml``, and flat roots such as
``isaacsim_deprecated/pyproject.toml``. Relative ``[tool.dynamic-metadata]`` paths to ``packaging``
and ``VERSION`` follow the root's depth.

``pyproject.toml`` defines the Python project name, version source, supported Python version,
runtime dependencies, and PEP 517 backend. CMake defines which files enter the wheel.
``[build-system].requires`` lists tools necessary to build from source, while
``[project].dependencies`` becomes the wheel's public runtime requirements.

Declare dependencies using :ref:`isaacsim-libraries-development-packaging-dependencies`.

Without ``--group``, the tool builds wheels for configured packages that provide Python
imports or set ``[tool.isaacsim-library].wheel-runtime-only = true``. A runtime-only wheel
provides shared native libraries without a Python API. On Windows, it can contain only
metadata because each binding includes its DLLs.

The tool skips other native-only packages. Selecting one explicitly is an error. If you
publish only a native SDK, set ``[tool.isaacsim-library].sdk-only = true`` so publication
checks do not require a wheel. You cannot combine this setting with Python imports or
``wheel-runtime-only``.

Each configured package must write its manifest. If packaging fails, the build fails.

If a package sets ``[tool.isaacsim-library].optional = true``, CMake can skip it when a
dependency is missing. A build of all groups then omits that package. Selecting the
unconfigured package explicitly is an error.

The standalone command configures and builds the complete module graph for the selected
configuration. The standard Release build uses ``_build/isaacsim-libraries-release``.
Wheel assembly validates the CMake source directory, configuration, Python executable, and
required package options before installing anything. Rerun the matching standalone build after
changing compiled module sources or CMake configuration.

The wheel tool packages already-built files. For each distribution, it creates a temporary directory
under ``_build/isaacsim-libraries-wheel-stage``. It installs the ``<group>-python`` CMake
component from the completed build. For release artifacts, it strips staged ELF files with the
toolchain that CMake selected. It then runs ``python -m build --wheel`` without invoking CMake.
Debug wheel stages keep their symbols.

Scikit-build-core creates the wheel metadata and archive. The tool validates the completed wheel
before moving it into the output directory and removes temporary files even after a failure.

To control packaging concurrency, use ``--wheel-jobs`` on the build launcher. The default is up to
four packages at once, limited by the allocated CPU count. Use ``--wheel-jobs 1`` to assemble them
sequentially, or select another positive limit.

Native files follow platform-specific loading rules. On non-Windows platforms, each distribution
owns its native libraries, imported runtimes, and runtime directories. A consumer wheel relies on
its exact requirements on other Isaac Sim wheels rather than repackaging their files.

Windows wheels keep all DLLs and data necessary for a binding beside that binding. Linux wheels
keep the runtime library name (SONAME) and omit aliases used only when linking a consumer.
Native SDK archives keep those link-time aliases. General-consumer wheels do not receive them when
the SDK layout is the source of runtime aliases.

Schema projects declare the standalone ``usd2608`` wheel variant in ``[tool.isaacsim-library]``. It
installs the matching ``<group>-python-usd2608`` component with build tag ``1usd2608``. These wheels
remain ``py3-none-any`` because their payload contains Python and USD data. The wheels must have
the matching OpenUSD runtime.

.. _isaacsim-libraries-packaging-validate-wheels:

Validate wheels before distributing them
------------------------------------------

Validation checks the distribution name and version, dependency metadata, imports, ``py.typed``
markers, namespace layout, and package manifest. Wheels must not contain source tests, caches,
bytecode, or symlinks. Dependency requirements follow
:ref:`isaacsim-libraries-development-packaging-dependencies`.

Use the wheel tool instead of running ``python -m build`` directly. It supplies the temporary CMake
staging directory necessary for the backend. ``pyproject.toml`` intentionally contains no source or
build directory paths.

For wheels with native code, the generated platform tag describes the build host. Apply any
additional repair and validation necessary to meet the release standard, such as manylinux, before
distributing the wheels. Do not edit wheel filenames or metadata tags by hand.

To validate a wheel:

1. Install it into a clean environment without the source or build tree on ``PYTHONPATH``.
2. Import each module in a fresh process.
3. Query the version of the wheel's distribution through ``importlib.metadata``.
4. Check the installed files of the wheel.

Fresh processes keep independently supported native backends from loading incompatible runtime
variants together. Source tests, caches, and symlinks must not be present.

The command writes wheels to ``_build/isaacsim-libraries-artifacts/<configuration>`` by
default. It also writes ``wheel_sizes.json`` beside the wheels. This file records the compressed
size, installed size, and file count of each artifact. It also records wheelhouse totals and
byte-identical duplicate content. Backend scratch trees, CMake install stages, and generated
artifacts are not part of a package's source layout. Do not commit them.

This command installs a completed wheelhouse into a clean target. It validates every declared import
and writes installation metrics:

.. code-block:: text

   ./build.sh libraries --validate-wheelhouse _build/isaacsim-libraries-artifacts/release \
     --install-metrics-output _build/isaacsim-libraries-artifacts/release/wheel_install_metrics.json

The metrics contain the installation duration, final installed file size and count, and validated
package and import counts. Wheel sizes are informational and do not fail a build.

For the primary installation, the validator checks the source URL and SHA-256 digest in pip's
temporary installation report against the selected wheelhouse. An Isaac Sim dependency from
another location fails validation even if its version matches. Declared Python modules must
load from the clean target. Import probes discard inherited Python paths and exclude this
checkout and SDK prefixes in ``CMAKE_PREFIX_PATH`` from executable and library search paths.

The validator downloads the dependency wheels first and then installs without network access.
PyPI publishes ``ovrtx`` only as a source stub that downloads its wheel from
``https://pypi.nvidia.com`` while it builds, so the offline installation cannot build it. When the
validated installation includes ``ovrtx``, as the default whole-wheelhouse validation does, add that
index first:

.. code-block:: bash

   export PIP_EXTRA_INDEX_URL=https://pypi.nvidia.com

Validate a selected installation with ``--install-requirement``. Repeat this option to combine
packages. Each selector names a wheel in the directory and can request its declared extras. The
validator uses the exact local root artifacts and installs only their dependencies. Assert that
optional dependencies stay absent with ``--forbid-distribution``:

.. code-block:: text

   ./build.sh libraries --validate-wheelhouse _build/isaacsim-libraries-artifacts/release \
     --install-requirement 'isaacsim-rendering[lite-gl]' --forbid-distribution ovrtx \
     --install-metrics-output _build/lite-gl-install-metrics.json

Repeat for ``isaacsim-rendering[full-rtx]`` and ``isaacsim-rendering[lite-gl,full-rtx]`` without the absence
assertion. Selected installations validate their installed imports and report their size. They do
not resolve unrelated examples or measure every wheel independently. The default whole-wheelhouse
validation keeps those broader checks. Import probes exclude the invoking interpreter's
site-packages as well as its ``PYTHONPATH``.

Forbidden distribution names must appear in the metadata of a local or downloaded wheel. They can
identify the wheel or a dependency (including optional dependencies). Unknown names fail validation
so misspellings cannot silently pass an absence check. To check a dependency of an unselected
provider, include that provider's wheel in the directory.

.. _isaacsim-libraries-development-packaging-unit-tests:

Run the packaging unit tests without a compiled library build. Add the locked CMake and Ninja
tools to ``PATH``. On Linux, use:

.. code-block:: bash

   PATH="$PWD/.pixi/envs/build-driver/bin:$PATH" \
     PYTHONPATH="$PWD/.pixi/envs/test/lib/python3.12/site-packages" \
     .pixi/envs/build-driver/bin/python -m pytest source/libraries/packaging/tests -q

On Windows, add the absolute path to ``.pixi\envs\build-driver\Library\bin`` to ``PATH`` and set
``PYTHONPATH`` to the absolute path to ``.pixi\envs\test\Lib\site-packages``. Run the same pytest
arguments with ``.pixi\envs\build-driver\python.exe``. Use the ``minimum-test`` environment in
place of ``test`` to exercise the lower bounds.

.. _isaacsim-libraries-development-packaging-dependencies:

Declare Python dependency metadata
====================================

The package's ``pyproject.toml`` defines its Python metadata and runtime dependencies. List
supported version ranges for external dependencies in ``[project].dependencies``. For dependencies
on other ``source/libraries`` packages, use the dynamic metadata provider so every package uses the
shared version:

.. code-block:: toml

   [project]
   dynamic = ["version", "dependencies"]

   [[tool.dynamic-metadata]]
   provider = { path = "../../packaging", module = "isaacsim_libraries_metadata" }
   field = "dependencies"
   names = ["isaacsim-common"]

The provider adds exact requirements such as ``isaacsim-common==7.0.0a2`` using the :ref:`shared
release version <isaacsim-libraries-policy-versioning>`. Keep release-version decisions in that
policy. This section defines how to declare dependencies.

CMake does not create or edit Python project metadata. The standalone build compiles the full module
graph. Wheel assembly installs only the selected package's ``<group>-python`` component, then
packages those files without running CMake again.

Native package dependencies do not automatically become wheel requirements. Select the declaration
that matches how Python consumers use the dependency:

- A required Isaac Sim distribution must also appear in the native package dependency graph. Its
  wheel requirement must use an unconditional exact shared-version pin.
- An optional Python extra can add internal requirements, including another package's extras,
  without adding them to the mandatory native closure. Optional requirements still use an exact
  shared-version pin and markers matching declared extras.
- A native-only dependency can be omitted from wheel metadata.
- An external Python dependency can use a supported version range.

.. _isaacsim-libraries-packaging-optional-capabilities:

Optional capabilities
---------------------

Use ``[project.optional-dependencies]`` for external feature requirements. An extra can be empty
when the base wheel already contains everything necessary for that capability. Multiple extras
combine their requirements.

Rendering backends have separate distributions. ``isaacsim-rendering[lite-gl]`` installs
``isaacsim-rendering-lite-gl``. ``isaacsim-rendering[full-rtx]`` installs ``isaacsim-rendering-full-rtx`` and
its external OVRTX runtime dependency. ``isaacsim-rendering[lite-vk]`` installs
``isaacsim-rendering-lite-vk``. The base rendering wheel carries the renderer participant and its library
configuration. On Linux, it also carries the shared native presentation library.
On Windows, each wheel with native bindings carries its own copy next to its bindings.

Physics engines also have separate distributions. ``isaacsim-physics-engines[physx]`` installs
``isaacsim-physics-engines-physx`` and its OvPhysX runtime; ``isaacsim-physics-engines[newton]``
installs ``isaacsim-physics-engines-newton`` and its Newton runtime. The base wheel provides shared
setup for the installed engines and their USD schemas. It delegates generic OVStage loading to
``isaacsim.usd.ovstage``, which is provided by ``isaacsim-usd``.

For optional internal dependencies, add ``optional-dependencies`` to ``[project].dynamic``. Declare
one provider entry per extra. Internal requirements can select extras from another library. The
provider supplies the shared version:

.. code-block:: toml

   [[tool.dynamic-metadata]]
   provider = { path = "../../packaging", module = "isaacsim_libraries_metadata" }
   field = "optional-dependencies"
   extra = "lite-gl"
   names = ["isaacsim-rendering[lite-gl]"]

For example, ``isaacsim-application[lite-gl]`` selects ``isaacsim-rendering[lite-gl]``.
``isaacsim-rendering[full-rtx]`` selects the OVRTX backend wheel and its external runtime.

Keep required native dependencies unconditional. Extras select dependencies, not wheel contents or
CMake features. Large bundled payloads must have separate distributions before extras can make them
optional. Optional modules must permit base-package import validation without loading an
uninstalled backend. A request for an unavailable backend must give the name of the extra to
install. Keep the errors from runtimes that are installed but broken.

.. _isaacsim-libraries-development-packaging-dependency-notices:

Dependency notices
====================

The launcher collects Python distribution notices from the locked ``native-runtime`` environment
into ``_build/PACKAGE-LICENSES/<key>`` and copies the combined snapshot into each build
profile. CMake installs it under
``share/licenses/<distribution>/isaacsim-libraries-PIP-LICENSES.txt``. Install-contract tests check
that it matches the snapshot.

Native dependencies need their own notices. Some are maintained in ``source/libraries/licenses``
or beside the module that uses them. Others come from the dependency itself: the OpenUSD package's
``PACKAGE-LICENSES`` directory, the OVStage and OVPhysX notice files, and the OmniClient notice
index and archive. Python bindings compile in nanobind and tsl-robin-map, so every distribution
with bindings carries their notices in its Python package.

For Electron and Chromium notices, follow the application runtime's :ref:`inventory and
redistribution review <isaacsim-application-runtime-notices>`.

Runtime registration copies binaries and data. It does not find their license files. Declare each
notice in the owning package with
``isaacsim_add_notice(GROUP <group> FILE <path> [NAME <name>] [RUNTIME] [DEVELOPMENT] [PYTHON])``.
``RUNTIME``, ``DEVELOPMENT`` and ``PYTHON`` name the packages that redistribute the noticed code;
``PYTHON`` covers every Python package of the group. Finalization installs each notice under
``share/licenses/<group>``. Install-contract tests check that every declared notice is installed
and not empty. The shared Python notice snapshot is installed separately by
``IsaacSimPackage.cmake``. Two payloads install notices beside themselves instead: the Electron
runtime keeps its notices with the runtime directory, and cuMotion ships its package notices inside
its Python package.

Keep the notice declarations with the runtime payload declarations. The build fails when the
oneTBB, OmniClient, nanobind or tsl-robin-map release it notices differs from the one it packages.
It does not compare other notices with dependency versions. When you update a dependency, review
its notices. Successful packaging alone does not verify that the notices are current.

.. _isaacsim-libraries-development-packaging-native-archives:

Build native runtime and SDK archives
=======================================

``package.py`` creates native artifacts from CMake install components. It needs no third-party Python
packages and invokes CMake to stage the components.

- ``runtime`` creates a platform-specific ``.tar.gz`` with shared libraries, registered runtime
  data, package metadata, the repository release version, and per-module native ABI metadata.
- ``sdk`` creates a ``.tar.xz`` combining the runtime and development components, adding public
  headers, import libraries, and the relocatable CMake package.

For a native-only SDK, build the ``cpp-library`` profile before packaging. ``package.py`` uses the
configuration of the input build. Run it in the ``build-driver`` Pixi environment to use the locked
Python and CMake tools. The following example builds and packages ``isaacsim_common`` on Linux:

.. code-block:: text

   ./build.sh libraries -r --profile cpp-library
   ./tools/pixi.sh run --locked -e build-driver -- python source/libraries/packaging/package.py runtime \
       --build-dir _build/isaacsim-libraries-cpp-library \
       --output-dir _build/isaacsim-libraries-artifacts/release --group isaacsim_common
   ./tools/pixi.sh run --locked -e build-driver -- python source/libraries/packaging/package.py sdk \
       --build-dir _build/isaacsim-libraries-cpp-library \
       --output-dir _build/isaacsim-libraries-artifacts/release --group isaacsim_common

On Windows, use ``.\build.bat libraries`` and ``.\tools\pixi.bat`` with the same arguments.
``--build-dir`` and ``--output-dir`` are required. Omit ``--group`` to package every configured
distribution. Use ``--config`` with a multi-configuration generator. It runs ``cmake`` from ``PATH``
unless ``--cmake <path>`` selects another executable. The tool stages files under ``.staging`` in the output directory
and removes the staged files before returning.

.. _isaacsim-libraries-packaging-archive-options:

Choose archive size and build time
------------------------------------

Packaging uses up to four workers by default, capped by the allocated CPU count. Set ``--jobs`` to
select another positive worker limit. The CPU limit also applies to explicit counts. The allocation
respects process affinity and visible Linux cgroup quotas. Fractional allocations round down, with
at least one worker.

SDKs default to XZ preset 6 for smaller archives. Use ``--compression-level 1`` for faster packaging
with larger archives and identical installed contents. Levels 0 through 3 use an 8 MiB dictionary to
keep matches across repeated binary payloads. Levels 4 through 9 keep their standard dictionaries.
Runtime archives use gzip compression.

Release archives strip non-runtime symbols from staged ELF shared libraries and executables using
CMake's selected strip tool. Build outputs, linkable object files, and Debug archives keep their
symbols. Windows payloads do not change. Identical ELF binary aliases in the same directory with
matching metadata share one payload inside each archive using tar hardlinks.

.. _isaacsim-libraries-packaging-validate-sdk:

Validate an SDK with its dependencies
---------------------------------------

The USD native SDK owns the shared OVStage runtime and plugin tree. Rendering and physics engine
SDKs depend on the matching USD SDK instead of embedding additional copies. Extract the declared
dependency SDKs into the same prefix before loading native modules. Linux physics modules use a
relative, inherited loader path so OVPhysX's indirect OVStage dependency resolves from that shared
prefix. Python wheels keep their existing runtime owners.

SDK compression and extraction use the XZ functions in the Python standard library. An external
unpacker is not necessary.

SDK packaging also writes ``sdk_sizes.json`` beside the archives. It records compressed size,
extracted file bytes, and file/link counts for each library packaged by that invocation, plus totals
and the platform. Extracted bytes count hardlinked aliases once within an archive, exclude
filesystem overhead, and are measured during archive creation without decompressing it again. The
total is the sum of the individual SDKs. Overlapping paths can make a merged installation smaller.

Archive versions follow the :ref:`shared release policy <isaacsim-libraries-policy-versioning>`.
``package.py`` reads the installed manifest and does not accept a version override. Names are
``<group>-<version>-<platform>-runtime.tar.gz`` or ``<group>-<version>-<platform>-sdk.tar.xz``.

Native archives are ordinary install prefixes. Validate an SDK by extracting it and calling
``find_package(<group> CONFIG REQUIRED)`` from a separate consumer project. Each archive contains
only the selected distribution. Extract an SDK and the SDKs it depends on into the same prefix.
Generated package configuration finds them and checks their versions instead of copying them
into the dependent archive.

.. _isaacsim-libraries-development-packaging-sdk-distribution:

Publish SDKs for example consumers
------------------------------------

The CLI supports locally installed or extracted SDKs through ``CMAKE_PREFIX_PATH``. When it prepares
an example, it downloads the declared native SDKs from the catalog and extracts them into one shared
prefix.

Use one immutable SDK archive per distribution, version, and platform. Build, validate, and upload
the archives. Then generate the CLI catalog.

Use durable download URLs rather than expiring CI artifact links. Public catalogs must have URLs
that release users can access.

The catalog's ``sdks`` entries describe immutable archive URLs, SHA-256 hashes, versions, and native
requirements for each platform. Take dependency information from the archive's
``share/isaacsim/packages/<group>/package.json`` rather than wheel metadata, which can omit
native-only dependencies. See the :ref:`example catalog reference
<isaacsim-libraries-examples-published-wheels-and-example-workspaces>` for its schema and the
:ref:`CLI guide <isaacsim-libraries-cli>` for local SDK commands.
