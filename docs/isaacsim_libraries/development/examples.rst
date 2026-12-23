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

.. _isaacsim-libraries-development-examples:

Develop examples
==================

Write an example to demonstrate one useful workflow with the public library APIs. This guide
explains how to add it, test it against installed packages, and prepare its metadata for the CLI. To
run an existing example, start with the :ref:`CLI guide <isaacsim-libraries-cli-guide>`.

Examples use installed Isaac Sim libraries. They do not import private implementation packages or
add library source directories to build and import paths. Windows examples must run on Windows 11.
Linux examples target Ubuntu 24.04 and 26.04 with glibc 2.39 or newer. Use the managed Python 3.12
environment for Python examples, including on Ubuntu 26.04, whose system Python defaults to 3.14.

.. _isaacsim-libraries-development-examples-run-existing-examples:

Run existing examples
-----------------------

To install the CLI and run examples, follow the :ref:`CLI guide <isaacsim-libraries-cli-guide>`. Use the :ref:`source workflow
<isaacsim-libraries-source-guide>` to run examples against local builds. The sections below cover
authoring, testing, and CLI development. To complete ``isaacsim.toml``, use the :ref:`manifest
reference <isaacsim-libraries-development-examples-manifest-reference>`. To prepare a CLI release,
use the :ref:`catalog reference
<isaacsim-libraries-examples-published-wheels-and-example-workspaces>`.

.. _isaacsim-libraries-development-examples-layout-and-authoring:

Add an example
----------------

Select a directory under ``source/examples/`` that matches the example's purpose:

- ``libraries/`` contains focused examples of one public library API.
- ``demos/`` contains larger workflows combining library features with custom interactive controls.
- ``series/<name>/`` contains independently runnable examples grouped by a ``series.toml`` file.

Put independently runnable performance benchmarks under ``source/benchmarks/<category>/`` instead.
They are measured by ``isaacsim.performance.benchmarking``, which they declare like any other library
requirement. See :ref:`benchmarking <isaacsim-libraries-benchmarking>`.

Give every example a concise ``README.md`` explaining the workflow and an ``isaacsim.toml`` manifest
declaring its entry point, dependencies, and tests. Use the manifest reference below for the fields.
The Catalog generates launch commands from the manifest. Keep the README focused on prerequisites,
options, and expected output so it also works in a downloaded workspace.

Keep each example runnable with its declared dependency closure.
Examples must not import or depend on other examples, directly or transitively through ``requirements.depends``.
They may depend on application and tool targets, which can provide shared sources.
This example-to-example restriction does not apply to application or tool consumers.
Do not modify ``sys.path`` or ``PYTHONPATH`` inside example code, or load dependency modules by file path.

Physics-enabled examples in ``series/`` explicitly use CPU dynamics and MBP broadphase. Viewer
examples still use GPU rendering.

Keep each entry point focused on one workflow. Use ``isaacsim.client`` and other public APIs instead
of authoring USD directly when they support the operation. Put test-only setup and assertions in
``test.py``. Then select that file with ``[[test]].path``. Put longer walkthroughs in the tutorial
documentation.

The runner finds ``isaacsim.toml`` files recursively. Examples are published by default. For an
incomplete or private example, set ``published = false``. IDs remain stable when directories move.
Manifest validation rejects missing or unknown fields, invalid values, unsafe paths, and
incompatible build or run settings.

.. _isaacsim-libraries-development-examples-advanced-example-runner:

Build and test examples from source
-------------------------------------

Run the launcher for your platform from the repository root. In developer mode, run
``build`` first. It prepares the library build if it is missing or out of date. Both ``run``
and ``test`` require an up-to-date build.

The launcher uses the matching developer environment, including runtime packages such as
``ovrtx``. It adds the package indexes from the checkout's SDK configuration to your pip
configuration and installs only missing dependencies in the examples workspace.

Examples with the same Python requirements share a cache. Examples without Python packages
do not need one. Package versions must match the runtime. Rebuild the libraries after you
change runtime dependencies. If you replace a cache, rebuild the native examples that use it.

Installed workspaces continue to prepare their own dependency directory. Explicit
``--python-override`` packages are installed in the examples directory without modifying the
developer runtime.

.. code-block:: bash

   ./isaacsim-cli.sh list
   ./isaacsim-cli.sh build [EXAMPLE_OR_SERIES_ID ...]
   ./isaacsim-cli.sh run EXAMPLE_ID_OR_PATH -- [EXAMPLE_ARGUMENT ...]
   ./isaacsim-cli.sh run --no-build EXAMPLE_ID_OR_PATH
   ./isaacsim-cli.sh run nsys --scope full EXAMPLE_ID_OR_PATH -- [EXAMPLE_ARGUMENT ...]
   ./isaacsim-cli.sh test [EXAMPLE_OR_SERIES_ID[:TEST_NAME] ...]
   ./isaacsim-cli.sh test --no-build [EXAMPLE_OR_SERIES_ID[:TEST_NAME] ...]

Use ``.\isaacsim-cli.bat`` with the same arguments on Windows. These launchers run ``isaacsim-cli``
from the checkout. Options such as ``--config Debug`` and ``--build-root PATH`` follow ``run``,
``build``, or ``test``. All launchers use the same CLI parser and example operations in ``source/cli/core/``.

``run --no-build`` and ``test --no-build`` run only builds that are current for the selected
configuration and SDK. If an example has no current successful build, the command fails and asks you
to run ``build`` first.

The source launchers default to ``--dev`` and prepare Pixi. In source mode, use ``build`` before
``run`` to prepare the external dependencies and library SDK. The ``run`` command can rebuild the
selected native example target using those dependencies.

In both modes, ``build`` and ``test`` accept individual example IDs or series IDs. A series selects
all its listed examples. ``:TEST_NAME`` applies only to individual example IDs. Omit IDs to build
all examples or run all example tests. These commands do not run library unit tests.

For example, run the motion generation series or all example tests:

.. code-block:: bash

   ./isaacsim-cli.sh test motion_generation
   ./isaacsim-cli.sh test

.. _isaacsim-libraries-examples-parallel-builds:

Control build concurrency
~~~~~~~~~~~~~~~~~~~~~~~~~~~

To build multiple examples concurrently, set ``--build-jobs``. Limit each build with
``--compile-jobs``:

.. code-block:: bash

   ./isaacsim-cli.sh test --build-jobs 2 --compile-jobs 4

This runs at most two example builds, each with up to four compiler processes. Shared dependencies
are prepared first. Example tests run sequentially unless you set ``--test-jobs`` (below).
Builds are sequential by default. With parallel builds and no ``--compile-jobs``, each build
uses one compiler process.

Parallel builds keep separate setup logs under ``<build-root>/logs/<example-id>/``. Failed builds
report their log paths. ``--verbose`` also streams complete diagnostics.

The library's ``tests-examples`` integration suite builds and tests the installed example
collection. It uses environment variables instead of the runner flags:

- ``ISAACSIM_EXAMPLES_BUILD_JOBS`` sets the maximum concurrent example builds. The default is one.
- ``ISAACSIM_EXAMPLES_COMPILE_JOBS`` sets compiler processes per build. The default is the available
  CPU count divided by the number of concurrent builds, with a minimum of one.
- ``ISAACSIM_EXAMPLES_TEST_JOBS`` sets how many tests that do not use OVRTX run at once; the default
  is one. See :ref:`isaacsim-libraries-examples-parallel-tests`.

The job settings must be positive integers. The suite limits the build settings to the available
CPU budget. They change concurrency but do not change coverage. For example, from the repository
root:

.. code-block:: bash

   ISAACSIM_EXAMPLES_BUILD_JOBS=2 ISAACSIM_EXAMPLES_COMPILE_JOBS=4 \
     ./build.sh libraries -r --test-only --test-regex '^tests-examples$'

``ISAACSIM_EXAMPLES_TEST_GROUP`` selects one group of examples and benchmarks by the first library
owner in each manifest. The groups are ``asset``, ``simulation``, ``robot_motion``, ``rendering``,
and ``other``. Select ``integration`` for the runner and workspace checks. Leave it unset to run
the full suite.

.. _isaacsim-libraries-examples-parallel-tests:

Control test concurrency
~~~~~~~~~~~~~~~~~~~~~~~~~~

Example tests run one after another by default. To overlap them, set ``test --test-jobs``:

.. code-block:: bash

   ./isaacsim-cli.sh test --build-jobs 2 --test-jobs 4

Tests that may render with ``full.rtx`` run strictly one at a time on their own thread, because OVRTX
renderers must not share the GPU. Every other test, including tests that render with the ``lite.gl``
renderer, runs on up to ``--test-jobs`` threads alongside that thread. An example's tests never
overlap, because they share its build and working directories. A test counts as a ``full.rtx`` test
when:

- its example depends on the ``ovrtx`` package;
- its arguments select ``full.rtx`` with ``--backend`` or ``--renderer``, or name ``full.rtx``
  directly; or
- its arguments select no renderer and its example requires a GPU, declares the
  ``isaacsim_rendering_full_rtx`` module, or declares a ``full-rtx`` extra of a module.

A test whose arguments select ``lite.gl`` with ``--backend`` or ``--renderer`` is not a ``full.rtx``
test, and its environment variables are not considered. While tests overlap, each test's console output
is printed as one block when the test finishes, after a ``Starting`` line that appears when it
begins.
Failed tests are listed in discovery order. An interruption or an unexpected error stops the run,
terminating running tests and dropping queued ones. So does a timed-out or cancelled test whose
process is still exiting after it was killed, because that process may still hold the GPU.

.. _isaacsim-libraries-examples-profile-run:

Profile a run or collect test results
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Use :ref:`Nsight Systems capture <isaacsim-libraries-benchmarking-nsight>` to profile a workload.
That guide covers command order, option forwarding, capture scope, and report paths.

To collect individual results and durations, add ``--junit-output /tmp/examples-results.xml`` to
``test``. Each example build and named test has a separate entry, including failures and skips. The
runner updates the report after each operation so completed results remain available if a later test
is interrupted.

.. _isaacsim-libraries-examples-logs:

Find setup logs and diagnose failures
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Setup progress appears on stderr. The example output uses stdout. On a capable terminal, a single
progress row shows the active stage, example or dependency, and elapsed time. The row clears before
the example starts.

Build-only commands keep compiler and linker progress. ``run`` keeps setup output short. Plain mode
uses ordinary text without cursor controls.

Complete setup logs are saved under ``<build-root>/logs`` (by default ``_build/examples/logs``). The
bootstrap and runner can each create a uniquely named log, and logs remain until you delete them.
Failures and actionable warnings show their log paths. ``--verbose`` also shows successful setup
logs, the run command, and full diagnostics. Commands that start no setup subprocess do not create a
log.

To inspect logs from a successful run, open the newest ``setup-*.log`` files in that directory.
Alternatively, run the command again with ``--verbose`` to show their exact paths.

Rich is pinned in the ``examples-runner`` Pixi feature and locked for Linux x86-64, Linux aarch64,
and Windows. Both the ``examples-runner`` and ``build-driver`` environments include it. Before the
first Pixi installation, bootstrap uses plain stage messages when Rich is unavailable. Later runs
also use the installed dependency for bootstrap.

Use ``--plain`` for compact messages without cursor controls, or ``--verbose`` (``-v``) to stream
full setup stdout/stderr while also keeping logs. Put these options before the command or before the
example selector:

.. code-block:: bash

   ./isaacsim-cli.sh run --verbose hello_world.cpp
   ./isaacsim-cli.sh run --plain hello_world.cpp

Put CLI options before the example selector and use ``--`` before example arguments. Some frontend
options are also accepted after the selector, before the example arguments. Runtime stdin, stdout,
and stderr are inherited directly. Setup output modes do not filter or buffer the example.
Redirecting stdout does not redirect progress: progress and launcher messages use stderr.

Piped stderr, CI, ``NO_COLOR``, an unset POSIX ``TERM`` or ``TERM=dumb``, and Windows consoles
without enabled virtual-terminal support use plain messages automatically. Long setup stages report
elapsed time. A terminal shrink switches to plain messages so progress remains readable.

Missing or invalid shared dependencies include a build command that keeps the current configuration
and build root. On Windows, this recovery command is labeled for PowerShell.

On setup failure, the runner prints diagnostic context, the failed command and status, and the full
log path. The runner returns exit code 1 for a build error. It returns runtime exit codes unchanged
(signal exits use the shell convention). Pixi installs the locked runner environment before this
renderer starts and keeps its own output.

.. _isaacsim-libraries-examples-installed-workspace:

Test an installed workspace against an existing SDK
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

An installed examples workspace contains the collection README, the selected examples, and the
shared system requirements. The runner is part of the ``isaacsim-cli`` package. Before using it:

1. Activate an environment containing ``isaacsim-cli``, ``packaging``, ``rich``, the declared Python
   distributions, and necessary third-party runtimes.

2. For native examples, add the installed SDK prefix to ``CMAKE_PREFIX_PATH``.
3. If an example links a package from the active environment, add that environment to
   ``CMAKE_PREFIX_PATH`` too.

Then run from the workspace root:

.. code-block:: bash

   python -m isaacsim_cli build --source-root . --installed
   python -m isaacsim_cli run --source-root . --installed hello_world.python
   python -m isaacsim_cli test --source-root . --installed

With ``--installed``, a data-only root containing ``source/examples`` but no ``source/cli`` uses
this CLI package's worker and the active Python. A root containing ``source/cli`` must provide
its own current worker. A missing or incompatible checkout worker fails instead of using this
package's implementation. Without ``--installed``, source-root commands always use the selected
checkout's implementation. Installed mode skips checkout library builds and Pixi environment
selection, but retains the SDK and dependency checks.

In a source checkout, ``build`` and normal ``test`` prepare external packages. Prepare them with
``build`` before ``run`` or ``test --no-build``. An installed workspace can prepare its dependencies
and build examples as needed. Python packages use your pip configuration. External C++ and Node
packages use ``PIXI_EXE`` when set. Otherwise, the runner downloads its pinned Pixi release into
``BUILD_ROOT/_build/cache/pixi``. Keep custom build directories outside the examples source tree.

Repeated builds reuse Python dependencies when the requirements, Python ABI, platform, installed
package metadata, and recorded package files are present and ``pip check`` succeeds. Generated
renderer caches remain in that installation. To force a fresh installation, add
``--refresh-python-dependencies`` to the ``build`` or ``test`` command before its selector. The
library examples integration test uses this option to validate a fresh installation.

The example runner can prepare selected tests separately from executing them:

.. code-block:: bash

   ./isaacsim-cli.sh test --build-root /path/to/build benchmarks.sensors.camera:smoke --prepare-only
   ./isaacsim-cli.sh test --build-root /path/to/build benchmarks.sensors.camera:smoke --no-build

Preparation installs dependencies and builds the same examples that the test command would use,
without running any tests. ``--prepare-only`` and ``--no-build`` are mutually exclusive.

The installer must resolve selected Isaac Sim and external dependencies together. A selected series
includes all of its steps. The source tree and installed workspace contain no generated build or
dependency files.

.. _isaacsim-libraries-examples-develop-the-cli-and-terminal-ui:

Develop the CLI and terminal UI
---------------------------------

Use :ref:`source mode <isaacsim-libraries-source-guide>` when developing the CLI against a checkout.
Restart the TUI after changing frontend code or its catalog. For interactive workload stdin, use the
CLI.

To browse a source checkout without installing the CLI, run from the repository root:

.. code-block:: bash

   ./isaacsim-cli.sh tui --source-root .

Use ``.\isaacsim-cli.bat`` on Windows. The source launcher supplies the TUI dependencies
through Pixi, and the TUI can prepare the library build when necessary. See :ref:`terminal UI
controls <isaacsim-libraries-cli-tui>` for navigation and actions.

The frontend is part of the ``isaacsim-cli`` package in ``source/cli``, with shared ``core/``,
optional ``tui/``, and a ``main.py`` command entry point. ``core/`` also holds the example manifest,
catalog, contract, and execution modules. ``_run.py`` is the checkout launcher. Use
the following command to build a wheel, smoke-test its installation in a fresh environment, and run
the backend, CLI, and TUI tests:

.. code-block:: bash

   ./build.sh cli --test

The installed CLI runs ``download --all`` against a local Git repository. The test compares each
downloaded file with the committed content for the wheel's catalog. It also checks that the CLI
rejects a scene stored as a Git LFS pointer, even if the local checkout contains the full scene.

The native CLI tests look for CMake on ``PATH``. If a Python-installed ``cmake`` launcher fails
with ``No module named cmake`` inside the test environment, use the standalone executable from
the Linux library build:

.. code-block:: bash

   PATH="$PWD/.pixi/envs/build-driver/bin:$PATH" ./build.sh cli --test

The build writes wheels to ``_build/packages/cli/``. ``--output-dir PATH`` overrides that location.
Windows uses ``.\build.bat cli`` with the same options. The build stages the package, catalog,
templates, and version in a temporary copy. Use the :ref:`catalog reference
<isaacsim-libraries-examples-published-wheels-and-example-workspaces>` to select the SDK and source
repository for the wheel.
Install the generated wheel with its ``[tui]`` extra:

.. code-block:: bash

   python -m pip install '_build/packages/cli/isaacsim_cli-VERSION-py3-none-any.whl[tui]'
   isaacsim-cli list --source-root .
   isaacsim-cli build --source-root . hello_world.python
   isaacsim-cli run --source-root . hello_world.python
   isaacsim-cli test --source-root . hello_world.python
   isaacsim-cli tui --source-root .

Source ``build`` checks the library build for the selected ``--config``. If that build is missing or
stale, ``build`` runs the library build (``./build.sh libraries -r`` or ``./build.sh libraries -d``)
first. It does not build wheels. Prepare example dependencies with ``build`` before ``run``. The source TUI can also
prepare the library build when necessary.

Select source mode with ``--source-root PATH`` after the command and before the ``--`` separator.
Otherwise an installed CLI's terminal ``build``, ``run``, and ``test`` use a wheel workspace in the
current directory or at ``--workspace PATH``. The TUI opens the current
directory if it is a workspace. Otherwise the TUI opens its chooser, unless you give ``--workspace``
or ``--source-root``.

``isaacsim-cli.sh`` and ``isaacsim-cli.bat`` run this CLI from the checkout in its Pixi environment. Their
``build``, ``run``, and ``test`` commands use the checkout unless the current directory is a
workspace or you give ``--workspace PATH``. The CLI starts in your current directory, so relative
CLI paths such as ``--build-root`` and ``--workspace`` resolve from it. The examples runner starts in
the checkout root, so runner options such as ``test --junit-output`` resolve from the checkout root.
``download``, ``init``, and ``create`` never use the launcher's checkout. ``init`` requires an explicit
``--source-root``.

Install the base package without ``[tui]`` for these CLI commands. Textual is necessary only for the
TUI. Use ``--`` to separate example arguments from CLI options. Use the command's ``--help`` to
see its CLI options. ``--build-root``, ``--build-jobs``, and ``--compile-jobs`` apply only to a
source checkout.

These tests exercise UI behavior and subprocess handling without launching Isaac Sim.

.. _isaacsim-libraries-development-examples-manifest-reference:

Manifest reference
--------------------

.. _isaacsim-libraries-development-examples-top-level-fields:

Top-level fields
~~~~~~~~~~~~~~~~~~

.. list-table::
   :header-rows: 1

   * - Field
     - Required
     - Description
   * - ``id``
     - Yes
     - Stable selector made of lowercase, dot-separated segments matching ``[a-z][a-z0-9_]*``.
   * - ``title``
     - Yes
     - Non-empty user-facing title.
   * - ``summary``
     - Yes
     - Non-empty summary of the example's purpose.
   * - ``owners``
     - Yes
     - Non-empty, unique public API owner IDs, such as ``isaacsim.common.logging``.
   * - ``published``
     - No
     - Boolean discovery switch. The default is ``true``.
   * - ``categories``
     - No
     - Unique discovery names that match ``[a-z][a-z0-9_]*``. Can be empty.
   * - ``topics``
     - No
     - Unique cross-cutting discovery names. Can be empty.
   * - ``references``
     - No
     - Ordered, unique published catalog IDs for generated related-entry links. Can be empty.
   * - ``build``
     - Yes
     - Build adapter table.
   * - ``run``
     - Yes
     - Entry-point table.
   * - ``requirements``
     - Yes
     - Direct library, package, and system requirements.
   * - ``test``
     - No
     - Array of named test configurations.

Add ``references`` at the top level to link to relevant examples, benchmarks, applications, or tools:

.. code-block:: toml

   references = ["robot_policy.locomotion", "application.custom_panel"]

Documentation catalog generation resolves these IDs against all published examples, benchmarks, applications, and tools
and uses their titles to generate a **Related examples** section. Unknown or unpublished IDs
fail catalog generation. Links follow stable IDs, so moving source directories does not change
the links. References are one-way links and cannot name the example itself. They do not add
build dependencies, downloads, tests, or series membership. A downloaded workspace can contain
an example without downloading its references.

A manifest version is not necessary because the examples, runner, installer, and libraries are
distributed together. If you use SDKs from an earlier release, run the example tests to check
compatibility.

.. _isaacsim-libraries-development-examples-build-and-run-adapters:

Build and run adapters
~~~~~~~~~~~~~~~~~~~~~~~~

.. list-table::
   :header-rows: 1

   * - Table
     - Field
     - Required
     - Description
   * - ``[build]``
     - ``adapter``
     - Yes
     - ``none``, ``cmake``, or ``npm``.
   * - ``[build]``
     - ``path``
     - For ``npm``
     - Package directory within the application, containing ``build.mjs``.
   * - ``[build]``
     - ``targets``
     - For ``cmake``
     - Non-empty, unique targets matching ``[A-Za-z0-9_][A-Za-z0-9_.+-]*``.
   * - ``[run]``
     - ``adapter``
     - Yes
     - ``executable``, ``python``, or ``command``.
   * - ``[run]``
     - ``target``
     - For ``executable``
     - Target listed in ``build.targets``.
   * - ``[run]``
     - ``path``
     - For ``python``
     - Existing script beneath the example root, expressed as a relative POSIX path.
   * - ``[run]``
     - ``command``
     - For ``command``
     - Executable name resolved on the prepared environment's ``PATH``. Paths and shell syntax are
       not permitted.
   * - ``[run]``
     - ``arguments``
     - No
     - Ordered default arguments. Empty and duplicate strings are permitted.
   * - ``[run]``
     - ``documentation_arguments``
     - No
     - Additional arguments shown in the Catalog commands. These are not run or test defaults.

The ``none`` build adapter accepts no additional fields. The ``cmake`` adapter must have
``CMakeLists.txt``. Executable examples must use this adapter. A Python-only example normally
combines ``build.adapter = "none"`` with ``run.adapter = "python"``.

Applications can use ``build.adapter = "npm"`` with ``path = "client"`` and a pinned ``nodejs``
package in ``requirements.pixi_packages``. The adapter writes ``package.json`` in ``path`` from
``requirements.npm_packages``, runs ``npm install``, and then runs ``node build.mjs``. Both commands
use the prepared Pixi environment; no system Node or Pixi installation is needed. A build is current
until a file in the application changes. Type errors must fail the build before resources are staged.

Sharing Python sources
~~~~~~~~~~~~~~~~~~~~~~

An example can import Python code from applications or tools in ``requirements.depends``.
It must not import another example. Use the manifest ID to select a dependency and the
Python module or package name to import it.

Put shared modules or packages directly in the dependency's source directory. The runner
adds this directory to the import path by default. Choose distinct names because the runner
does not isolate imports or check for name conflicts. Put startup code inside
``if __name__ == "__main__"`` so that an import does not start an application.

Declare external pip packages separately from target dependencies in
``requirements.python_packages``. The runner collects these requirements from both direct
and indirect dependencies.

For each run or test, the runner adds only that consumer's transitive dependency directories.
It does not add unrelated targets or the whole workspace.
It adds absolute paths after applying test environment overrides and preserves the prepared library and external dependency paths.
It never modifies the parent process environment. Dependencies do not start automatically.
No additional ``pyproject.toml``, helper installation, or example-side path mutation is needed.

For manual Python execution, install compatible Isaac Sim libraries and external dependencies into the active environment.
Acquire the complete target dependency closure, then set absolute import roots outside the example:

.. code-block:: bash

   PYTHONPATH=/absolute/workspace/provider python /absolute/workspace/consumer/main.py

Add all required provider roots using the platform's path separator. Configure required native runtime paths separately.
Python isolation options such as ``-I`` and ``-E`` ignore this environment setup.

Sharing CMake sources
~~~~~~~~~~~~~~~~~~~~~

For each transitive target dependency, the CLI supplies an absolute CMake cache variable:
``ISAACSIM_TARGET_SOURCE_DIR_<id>``. The suffix is the exact manifest ID, including dots.
Unrelated targets and the consumer itself receive no variable.
For example, a consumer that depends on ``my.helper`` can use:

.. code-block:: cmake

   add_subdirectory("${ISAACSIM_TARGET_SOURCE_DIR_my.helper}" helper-build EXCLUDE_FROM_ALL)
   target_link_libraries(my_app PRIVATE helper_library)

The provider needs no install or export rules for this approach.
It must support subdirectory use and avoid conflicting CMake target names or project-wide settings.
In a diamond dependency graph, two subprojects may both add the same shared library.
The CLI deduplicates target dependencies, but it does not deduplicate CMake ``add_subdirectory()`` calls.
Guard each addition with the shared CMake target name:

.. code-block:: cmake

   if(NOT TARGET helper_library)
       add_subdirectory("${ISAACSIM_TARGET_SOURCE_DIR_my.helper}" helper-build EXCLUDE_FROM_ALL)
   endif()
   target_link_libraries(my_app PRIVATE helper_library)

Use the same library target and compatible options throughout the CMake project.
The automated source-composition tests use the Linux CMake and C++ toolchain.

This compiles dependency sources inside the consumer's build; it does not reuse separately built artifacts.
Dependency source changes invalidate the consumer, even when the dependency was rebuilt separately.
Removing a dependency also removes its cached source variable on the next configure.

For manual builds, supply the same variable explicitly, alongside the required SDK and toolchain settings:

.. code-block:: text

   cmake -S /absolute/consumer -B /absolute/build -DISAACSIM_TARGET_SOURCE_DIR_my.helper:PATH=/absolute/provider

The runner activates external C++ packages from the dependency closure for builds, runs, and tests.
``--no-build`` rejects stale or missing dependencies. Moving a workspace requires rebuilding its native targets.
The CLI does not install target dependencies or deploy shared libraries.

.. _isaacsim-libraries-development-examples-run-commands:

Run commands
~~~~~~~~~~~~

For a source build, prepare and run the example from the repository root:

.. code-block:: bash

   ./isaacsim-cli.sh build EXAMPLE_ID
   ./isaacsim-cli.sh run EXAMPLE_ID

Use ``isaacsim-cli.bat`` on Windows. Commands run in the foreground. To stop a long-running
command, press **Ctrl+C**. The runner prepares ``PATH`` and native-library paths from the developer
build or installed workspace. It launches ``command`` executables directly, passing ``arguments``
followed by any extra arguments after ``--``. ``test EXAMPLE_ID:NAME`` selects a test configuration.

.. _isaacsim-libraries-development-examples-requirements:

Requirements
~~~~~~~~~~~~~~

.. list-table::
   :header-rows: 1

   * - Field
     - Required
     - Description
   * - ``system``
     - No
     - Unique capabilities from ``cmake``, ``c``, ``cpp``, ``gpu``, ``python``,
       ``python_development``, and ``node``.
   * - ``platforms``
     - No
     - Supported hosts from ``linux-64``, ``linux-aarch64``, and ``win-64``. Omit to allow all hosts.
   * - ``python_packages``
     - No
     - Exact external Python requirements, such as ``transitions==0.9.3``.
   * - ``cpp_packages`` or ``pixi_packages``
     - No
     - Exact lowercase Pixi package pins, such as ``fmt==7.0.3`` or ``nodejs==26.12.1``. Use only one field.
   * - ``npm_packages``
     - No
     - Exact lowercase npm package pins, such as ``typescript==5.9.3`` or ``@types/node==24.19.2``.
   * - ``depends``
     - No
     - Stable manifest IDs of target dependencies. Examples must not depend on other examples, even transitively.
   * - ``modules``
     - Yes
     - Direct Isaac Sim library distributions. May be empty.

Platform restrictions apply before dependency setup. Collection builds and tests skip unsupported
examples; an explicit ``run`` reports the required platform. Skipped tests appear in JUnit reports.
The ``requirements`` query excludes unsupported examples and their dependencies, while the catalog
retains every example and its declared platforms. For example, the Pink example declares
``platforms = ["linux-64"]`` because its Isaac Sim module is built only for Linux x86_64.

Write ``modules`` as a list of inline records under ``[requirements]``:

.. code-block:: toml

   [requirements]
   system = ["python"]
   modules = [
       { name = "isaacsim_common", surfaces = ["python"] },
   ]

Each record has a unique ``name`` matching ``[a-z][a-z0-9_]*``. Its ``surfaces`` array contains
``native_sdk``, ``npm``, ``python``, or a combination. These values select the distribution's
development, npm, or Python files. With installed wheels, the ``npm`` build adapter links each
``package.json`` that an ``npm`` distribution ships. Runtime files are always installed. Declare surfaces for every distribution, regardless of
the example's ``system`` capabilities. You can also use the equivalent ``[[requirements.modules]]``
syntax.

Examples that import a backend directly declare its distribution. An OpenGL-only example declares:

.. code-block:: toml

   [[requirements.modules]]
   name = "isaacsim_rendering_lite_gl"
   surfaces = ["python"]

Declare both ``isaacsim_rendering_lite_gl`` and ``isaacsim_rendering_full_rtx`` when an example exercises
both backends, and ``isaacsim_rendering`` when it uses the renderer participant of
``isaacsim.rendering.manager``. Physics engines follow the same rule: declare ``isaacsim_physics_engines_physx``,
``isaacsim_physics_engines_newton``, or both.

Python requirements can also select optional capabilities through a package's ``extras``, such as
``{ name = "isaacsim_application", surfaces = ["python"], extras = ["lite-gl"] }``. Extras use
normalized lowercase names, require the ``python`` surface, and combine when several examples
share an environment. They select Python dependencies, including separate backend wheels.
The selected surfaces determine the native SDK contents. Application arguments select the renderer.

Use ``depends`` when a workload needs another authored target, rather than copying its sources:

.. code-block:: toml

   [requirements]
   depends = ["applications.sim_viewer.host"]
   system = ["python"]
   modules = [{ name = "isaacsim_performance", surfaces = ["python"] }]

The runner resolves target IDs transitively and rejects missing IDs and dependency cycles.
It prepares their library and package requirements, builds dependencies before dependents,
and includes their authored files in selected release workspaces. Shared dependencies build once.
Running or testing a target does not start dependency processes or select dependency tests.
``--no-build`` requires current builds for the entire dependency closure.
Application targets may have nested manifests, such as the viewer's host-only target.
Depending on ``applications.sim_viewer.host`` does not build the viewer's Node frontend.

Each target owns its authored directory except nested directories that contain another ``isaacsim.toml``.
Declare those nested targets explicitly in ``depends`` when their files are needed.
Delivery includes the dependency closure and enclosing series metadata, but does not include unrelated series steps.
The isolated CI workspace merges authored files for overlapping selections; workspace acquisition preserves existing user edits.

JSON listings and release catalogs use schema 3. Requirements responses always use schema 2.
Direct JSON consumers must preserve the requested extras.

Declare only direct dependencies and capabilities:

- ``cmake`` builds must have ``native_sdk``, ``cmake``, and at least one of ``c`` or ``cpp``.
- Python runs must have ``python``.
- CMake-built Python examples must also have ``python_development``.
- ``python_development`` must have ``python``.
- ``python_packages`` must have a Python run adapter and ``python``.
- ``cpp_packages`` or ``pixi_packages`` must have the npm adapter, or the CMake adapter and ``cpp``.
- The npm adapter must declare a pinned ``nodejs`` Pixi package.
- ``npm_packages`` and the ``npm`` module surface must have the npm adapter.

``gpu`` states that an NVIDIA GPU is necessary for the example at run time. It is the only
capability that the developer environment cannot install, so the runner asks the driver for the
host devices. If it finds none, it reports the example tests as skipped. It does not fail them.
Declare ``gpu`` only when the example cannot produce a result without a GPU.
For mixed-renderer examples, the runner skips individual tests that select ``full.rtx`` with
``--backend`` or ``--renderer`` on hosts without an NVIDIA GPU. Tests that select ``lite.gl``
can still run if the example and its dependencies have no ``gpu`` requirement.

Pin each Python and C++ package to one exact version with ``==``. External ``python_packages``
cannot use URLs, paths, editable or version-control installs, markers, extras, ranges, wildcards, or
pip options. If several examples use the same package, their pins must agree. Tool and language
versions come from ``source/libraries/system_requirements.toml``. Do not repeat them in example
manifests.

.. _isaacsim-libraries-development-examples-tests:

Tests
~~~~~~~

Each ``[[test]]`` table defines a named configuration. It runs the normal entry point unless a
Python or executable example selects a dedicated ``test.py`` with ``path``. For an executable
example, the runner passes the built executable path as the script's first argument, followed by
the configured test arguments. The script runs the executable and checks its results.

.. list-table::
   :header-rows: 1

   * - Field
     - Required
     - Default
     - Description
   * - ``name``
     - Yes
     - —
     - Unique name matching ``[a-z][a-z0-9_]*``.
   * - ``path``
     - No
     - Normal run entry point
     - Existing Python test script beneath the example root. Only Python and executable run
       adapters accept this field.
   * - ``arguments``
     - No
     - ``run.arguments``
     - Replacement argument list. An explicit empty array passes no arguments.
   * - ``timeout_seconds``
     - No
     - ``60``
     - Positive integer timeout before the runner terminates the process tree.
   * - ``expected_exit_code``
     - No
     - ``0``
     - Required integer exit code.
   * - ``stdout_contains``
     - No
     - Empty
     - Unique output substrings that must appear on standard output.
   * - ``stderr_contains``
     - No
     - Empty
     - Unique output substrings that must appear on standard error.
   * - ``environment``
     - No
     - Empty
     - String-valued environment overlay for the test.

Write an environment overlay as ``[test.environment]`` after its ``[[test]]`` table. Names must
match ``[A-Za-z_][A-Za-z0-9_]*``, values must not contain secrets, and the overlay cannot override
``PYTHONDONTWRITEBYTECODE``. The runner reports an example with no test configuration as skipped. It
also skips all tests for examples with a ``gpu`` requirement if the host has no GPU.

.. _isaacsim-libraries-development-examples-series:

Series
~~~~~~~~

A series is defined by ``series/<name>/series.toml``. Use ``kind = "sequence"`` when examples have a
meaningful order, or ``kind = "collection"`` when they simply share a workflow or problem. Each
``[[step]]`` names an example in the same series and assigns it a ``beginner``, ``intermediate``, or
``expert`` level. List every example under the series exactly once.

.. _isaacsim-libraries-examples-published-wheels-and-example-workspaces:

Prepare a CLI release catalog
-------------------------------

Release wheels bundle a catalog listing example IDs, file inventories, the repository commit, and
SDK wheel metadata. The CLI fetches source files on demand through Git. The build generates the
catalog offline from the committed example and library sources:

.. code-block:: bash

   ./build.sh cli

Builds use the SDK version and package indexes in ``source/cli/sdk.toml`` by default.
Examples and their runner come from the committed checkout snapshot. The SDK can come from an
earlier snapshot. Test compatibility between those snapshots and use sources your users can access.

Use ``./build.sh cli --public`` to build with the release defaults and require approved public
hosts in the catalog URLs. Generate the catalog from the commit available in the declared source
repository. The catalog generator is available at ``source/cli/catalog_build.py``.

Override the SDK version, source repository, and wheel index with ``ISAACSIM_CLI_VERSION``,
``ISAACSIM_CLI_REPOSITORY``, and ``ISAACSIM_CLI_INDEX_URL``. Set the SDK archive base URL with
``ISAACSIM_CLI_SDK_BASE_URL`` and the documentation URL with ``ISAACSIM_CLI_DOCS_URL``.
``./build.sh cli --catalog PATH`` (or ``ISAACSIM_CLI_CATALOG``) uses an existing catalog.

Use ``--release-url`` for runtime catalog overrides (``file:///...`` works). Wheel workflows use
Python 3.12 (``--python PATH`` overrides it). The bundled catalog declares its SDK ``index_url`` and
``extra_index_urls``.

Custom catalogs can omit extra indexes or use an empty list for a self-contained wheelhouse.

Pip considers all configured indexes together. They are not ordered fallbacks. SDK versions stay
pinned. Workspace preparation resolves all selected dependencies together and runs ``pip check``
before marking the environment ready.

Catalog updates do not change existing workspaces. To select a different source repository or revision, create a new workspace from a
catalog that declares that repository and pinned commit.

To bundle and test an existing catalog, run this command from the repository root:

.. code-block:: bash

   ./build.sh cli --catalog /path/to/release.json --test

When testing a custom catalog or an existing wheel, the download tests look for the
``source_revision`` commit in this checkout and in the catalog's local Git repository, if
specified. If the commit is unavailable offline, local runs skip only the download tests.
CI requires the commit to be available.

For native SDKs, the optional ``sdks`` field in ``release.json`` maps each platform to its available
distributions. For example:

.. code-block:: json

   {
     "linux_x86_64": {
       "isaacsim_common": {
         "url": "https://HOST/RELEASE/isaacsim_common-7.0.0a2-linux_x86_64-sdk.tar.xz",
         "sha256": "SHA256_OF_PUBLISHED_ARCHIVE",
         "version": "7.0.0a2",
         "dependencies": {}
       }
     }
   }

Use immutable archive URLs and SHA-256 hashes from publication. Copy distribution names, versions,
and dependency maps from each native archive's ``share/isaacsim/packages/NAME/package.json``, not
wheel metadata. Include its dependency closure for each platform.

Catalog schema 3 records the source repository, commit, file inventory, and SDK metadata. To
select a different source repository or revision, create a new workspace from a catalog that records
it. Each example's file inventory includes its own folder and series metadata. The separate
``common_files`` inventory contains shared license and system-requirement files, plus the collection
README. The CLI package supplies the runner. To print the canonical file inventory, run this command
from the repository root with a Python interpreter that provides ``packaging``:

.. code-block:: bash

   python source/cli/_run.py packaging

The inventory rejects symlinks and LFS pointers.
