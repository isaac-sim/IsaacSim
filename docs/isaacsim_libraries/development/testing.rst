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

.. _isaacsim-libraries-development-testing:

=====================
Write and run tests
=====================

During development, run the applicable module tests. Then check that another project can use the
installed package. The shared helpers in ``source/libraries/testing`` support both kinds of checks.
Put module-specific C API tests in ``tests/c``, C++ tests in ``tests/cpp``, and Python tests in
``tests/python``.

Both native test suites use doctest with C++ code, so you can list and filter individual cases. C
API tests include only public C headers and call only C symbols. A separate installation test
compiles a real C consumer to verify C compatibility. This document uses the :ref:`terminology
from the library development guide <isaacsim-libraries-development-libraries-terminology>`.

.. _isaacsim-libraries-development-testing-run-the-tests:

Run the tests
===============

From the repository root, build the libraries. Then select the applicable CTest suites:

.. code-block:: bash

   ./build.sh libraries -r
   ./build.sh libraries -r --test-only --test-regex '^tests-(python-)?isaacsim-viewports-authoring$'
   ./build.sh libraries -r --test-only --test-regex '^tests-install-contract-isaacsim_viewports$'

Use ``.\build.bat libraries`` on Windows. ``--test-only`` does not rebuild changed C++ code.
Omit the regex to run all registered tests for the selected build profile and test group. To run
the installed-example suite separately, pass ``--exclude-test-regex '^tests-examples$'`` for the
first run. Use ``--test-verbose`` for live output and ``--junit-output <path>`` for a
machine-readable report.

Run every registered suite after rebuilding, or rerun tests from the existing build:

.. code-block:: bash

   ./build.sh libraries -r --test
   ./build.sh libraries -r --test-only

Limit concurrent CTest suites with ``--test-jobs``:

.. code-block:: bash

   ./build.sh libraries -r --test --test-regex '^tests-python-isaacsim-common-logging$' --test-jobs 1

Use the CTest selector for the module that you changed. These examples use the shared runner:

.. list-table::
   :header-rows: 1
   :widths: 20 50 30

   * - Module
     - ``--test-regex`` selector
     - Requirements
   * - Application host
     - ``^tests-python-isaacsim-application-host$``
     - Loopback sockets and CPU-only OVStage. No GPU is necessary. Run viewer renderer tests
       separately.
   * - Application host viewport frames
     - ``^tests-python-isaacsim-application-host-viewport_frames$``
     - A GPU. Renders the viewports of a playing world with OpenGL.
   * - OpenGL transform journals
     - ``^tests-isaacsim-rendering-lite-gl(-camera-journal|-sparse-journal|-lite-vk-instance-placement)?$``
     - A GPU. The journal checks run selected cases in fresh processes with OpenGL profiling
       enabled. When the Vulkan provider is built (the default with Python enabled), the instance placement
       check runs OpenGL's native instance cases against the Vulkan provider. Building the OpenGL
       tests also builds the Vulkan provider.

.. _isaacsim-libraries-cli-benchmarks:

Benchmark the installed CLI
===========================

The ``benchmarks.cli`` target uses ``isaacsim.performance.benchmarking`` to measure installed CLI
processes. Its ``requirements.depends`` includes ``tools.cli`` for the offline fixture publisher.
Measured commands use only a disposable local Git repository and local wheel index.

To run it locally on Linux, first create an isolated environment with the CLI wheel and its
compatible dependencies installed. Keep a ``packaging`` 23.2 wheel available locally.
From the repository root, run the following command with absolute paths to the installed launcher
and interpreter:

.. code-block:: zsh

   ./isaacsim-cli.sh run benchmarks.cli -- \
     --scenario ready-run \
     --cli /path/to/venv/bin/isaacsim-cli --python /path/to/venv/bin/python \
     --packaging-wheel /path/to/packaging-23.2-py3-none-any.whl \
     --output /path/to/cli-benchmark.json

Install the CLI wheel with the same interpreter that you pass to ``--python``. Use a short
virtual environment path without spaces so that pip writes a direct interpreter shebang.
It creates and removes fixture workspaces outside the timed spans. It discards one warmup and
writes the standard benchmark JSON report. The ``process`` region measures subprocess wall time
through complete output capture;
whole-sample duration also includes validation. A failed command or assertion invalidates the result.
Use ``--scenario startup``, ``first-use``, or ``ready-run`` and ``--samples`` (default 20).
The ``--timeout`` sets the time limit in seconds for each installed CLI command and interpreter check.
The adjacent ``.identity.json`` records the measured interpreter and package versions separately
from the harness environment.

.. list-table::
   :header-rows: 1

   * - Scenario
     - Timed work
   * - Startup
     - A fresh ``isaacsim-cli --version`` process.
   * - First use
     - ``build alpha`` in a new workspace, including environment creation and local wheel installation.
   * - Ready run
     - ``run alpha`` repeatedly in one prepared workspace, including the example's Python process.
       The captured output must be exactly ``Run`` and ``VALUE 42`` on separate lines.

The fixture build uses a no-op adapter, not a native SDK build. Processes and first-use workspaces
are fresh, but OS, page, and pip caches are shared. Output is captured without a terminal. The
launcher receives ``PYTHONDONTWRITEBYTECODE=1``; isolated Python and pip can still write bytecode.
Do not interpret these measurements as cold-machine performance.

.. _isaacsim-libraries-testing-unit-tests-and-install-contract-tests:

Unit tests and install-contract tests
=======================================

Module unit tests exercise code directly from the build tree and answer: "Does this API behave
correctly?"

Python tests run from an isolated build directory linked to the module's ``tests/python/``
directory. This makes edits available immediately without putting tests in the import package.
Platforms without directory symlinks use a tracked copy. Neither form is installed. Tests must use
pytest temporary-directory fixtures instead of writing beside their source files.

When several modules share domain-specific test helpers, keep those helpers in one module's
``tests/python/`` directory. Other modules reference it with
``isaacsim_add_python_tests(TEST_SUPPORT ...)``. The current suite's test modules take precedence
over the declared support directories when pytest imports them. These helpers stay in the source
tree and are excluded from installation.

An *installation contract test* uses the assembled package from outside the source tree. It answers:
"Can another project use what we ship?" It finds problems that build-tree unit tests cannot find,
such as:

- A public header or shared library was not installed.
- An installed header depends on an undeclared include path or on another header being included
  first.
- An exported CMake target contains a build-machine path or omits a dependency.
- ``find_package(<group> CONFIG REQUIRED)`` fails after the package is moved.
- An installed Python module cannot be imported without the build tree on ``PYTHONPATH``.
- Native package metadata has the wrong version or dependency requirements.
- Source tests or cache files were accidentally included in the Python package.
- The shared ``VERSION`` or a module ``CHANGELOG.md`` was omitted from the documentation component.

Files under ``install_contract/`` are shared templates, not tests for module authors to customize.
CMake fills in the package name, targets, public headers, Python imports, and dependencies. When
you add a module, changes to these templates are usually not necessary.

For modules that depend on native bindings, follow the :ref:`module registration rules
<isaacsim-libraries-development-module-variants>`. Installation tests use those declarations to
select imports for each build profile.

.. _isaacsim-libraries-development-testing-install-contract-lifecycle:

Understand an installation test failure
=========================================

For every complete distribution group, the test does these steps:

1. It installs the group runtime, development, and documentation components into isolated temporary
   prefixes. If Python is enabled, it also installs the Python component.
2. It installs the dependency-group closure into those prefixes. It keeps every exact shared-version
   requirement.
3. It generates a small downstream CMake project from the templates in ``install_contract/``.
4. It configures that project with only the installed prefix and ``find_package``.
5. It compiles each installed public C and C++ header in its own source file. It links that file to
   only its exported module target.
6. It runs the generated native consumers.
7. It starts a fresh Python process and imports every installed Python module.
8. It verifies native package identity, versions, dependencies, typing markers, changelogs, and
   package-content exclusions.

The temporary installation directory is the key boundary. Consumers cannot use module source
directories, build-tree include paths, or the staged development package.

.. _isaacsim-libraries-testing-example-integration:

Diagnose example integration failures
=====================================

The ``tests-examples`` suite copies authored example inputs into an isolated test tree. It uses the
public examples runner to build and test their manifests against installed SDK and Python packages.
Its driver is ``source/libraries/testing/examples/run_examples_test.py``. Run the suite through the
library test launcher. See :ref:`example integration concurrency
<isaacsim-libraries-examples-parallel-builds>` for the command and build limits.

Failed runs keep their scratch trees so you can inspect the installed packages, generated builds,
and logs. Set ``ISAACSIM_EXAMPLES_KEEP_TEST_ROOT=1`` to keep the scratch tree after a successful
run, for example to reuse its compilation databases for clang-tidy.

On POSIX hosts, the example runtime puts the invoking Python environment's native libraries before
the installed SDK libraries on ``LD_LIBRARY_PATH``. This keeps a consistent native dependency family
when the interpreter has already selected libraries such as GLVND. Keep that ordering when
reproducing a failure.

.. _isaacsim-libraries-testing-tutorials:

Verify tutorial outcomes
========================

On Linux, check that the documented commands produce the expected motion and sensor readings.
The runner checks selected steps in the falling cube, mobile robot drive and physics sensor
tutorials. It stops at the first failed command or unexpected reading. Each tutorial runs in a
new temporary workspace. The runner adds ``-- --headless`` to the differential-drive run command
so the example exits without waiting for the viewer to close. It edits only a copy of the example.

Run from the repository root after a Release library build. The mobile robot needs the DD100
asset and a working OpenGL renderer. Use ``--tutorial falling-cube-workflow`` or
``--tutorial physics-sensor-readings`` to run just one of the other workflows.

.. code-block:: bash

   ./build.sh libraries -r
   ./isaacsim-cli.sh --version
   ./tools/pixi.sh run --locked -e docs -- python -m source.libraries.testing.examples.run_tutorials \
       --junit-output _build/tutorials.xml

The source route passes the copied checkout and an isolated example build directory to
``isaacsim-cli.sh``. The version command prepares the pinned Pixi and the example environment
before testing. The source route then runs Pixi offline with installation disabled.

To check an installed CLI, provide a matching release catalog and a directory containing
only wheels for the libraries and their dependencies. The runner rejects direct dependency
URLs in wheel metadata and disables package indexes in a temporary catalog copy.
Set ``BUNDLE`` to the directory containing those files and activate the installed CLI environment
first.

.. code-block:: bash

   ./tools/pixi.sh run --locked -e docs -- python -m source.libraries.testing.examples.run_tutorials \
       --cli "$(command -v isaacsim-cli)" --release "$BUNDLE/release.json" --wheels "$BUNDLE/wheels" \
       --junit-output _build/tutorials-installed.xml

Both routes check where the example loaded the local context. Each command and the wait
for a library build to release the developer environment lock have a 600-second timeout.
Override it in seconds with ``--timeout``. The cube must settle within 5 cm of a
height of 0.5 m, and Newton must step on the CPU. Each turn must move the robot more than
5 cm in the expected Y direction. The IMU readings must arrive in simulation-time order,
within 0.2 rad/s and 0.1 m/s² of the expected angular velocity and specific force.

To extend the checks, register the page in ``source/libraries/testing/snippets/inline_snippets.toml``
and give its command blocks unique ``:name:`` options. Add the example ID, allowed arguments
and measured outcome to ``run_tutorials.py``. Only selected blocks run, without a shell.
The following tests cover command selection and failure cases without a GPU or native build.

.. code-block:: bash

   ./tools/pixi.sh run --locked -e docs -- python -m pytest tools/isaacsim_libraries/docs/tests/test_tutorial_outcomes.py

.. _isaacsim-libraries-development-testing-write-native-tests:

Write native tests
====================

Native suites use the shared doctest entry point. Add only test-case sources to the module's test
registration. Do not supply a custom ``main`` or define ``DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN``.

For resource-based tests, follow :ref:`Register module tests
<isaacsim-libraries-development-libraries-tests>`. Use ``resolveResourcePath()`` from
``source/libraries/testing/cpp/IsaacSimTest.hpp`` to resolve test resources and report missing
inputs clearly.

.. _isaacsim-libraries-development-testing-write-python-tests:

Write Python tests
====================

Use pytest fixtures for temporary files and Hypothesis for generated inputs. The shared session
configuration supplies the ``isaacsim`` Hypothesis profile. To select another profile, set
``HYPOTHESIS_PROFILE``. Import shared resource and array assertions from ``isaacsim_test`` rather
than copying them between modules.

On Windows, the shared pytest configuration restores ``SystemRoot`` if a stripped environment omits
it. This variable is necessary to initialize Winsock and the Python asynchronous I/O modules. Keep
the shared configuration active when running tests from a custom environment.

``resolve_resource_path()`` uses ``ISAACSIM_TEST_RESOURCE_ROOT`` and checks the
``TEST_RESOURCES.md`` sentinel. ``check_array()``, ``check_allclose()``, and ``check_equal()``
support array assertions. ``finite_float_elements()`` supplies finite float32 strategies for
well-conditioned numeric inputs. On Linux, ``find_mapped_grpc_libraries()`` lists the gRPC
libraries that a fresh process maps after it imports a module. Call ``read_stored_column()`` while
the stage has no writers, for example while the simulation is paused. It reads a prim's latest
stored attribute value from World State and returns the flattened value with its publication
ordinal, or ``None`` if the stage stores no such column for the prim. The helper implementations
and docstrings are in
``source/libraries/testing/python/isaacsim_test.py``.

Use the :ref:`locked and minimum dependency profiles <isaacsim-libraries-build-dependency-profiles>`
to check the supported external Python dependency range.

.. _isaacsim-libraries-development-testing-doc-snippets:

Test documentation snippets
=============================

Pages under ``source/libraries`` do not contain inline Python. Write each example as a program in the ``snippets``
directory beside the page, and include a marked region of it:

.. code-block:: rst

   .. literalinclude:: snippets/share_source.py
      :language: python
      :start-after: # [start-share]
      :end-before: # [end-share]

Mark each region with ``# [start-NAME]`` and ``# [end-NAME]`` comment lines. Put setup that the
reader does not need before the start marker, and put assertions that check the documented result
after the end marker. A program must exit with status 0 and must not import pytest.

For each module or distribution ``docs/snippets`` directory, the build registers a
``tests-snippets-<name>`` CTest, where ``<name>`` is the module target or the distribution name.
Builds without Python bindings do not register them. The test runs each program in a new
interpreter, with the same import paths as the Python unit tests. To run all snippet tests, use:

.. code-block:: bash

   ./build.sh libraries -r --test --test-regex '^tests-snippets-'

Write each requirement directive exactly as shown, at the start of a line. For example,
``# doc-snippet: requires=cuda,display`` requires both CUDA and a display.

* Use ``linux``, ``windows``, or ``x86_64`` to specify the operating system or architecture.
* ``cuda`` requires a driver that initializes and reports a device.
* On Linux, ``display`` requires a local X server that accepts a connection or an existing
  Wayland socket. On Windows, it requires a visible window station.

By default, the test skips programs with missing requirements. List a requirement in
``ISAACSIM_DOC_SNIPPETS_REQUIRE`` to fail the test if it is missing. Use
``ISAACSIM_DOC_SNIPPETS_SKIP`` to treat listed requirements as unavailable without checking.

If a program starts OVRTX or a physics engine, add ``# doc-snippet: locks=ovrtx_renderer`` or
``# doc-snippet: locks=physics_backend``. The CTest then shares that resource lock with the unit
suites that use the same backend. The physics lock applies only on platforms that do not run
backend test processes concurrently.

To verify snippet markup, run this command from the repository root. It detects inline Python in
library pages, checks that each include names a marker pair in an existing program, and checks
that each marker pair is included in a page.

.. code-block:: bash

   ./tools/pixi.sh run --locked -e docs -- python -m pytest tools/isaacsim_libraries/docs/tests/test_doc_snippets.py

Test the Python that readers copy
---------------------------------

The ``tests-snippets-inline`` CTest runs selected examples from central guides and displayed regions
from library pages. This can catch an import that appears only in the surrounding snippet program.
Each entry in ``source/libraries/testing/snippets/inline_snippets.toml`` runs in a new interpreter
and temporary directory.

Set ``page`` to the repository-relative path. In ``blocks``, give a unique substring of each Python
block to run, in page order. List one block for an independent example. Group steps that share
state in the same entry. The ``usd_context`` entry shows how to prepare ``scene.usda`` from a text
block, check the result and close the stage even if a step raises an exception. Put requirements
and locks for the selected steps in the entry's ``requires`` and ``locks`` lists. Use the same names
as for whole snippet programs.

Test C and C++ examples
-----------------------

Keep C and C++ examples inline. With the ``standard`` profile and locked dependencies,
CTest registers ``tests-docs-cpp``. This test compiles and links one program per page against
the developer environment and the library that the page describes. It does not run the
program. Compiler and linker errors identify the page and line.

The test combines the blocks in page order, including blocks from an ``include`` directive.
If you use ``start-after`` or ``end-before``, the test compiles only the blocks in the
selected region.

The test puts includes, ``using namespace`` directives, and namespace aliases at file scope.
Other lines go in ``main()``. Use distinct names across blocks to avoid duplicate declarations.
The test treats narrowing conversions and discarded ``[[nodiscard]]`` results as errors.
Check each ``Result``, for example with ``getValue()``.

The check also fails if it cannot read a block. Avoid these cases.

* MyST ``code-block`` options other than Sphinx display options.
* An ``include`` that refers to a missing file or specifies a ``start-after`` or
  ``end-before`` marker that the file does not contain.
* A multiline raw string literal outside a ``file_scope`` block.

**When to run the full pipeline.** Clear "User docs only change" if you edit a page with
inline C or C++ code, a page with an unresolved include, or a file that either page includes.
The same rule covers registered Python and tutorial pages and their inputs.
This applies even if you change only prose. The docs-only pipeline skips compilation, so
``check-library-docs-only`` rejects these changes.

The job checks the merge base, the merge request, and the target branch separately. It
also rejects a docs-only run if any of these revisions contains a symbolic link under
``docs/isaacsim_libraries`` or ``source/libraries``. If a changed file becomes part of an
example only when the branches merge, the target branch pipeline checks it after the merge.

Use ``tools/isaacsim_libraries/docs/cpp_doc_examples.toml`` for details that the page omits.
Give a reason for each entry. To select a block, use text that matches exactly one block
on the page. The docs tests fail if the text matches no blocks or more than one.

* ``preamble`` declares objects that the reader supplies.
* ``targets`` lists additional libraries to link. Pages outside a module's ``docs`` directory
  must name their targets. For the complete page, the test removes each target in turn and expects the build to
  fail, so list only required libraries.
* ``file_scope`` keeps type and function definitions outside ``main()``.
* ``exclude`` omits selected blocks. Only pages in ``EXCLUDE_ALL_ALLOWED`` in
  ``cpp_doc_examples.py`` can exclude every block. Only pages in ``SKIP_ALLOWED`` can use
  ``skip``.

A later header can hide a missing include in an earlier step. Use ``milestone`` to compile and link
the page through a step that readers can try before continuing. Use ``standalone`` when a block
should work on its own, without earlier blocks or a preamble. Both settings use a ``match`` and a
``reason``, like ``file_scope``. Leave fragments such as loop bodies in the complete page.

To check the configuration and compile the examples, run these commands.

.. code-block:: bash

   ./tools/pixi.sh run --locked -e docs -- python -m pytest tools/isaacsim_libraries/docs/tests/test_cpp_doc_examples.py
   ./build.sh libraries -r --test --test-regex '^tests-docs-cpp$'

.. _isaacsim-libraries-development-testing-docstring-examples:

Test docstring examples
=========================

The ``>>>`` examples in Python and nanobind docstrings run in the library's Python unit tests, from
``tests/python/test_docstrings.py``. The file defines its tests with ``library_tests`` of the shared
runner ``source/libraries/testing/python/isaacsim_doctest.py``:

.. code-block:: python

   test_docstring_examples, test_every_docstring_example_is_collected, test_tables_name_docstring_groups = (
       isaacsim_doctest.library_tests(isaacsim.client.prims, fixtures=("context",))
   )

- The runner walks the library's public modules from the imported package, including nanobind
  submodules and the names of each module's ``__all__``, and collects each docstring with examples.
  A class and its own members form one group, with the class docstring first and the members in
  definition order. A module docstring and a module-level function each form their own group.
- ``test_docstring_examples`` runs a group's examples in one namespace, so a method example uses
  the instance that the class example created. ``fixtures`` names the pytest fixtures that supply
  names the examples use without defining them, such as an open ``context``. The runner sets these
  names once, before the group's first docstring, so a class example that replaces or closes
  ``context`` does so for the method examples too.
- ``test_every_docstring_example_is_collected`` parses the docstrings of the library's Python and
  binding sources with the same doctest parser, and compares whole examples, with their
  continuation lines and expected output. It fails for a source docstring that no group collects,
  for example one on a private module or on a class that the package does not export, and for a
  collected docstring whose source it does not read. A docstring that several objects carry, such
  as one that a template binds on several classes, counts once. When the library's classes bind
  docstrings of another library's nanobind helpers, name that directory in ``directories``. A
  ``>>>`` line outside every docstring that the scan reads also fails.
- ``test_tables_name_docstring_groups`` fails for an ``order`` or ``excluded`` entry that names no
  collected group or member, and for an ``openusd_only`` entry that names no group that runs on each
  backend.

The runner compares output with Python's ``doctest`` rules for ``NORMALIZE_WHITESPACE`` and
``ELLIPSIS``. Once a library has the test file, it picks up new examples automatically.

* Use ``# doctest: +NO_CHECK`` to run an example with variable output, such as a device
  count, without comparing the output. You cannot use this option with a traceback.
* Use ``# doctest: +SKIP`` if the runner cannot execute an example, for example because
  it needs a file from the reader. Explain why before the example.
* Pass ``order={"package.Class": ["method"]}`` to run a member's example first. For example,
  show the default value with a getter before a setter changes it.
* Pass ``excluded={"package.Class.method": "reason"}`` to exclude a group or member.

A library whose context works on OpenUSD and OVStage runs its groups on both. The suite passes
``backends=(Backend.OPENUSD, Backend.OVSTAGE)`` and ``is_openusd=lambda backend: backend ==
Backend.OPENUSD``, and its ``context`` fixture takes a ``backend`` argument. A group whose examples
mention a fixture name runs once per backend; any other group runs once, without fixtures. A test requests its fixtures only after the ``excluded`` and ``openusd_only`` checks.

If an example requires OpenUSD, add ``# doctest: +OPENUSD_ONLY`` and explain why before the
example. For instance, a getter might read a schema default that OVStage does not apply.
The runner skips that example on OVStage. Remove the directive when OVStage supports it.

For an entire group, pass ``openusd_only={"package.Class": "reason"}``. On other backends,
the runner executes the group and expects it to fail. A passing group fails the test to
remind you to remove the entry. Any failure in the group counts as expected, so this
setting can hide unrelated errors. Keep groups small or mark only the affected example.

``tools/isaacsim_libraries/docs/tests/test_docstring_examples.py`` reads the sources only. It fails
for a library that has docstring examples and no ``tests/python/test_docstrings.py`` that defines its
tests with ``library_tests``, or whose ``CMakeLists.txt`` does not register its Python tests with
``isaacsim_add_python_tests``, unless its ``PENDING`` table lists the library. Run it from the
repository root:

.. code-block:: bash

   ./tools/pixi.sh run --locked -e docs -- python -m pytest tools/isaacsim_libraries/docs/tests/test_docstring_examples.py

.. _isaacsim-libraries-development-testing-context-contracts:

Test the context contracts
============================

``source/libraries/testing/contracts`` runs one scene against a local OpenUSD stage, local and
joined contexts before and after their runs start, and local and joined simulations. The joined
cases use gRPC. Each case must read and write data as the IData contract says, with the shapes and
element types that the reference OpenUSD stage returns. In each case that has prim structure,
each shape and light class setter that has a getter must round-trip,
and its getter must read as the reference's does. The suite finds these setters from the classes and
fails on a setter without a getter unless it is excluded on purpose. A new setter is therefore
tested without a test change, though a case it fails in needs a known-issue entry. The build
registers the suite as the ``tests-context-contracts`` CTest, which runs in the ``python`` test
group:

.. code-block:: bash

   ./build.sh libraries -r --test --test-regex '^tests-context-contracts$'

``known_issues.py`` lists the checks that fail today, each with part of the text it fails with. A
listed check that fails with that text is reported as an expected failure. If it fails differently,
or passes, the suite fails, so remove the entry when you fix the issue.

.. _isaacsim-libraries-development-testing-implementation-ownership:

Change the right test layer
=============================

Change shared test templates only when the package contract changes for every module. Fix
module-specific headers, dependencies, packaging, or tests in the module itself instead of adding
shared exceptions. Module unit tests verify behavior. Installation tests verify consumption from an
installed prefix.

.. _isaacsim-libraries-development-testing-related-tooling-tests:

Related tooling tests
=======================

Tests for the standalone orchestration and artifact tools are under
``source/libraries/tools/tests``, not in this shared template directory. They cover supported host
selection, pinned build tools, root-build environment and argument selection, package manifests,
generated bindings and schemas, example execution, and build-resource limits. Tests for wheel
orchestration are under ``source/libraries/packaging/tests``.

The library test build registers the tooling ``unittest`` suites with CTest as
``tests-library-build-tool`` and ``tests-library-packaging``. For a focused run that also finds
pytest functions, run from ``source/libraries``. Use the Python executable in the repository's
``.pixi/envs/build-driver`` and expose the selected test environment's site-packages directory.

.. code-block:: text

   PYTHONPATH=<python-test-deps> <library-python> -m pytest tools/tests packaging/tests -q

``<library-python>`` is the locked build-driver interpreter. ``<python-test-deps>`` is the selected
locked or minimum test environment's site-packages directory. It supplies pytest and the packaging
parser. Pytest runs both function-based tests and ``unittest.TestCase`` suites. Some packaging
tests also need the locked CMake and Ninja on ``PATH``. See :ref:`the packaging unit tests
<isaacsim-libraries-development-packaging-unit-tests>` for a complete command.

Together, the layers answer different questions:

- Module unit tests verify API behavior against the standalone runtime.
- Install-contract tests verify relocated native and Python package consumption, including exact
  dependency closure.
- Packaging and build-tool tests verify artifact construction and dependency preparation.
- Example integration tests verify that public consumers build and run against installed packages.

.. _isaacsim-libraries-development-libraries-tests:

Register module tests
=======================

.. code-block:: cmake

   isaacsim_add_c_tests(
       MODULE isaacsim.common.logging
       SOURCES
           tests/c/Logging.cpp
   )

   isaacsim_add_cpp_tests(
       MODULE isaacsim.common.logging
       SOURCES
           tests/cpp/Logging.cpp
   )

   isaacsim_add_python_tests(
       MODULE isaacsim.common.logging
       REQUIRES_BINDINGS
   )

Add ``REQUIRES_BINDINGS`` when a Python test imports a nanobind extension. Use ``TEST_SUPPORT
<module>...`` when a Python suite imports test-only helpers from another registered module. These
helpers remain in the source tree and are never installed. Use ``TEST_DEPENDENCIES <target>...``
for the staging targets of other modules that only the tests import, such as
``stage-isaacsim-context-usd-python``. Those modules are then built for the suite without becoming
dependencies of the module itself.

Use ``ISOLATED_FILES test_<name>.py`` when a test file needs a separate Python process, for example
to keep a native backend's lifetime separate from the rest of the suite. CMake registers it as
``tests-python-<module-target>-<name>`` and omits it from the main suite. To select both, include
both names in ``--test-regex``.

Add ``REQUIRES_NO_BINDINGS`` to a C++ test only when a dependency has separate, incompatible native
and Python-enabled variants. Put C and C++ API doctest cases under ``tests/c`` and ``tests/cpp``.
Put Python tests under ``tests/python``. Never put tests inside the importable ``python/`` package.
C API tests use ``.cpp`` because doctest is a C++ framework, but they must include only public C
headers and call only C symbols.

For native tests, ``RESOURCE_DIR`` sets the working directory. For Python tests, it limits resource
lookup. In both cases, the directory must contain ``TEST_RESOURCES.md``. Set ``TIMEOUT <seconds>``
on ``isaacsim_add_python_tests`` for a positive CTest timeout on the main suite and each of its
isolated files. The standalone ``--test-timeout`` option sets the command-wide default for tests
without their own timeout.

CTest already runs modules in parallel. On Linux x86_64, you can also split one slow
Python suite across processes. Use workers only when one module accounts for most of the
job's run time, its tests are independent, and it has no ``RESOURCE_LOCK`` that forces them
to run in sequence. Enabling workers for every module slowed down the Python tests and
caused some suites to fail. Other platforms ignore this setting.

Set ``WORKERS <n>`` on ``isaacsim_add_python_tests`` to start ``n`` ``pytest-xdist`` workers
with ``--dist loadgroup`` and reserve ``n`` CTest processor slots. To override the count for
all modules that enable workers, run
``cmake -S source/libraries -B <build directory> -DISAACSIM_PYTEST_WORKERS=<n>`` from the
repository root with the build-driver CMake executable.

CMake saves the setting in ``CMakeCache.txt``. Use ``-DISAACSIM_PYTEST_WORKERS=0`` to
disable workers. CTest can still run suites in parallel. Use ``-DISAACSIM_PYTEST_WORKERS=``
with an empty value to restore each module's worker count.

When ``BUILD_TESTING=ON``, the build includes:

- C API doctest unit tests authored under ``tests/c`` and compiled as C++ so individual cases can be
  listed and filtered.
- C++ API doctest unit tests authored under ``tests/cpp``. The test helpers add the shared doctest
  entry point automatically. Module ``SOURCES`` lists contain only module-owned ``.cpp`` test
  sources and reject ``Main.cpp``.
- Python pytest and Hypothesis tests from an isolated test tree against the staged package when
  Python support is enabled. Binding-dependent tests run only when bindings are enabled.
- An exact stable C symbol check only when ``PUBLIC_C_SYMBOLS_FILE`` is supplied.
- One isolated installation test for each complete distribution. It installs the package and its
  dependencies. It compiles every public header independently against
  its exported target. It runs the consumers and imports installed Python modules in a fresh
  process. It also verifies exact dependencies between Isaac Sim distributions and confirms that an
  incorrect dependency version is rejected.

These installation tests are generated only for test builds. Adding a package, public header, Python
module, or binding automatically extends the appropriate test.
