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

.. _isaacsim-libraries-development-policy:

===============================================
Library compatibility and contribution policy
===============================================

Use these conventions for public API changes, package version updates, and contributions.

.. _isaacsim-libraries-code-style-and-api-documentation:

Format code and document its public contract
==============================================

The standalone library tree uses C11, C++17, and Python 3.12. C and C++ share the repository
``.clang-format`` configuration: Allman braces, four-space indentation, a 120-column limit, and
left-aligned pointers. The shared formatter controls mechanical layout. The language rules control
naming, ownership, error handling, and API design.

Before you commit, :ref:`run formatting and lint checks <isaacsim-libraries-policy-lint>`. The
detailed language rules are in :ref:`isaacsim-libraries-coding-standards`.

File extensions identify the native-language contract:

- ``.h`` and ``.c`` are C and use ``PascalCase`` file stems. Public C headers must compile
  independently as C11 and when included from C++17.
- ``.hpp`` and ``.cpp`` are C++ and use ``PascalCase`` file stems. A ``.cpp`` file that implements
  or tests a C ABI still follows C++ source style.
- C API doctest cases are under ``tests/c`` but are ``.cpp`` because doctest is a C++ framework.
  They include and call only the public C API. The install contract compiles the installed headers
  and consumer with the C compiler.

Public C APIs use the same identifier casing as C++: module-prefixed ``camelCase`` functions,
``PascalCase`` types, and ``camelCase`` fields, parameters, and local variables. Dotted module names
are flattened without separators, so ``isaacsim.common.logging`` becomes the
``isaacsimCommonLogging`` function prefix and the ``IsaacSimCommonLogging`` type prefix. Macros and
unscoped C enum constants remain uppercase and module-prefixed. C API Doxygen comments document
pointer ownership, nullability, buffer sizes, units, result values, thread safety, callback
behavior, and ABI initialization. Public C++ APIs use Doxygen and document the same caller-visible
contract, including exceptions only when the API can throw.

Python implementation code is under ``python/impl``, owns ``__all__``, uses type annotations and
Google-style docstrings, and targets Python 3.12. The outer ``python/__init__.py`` remains the fixed
packaging facade. Python API tests use pytest and Hypothesis under ``tests/python``. Build and
packaging tool tests can use ``unittest``. Python-facing docstrings authored in nanobind C++ sources
follow the Python documentation convention and remain consistent with the generated stubs.

The :ref:`coding standards <isaacsim-libraries-coding-standards>` apply globally by language.
C and C++ have separate code-style and Doxygen rules. Python has shared code-style and Python API
docstring rules.
Python-facing strings in nanobind sources follow the same Python docstring contract while their
surrounding code follows C++ style. Module-specific requirements are limited to the structure,
build, testing, packaging, and ABI contracts documented here. CMake files use the global CMake
style: target-based dependencies, explicit inventories, lowercase commands, and four-space
indentation. Do not hand-format generated export headers, generated ``.pyi`` files, package
manifests, or ABI symbol output.

.. _isaacsim-libraries-policy-lint:

Run formatting and lint checks
=================================

Before you commit, run the pre-merge check from the repository root:

.. code-block:: bash

   ./tools/pixi.sh run --locked -e ci -- python tools/checks/pre_merge_validate.py --modified

It checks formatting, Ruff, pydoclint, and clang-tidy for staged, unstaged, and untracked code in
the maintained source scope. When files under ``source/libraries`` change, it also checks shared
library version and dependency metadata. When example, benchmark, or application files change, it
checks the Isaac Sim imports of every example against the library build of ``--config``, and skips that check without
a build. Add ``--fix`` to apply formatting and lint fixes, then
stage the resulting edits. To check every change on a branch, for example before you push, replace
``--modified`` with ``--base-branch <target-ref>``. On Windows, use ``tools\pixi.bat`` instead of ``./tools/pixi.sh``.
Clang-tidy needs a compilation database for changed C/C++ files, as described below; pass
``--compile-commands`` or ``--config`` to select one. Run the script with ``--help`` for its other
options.

To run one tool directly, use these launchers. They use the pinned Pixi ``quality`` environment:

.. code-block:: bash

   ./format_code.sh --verify
   ./format_code.sh --modified
   ./lint_code.sh --ruff --pydoclint --attribute-comments --diff-only

``--verify`` checks formatting without editing files. ``--modified`` formats local changes. On
Windows, use ``format_code.bat`` and ``lint_code.bat``. Formatting supports explicit file paths,
``--python-only``, ``--cpp-only``, and ``--list``. Its default selection is the maintained source
scope that ``lint_code`` checks. ``--modified`` formats changed files anywhere except the directories
that scope excludes. This option selects staged and unstaged tracked changes. Pass explicit paths
for untracked files.

``lint_code`` checks maintained ``source/libraries``, ``source/examples``, ``source/applications``,
``source/benchmarks``, ``source/cli``, and ``tools`` roots by default, excluding Packman and Repoman
bootstrap code, third-party source trees, and generated or installed client directories
(``dist``, ``.client-build``, ``node_modules``). It checks Python and C/C++ only; JavaScript and
TypeScript client code is checked by ``pixi run clients-check``. Use ``--path`` to select another
location; excluded directories stay unchecked even there, and ``lint_code`` reports each path it
skips. It runs Python and C/C++ checks by default. If you select a Python tool such as ``--ruff``,
the run includes only Python. To include clang-tidy, add ``--cpp``. To select a language, use
``--cpp-only`` or ``--python-only``.

To run the repository-wide Python lint checks, use ``./lint_code.sh --python-only --ruff
--pydoclint --attribute-comments``.

Prepare a CMake configuration before running C/C++ checks:

.. code-block:: bash

   ./build.sh libraries -r --generate
   ./lint_code.sh --cpp-only --path source/libraries/isaacsim/common/string
   ./lint_code.sh --cpp-only --diff-only
   ./lint_code.sh --cpp-only --path source/examples --compile-commands /path/to/example/build

Clang-tidy reads the compiler command and include paths for each source file from a
compilation database. The Release library build writes
``_build/isaacsim-libraries-release/compile_commands.json``. Build examples with Ninja to
export their databases. Visual Studio generators cannot export them. Build first if you
need generated headers.

The check uses the library build selected by ``--config Release`` or ``--config Debug``
and matching example builds under ``_build/examples``. To select other build directories
or database files, pass them to ``--compile-commands``. You can repeat the option.

Some files, such as the Windows-only OpenGL SDL backend, have no entry in the Linux
databases. On Linux, the check uses another source file's compiler command for these
files. See ``BORROWED_COMMANDS`` in ``tools/checks/run_cpp_linting.py``. The check runs
on these files only on Linux.

Use the ``cpp-tests`` profile for C++ tests declared ``REQUIRES_NO_BINDINGS``. The ``standard``
profile builds Python bindings and omits these tests from its compilation database. Build the
selected C or C++ example to generate its own compilation database. For example:

.. code-block:: bash

   ./build.sh libraries -r --generate --profile cpp-tests
   ./lint_code.sh --cpp-only --compile-commands _build/isaacsim-libraries-cpp-tests \
       --path source/libraries/isaacsim/context/usd/tests/cpp
   ./isaacsim-cli.sh build hello_world.cpp
   ./lint_code.sh --cpp-only --compile-commands _build/examples/hello_world.cpp \
       --path source/examples/libraries/isaacsim_common/logging/hello_world/cpp

On Linux, use ``--remap-source COPY=ORIGINAL`` to check the original example files with a
compilation database from a byte-identical copy, such as the one used by the installed-example suite.

Clang-tidy uses ``.clang-tidy`` and treats enabled warnings as failures. Missing compilation
commands fail the check. Changed headers are checked through configured source files that include
them, so a broader scan can be necessary for header-only changes. For explicit header selections,
reported diagnostics and fixes are limited to the selected files. Headers not included by any
configured source file are not independently compiled. CUDA source files are not included.

Use ``--fix`` to apply clang-tidy and Ruff fixes. For JSON reports, ``--python-only`` is necessary.
The reports use ``targets`` and ``summary.total_targets`` for their source entries and count.

.. _isaacsim-libraries-development-libraries-enforcement-model:

Enforcement model
===================

CMake and the test suite enforce rules that affect package identity, binary compatibility,
installation, and repeatable builds. Reviewers check rules for which human judgment is necessary.

.. list-table::
   :header-rows: 1

   * - Contract
     - Enforcement
   * - Module and group names, unique registration, version syntax, and exact group membership
     - Configure time
   * - Required sources, public-header inventory and extensions, Python package shape, and
       documentation entry points
     - Configure time
   * - C, C++, and Python test placement under the matching ``tests/<language>`` directory
     - Configure time
   * - Cross-package native target links and exact shared-version dependencies
     - Configure time
   * - C11/C++17, hidden visibility, group-derived binary versions, and relative loader paths
     - Configure and build time
   * - Forbidden framework source/public dependencies and dynamic Carbonite or Kit libraries
     - Configure time and CTest
   * - Nanobind stable ABI policy and rejection of the alternate binding framework
     - Configure time
   * - Generated export headers remaining outside the source tree
     - Configure-time rejection and build layout
   * - Stable C symbol baseline
     - Opt-in CTest check. Updates must use an explicit target.
   * - Installed C/C++ headers, relocated consumers, Python imports, metadata, and dependency
       closure
     - Install-contract CTest
   * - Separation of Python tests, caches, bytecode, and symlinks from installed packages
     - Source layout, install rules, and install-contract CTest
   * - Wheel identity, exact internal dependencies, import inventory, typing, namespace layout, and
       content exclusions
     - Wheel assembly validation
   * - Artifact identity, SDK installation, and wheel/SDK dependency agreement
     - Packaging, examples, and CLI tool tests

CMake generates package metadata, install components, and installation tests only when registered
modules exactly match ``MODULES`` and every dependency is complete. Set ``ISAACSIM_PACKAGE_GROUP``
or ``ISAACSIM_ENFORCE_COMPLETE_PACKAGES`` to make an incomplete package a configuration error
instead of reporting and skipping it.

Follow :ref:`Python dependency metadata <isaacsim-libraries-development-packaging-dependencies>`
for dependency declarations and validation.

Reviewers check rules that depend on intent. These include dependency order, source file
extensions, documentation, changelog releases, and generated-file cleanliness. Reviewers also
check whether an API should promise a stable C ABI. Add an automated check only when it gives
enough value to justify the maintenance cost.

.. _isaacsim-libraries-release-policy:

.. _isaacsim-libraries-policy-versioning:

Update the shared release version
===================================

``source/libraries/VERSION`` is the only version source for all packages and modules.
``isaacsim_add_group`` verifies the module list, and ``isaacsim_finalize_modules`` generates
release metadata only for complete groups. Every module must have ``CHANGELOG.md``. Every
distribution must have ``docs/index.rst``.

``VERSION`` contains only the package version and a trailing newline:

.. code-block:: text

   7.0.0a2

From the repository root, update the shared version with:

.. code-block:: bash

   ./tools/pixi.sh run --locked -e ci -- python source/libraries/tools/update_version.py <version>

Replace ``<version>`` with ``--check`` to verify the shared version and dependencies between Isaac
Sim Python packages without changing files. On Windows, use ``tools\pixi.bat`` instead of ``./tools/pixi.sh``.

Versions use a limited form of `PEP 440 <https://peps.python.org/pep-0440/>`__ with three release
numbers. Optional suffixes follow these numbers: alpha (``aN``), beta (``bN``), release-candidate
(``rcN``), post-release (``.postN``), development (``.devN``), or local (``+local.parts``). Use
lowercase identifiers and no leading zeros in numeric fields. The first alpha of 7.0.0, for example,
is ``7.0.0a1``. Other valid examples include ``7.0.0.dev0`` and ``7.0.0rc1``.

The build writes this version to package manifests, CMake configuration, and Python distribution
metadata. Native libraries use only the three numeric release fields because platform library
versions cannot represent PEP 440 suffixes. They do not use a separate ``SOVERSION``. A version
change rebuilds and relinks all libraries and consumers because they are released together.

.. _isaacsim-libraries-policy-compatibility:

Review compatibility before releasing
=====================================

The application binary interface (ABI) is the contract that lets already compiled consumers use a
library. Review ABI compatibility manually against the latest published artifact. Check changed
public headers, exported symbols, data layouts, calling conventions, and public dependency types.
The build can verify declared C symbol lists, but it cannot determine C++ binary compatibility.

Library versions follow the Isaac Sim release train. Individual libraries do not use independent
semantic versions. A minor Isaac Sim release can break the API or ABI of a module, while patch
releases should remain compatible.

Modules in one package always ship together. Dependencies between packages must use the exact full
version from ``source/libraries/VERSION``, including any PEP 440 suffix. The build records and
checks that version in native and Python package metadata. CMake's numeric package lookup accepts
a final release when its major and minor versions match the request and it is not older than the
requested version.
Versions with PEP 440 suffixes must use unversioned discovery, such as
``find_package(isaacsim_common CONFIG REQUIRED)``.
The full version is available as ``isaacsim_common_VERSION``.

.. _isaacsim-libraries-policy-documentation:

Include the documentation in the package
========================================

Module-level ``docs/`` directories are next to the API they describe and are optional. If a module
has a ``docs/`` directory, ``docs/index.rst`` must be available for module registration.
Registration installs the documentation automatically. A separate documentation call in module
``CMakeLists.txt`` files is not necessary. The ``<group>-documentation`` component uses:

.. code-block:: text

   share/isaacsim/packages/<group>/
   ├── VERSION
   ├── package.json                           # Identity, components, modules, and dependencies.
   ├── index.rst                              # Required package documentation entry point.
   ├── ...                                    # Other optional group documentation files and assets.
   └── modules/<module-name>/
       ├── CHANGELOG.md                       # Always present.
       └── ...                                # Optional module documentation.

Follow :ref:`isaacsim-libraries-documentation-authoring` for content placement,
minimal READMEs, and API reference pages. Public API contracts remain in source headers, Python
facades, and binding docstrings. CMake installs the authored reStructuredText files. The
documentation build assembles and renders the site.

.. _isaacsim-libraries-policy-changelog:

Record changes that users can observe
=====================================

During alpha, compare the current code with the last published release of the same product line.
Describe what users gain, what changes for them, and what they must do to upgrade. Skip routine
build fixes, internal cleanup, and test-only changes.

For external pull requests, update only the affected module changelogs under ``source/libraries``.
Include any shared upgrade instructions in the pull request so maintainers can add them to the
repository changelog.

Maintainers choose the changelog by scope.

- **Library module** — Document API changes, defaults, fixes, and replacements in the module's
  ``CHANGELOG.md``. If several modules change, describe the effect on each module's users.
- **Examples** — Use ``source/examples/libraries/CHANGELOG.md`` for library examples and
  ``source/examples/series/CHANGELOG.md`` for series.
- **Repository root** — Reserve ``CHANGELOG.md`` for repository-wide changes, such as build locations,
  CLI and manifest changes, and migrations across packages. Give the upgrade steps once and link
  to module details when needed. Do not repeat the feature lists from other changelogs.

For demos, applications, and benchmarks without a changelog, update their own documentation.
Use the root changelog only if the change also affects the repository as a whole.

Update only ``Unreleased`` during development. Describe a new module under ``Added`` after checking
whether it replaces a previously released module. Combine related edits into one entry. For example,
if a new command changes names before release, list only its final name under ``Added``. If the
previous release already had the command, give both names and explain how to migrate. If a change
was fully reverted before release, remove its entry. Use ``Fixed`` only for problems users could
encounter in a published release.

Use the Keep a Changelog format. Keep ``## [Unreleased]`` at the top, even when it is empty.
Add only populated ``Added``, ``Changed``, ``Deprecated``, ``Removed``, ``Fixed``, or ``Security``
sections. Omit implementation details and issue numbers. At release, move module entries into a
dated version section that matches ``source/libraries/VERSION``. Skip unchanged modules.

Check each entry against the released and current code, including previous names and locations.
Automated version checks do not validate changelog content.

.. code-block:: markdown

   # Changelog

   ## [Unreleased]

   ### Added
   - `isaacsim.common.logging`: add the new public capability.

   ## [X.Y.Z] - YYYY-MM-DD

   ### Added
   - `isaacsim.common.logging`: add the initial logging APIs.

.. _isaacsim-libraries-policy-symbol-baseline:

Maintain an opt-in C symbol baseline
====================================

A symbol baseline is opt-in. Supply ``PUBLIC_C_SYMBOLS_FILE`` only after committing to maintain a
stable C ABI. The check compares the baseline with the exact exported set under the module's derived
C prefix, such as ``isaacsimCommonLogging``. This check finds removed, renamed, missing, and
accidentally added exports. It does not validate function signatures.

Run ``cmake --build <build> --target check-abi`` for a read-only check. After you approve an
intentional C ABI addition or removal, run the module-specific
``update-abi-baseline-<module-target>`` target. The aggregate ``update-abi-baselines`` target
updates every registered baseline. Use it carefully. Normal builds and tests never rewrite a
baseline.
