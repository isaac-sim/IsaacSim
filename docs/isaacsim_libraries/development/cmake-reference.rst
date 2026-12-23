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

.. _isaacsim-libraries-development-cmake:

=================
CMake reference
=================

Use this reference to register a distribution, expose its APIs, and select what gets installed. For
a complete module-creation workflow, start with :ref:`isaacsim-libraries-development-add-a-module`.

Include ``IsaacSimModule.cmake`` once. Register distribution groups in dependency order. Add each
module directory explicitly. After the last group, call ``isaacsim_finalize_modules()``. See
``source/libraries/CMakeLists.txt`` for a working example.

In this API, *group* means an independently shippable distribution package, not another packaging
layer. Helper and component names use this term throughout the build API. The terms *host adapter*
and *compatibility wrapper* follow the definitions in the :ref:`library development guide
<isaacsim-libraries-development-libraries-terminology>`.

The helpers find their scripts and templates relative to ``IsaacSimModule.cmake``, so another source
tree can use them without a copy of the ``cmake/`` directory. The consuming project still defines
library and version paths, output directories, feature options, and dependencies.

These helpers do not download dependencies or select build tools. In this repository, ``build.sh``
and ``build.bat`` prepare the locked dependencies and run the pinned Python and CMake versions.
Profiles without Python APIs still use the pinned Python interpreter to coordinate the build and
stage schema wheels.

.. _isaacsim-libraries-development-cmake-package-registration:

Package registration
======================

.. code-block:: cmake

   isaacsim_add_group(
       NAME isaacsim_common
       MODULES
           isaacsim.common.array
           isaacsim.common.logging
   )

- ``NAME`` is the independently installable distribution name.
- ``MODULE_PREFIX`` supplies the dotted logical namespace. It is required for flat roots and roots
  outside the ``isaacsim/`` namespace. Under ``isaacsim/``, it is optional and must equal the
  prefix derived from the path.
- ``MODULES`` is its exact module inventory. Missing or undeclared modules prevent packaging.

``isaacsim_add_group_dependency`` declares a dependency on another Isaac Sim distribution that
you registered before this call. It has no version argument because all ``source/libraries``
packages use the version in ``source/libraries/VERSION``. Registration rejects duplicate,
self-referencing, unknown, and mismatched dependencies. Generated package configuration also
compares the full installed version, including PEP 440 suffixes that CMake cannot express in a
version argument.

Call ``isaacsim_finalize_modules()`` exactly once after the last group. It verifies module lists
and generates native manifests, install components, CMake exports, and installation tests. Every
group root must have ``pyproject.toml`` and ``docs/index.rst``, even if it contains only native
code. ``pyproject.toml`` owns Python metadata and dependencies.

For Python wheel dependencies, follow
:ref:`isaacsim-libraries-development-packaging-dependencies`.

You can register a group from a flat directory or a namespace directory below
``ISAACSIM_LIBRARIES_DIR``. Namespace roots start with ``isaacsim`` and are two to four directories
deep: ``isaacsim/<distribution>``, ``isaacsim/<distribution>/<capability>``, or
``isaacsim/<distribution>/<namespace>/<capability>``. These components, joined with underscores,
must equal ``NAME``. The dotted path is its module prefix. For example, ``isaacsim/sensors/physics``
registers ``isaacsim_sensors_physics`` with the prefix ``isaacsim.sensors.physics``. Deeper roots
are rejected.

The parent of a four-directory root must be a plain directory without ``pyproject.toml``, so it
cannot be another group root. Sibling roots share it as an implicit Python namespace. For example,
``isaacsim/rendering/lite/gl`` registers ``isaacsim_rendering_lite_gl``, and no wheel owns
``isaacsim.rendering.lite``. Wheel discovery ignores a ``pyproject.toml`` directly inside a
three-directory root, such as one in a build directory. Any other ``pyproject.toml`` two to four
directories below ``ISAACSIM_LIBRARIES_DIR`` is treated as a distribution root, so a vendored Python
project must not put its ``pyproject.toml`` there.

A flat root is a single directory. It must itself equal ``NAME`` and explicitly declare
``MODULE_PREFIX``. For example, ``isaacsim/common`` registers ``isaacsim_common`` with the derived
``isaacsim.common`` prefix, while the flat root ``isaacsim_deprecated`` registers ``isaacsim_deprecated`` with
``MODULE_PREFIX isaacsim.deprecated``. Declared modules can be below the resulting dotted
namespace. A module at the distribution root uses the prefix itself as its name. For example,
``isaacsim_viewports`` registers the ``isaacsim.viewports`` facade at its root and
``isaacsim.viewports.adapters`` below it. The root project explicitly adds the distribution
directory, or a parent distribution adds a nested root, as ``isaacsim/rendering`` adds
``lite/gl``.

Schema distributions that intentionally mirror an external namespace can pass ``MODULE_PREFIX``
explicitly. The group must still be exactly two source directories below ``ISAACSIM_LIBRARIES_DIR``,
and the declared modules must be below that prefix. For example, ``isaacsim_usd_schemas/robot``
registers distribution ``isaacsim_robot_schema`` with ``MODULE_PREFIX usd.schema``. The distribution
name in ``pyproject.toml`` remains authoritative. The override does not infer package identity
from the source directory.

.. _isaacsim-libraries-cmake-cross-distribution-dependencies:

Link distributions
------------------

Cross-group target links must have a matching group dependency. For example:

.. code-block:: cmake

   isaacsim_add_group(
       NAME isaacsim_feature
       MODULES isaacsim.feature.runtime
   )

   isaacsim_add_group_dependency(
       GROUP isaacsim_feature
       DEPENDS_ON isaacsim_common
   )

   isaacsim_add_module(
       NAME isaacsim.feature.runtime
       # Other required arguments omitted.
       PRIVATE_DEPENDENCIES isaacsim::common-logging
   )

The generated ``isaacsim_featureConfig.cmake`` calls ``find_dependency(isaacsim_common CONFIG)`` and
rejects a dependency whose full package version differs from the repository-wide version. If the
linked module is an implementation detail, use a private target dependency. Use a public target
dependency only if it is necessary for installed headers. Do not also list an Isaac Sim distribution
in ``PACKAGE_DEPENDENCIES``.

.. _isaacsim-libraries-development-cmake-python-wheel-inputs:

Python wheel inputs
=====================

The ``<group>-python`` component must contain the complete Python package, bindings, necessary
same-package native libraries, typing information, resources, and package manifest. See
:ref:`isaacsim-libraries-development-packaging-python-wheels` for assembly and validation, and
:ref:`isaacsim-libraries-development-packaging-dependencies` for dependency metadata.



.. _isaacsim-libraries-development-cmake-native-modules:

Native modules
================

Compiled modules use portable C11 for ``.c`` and C++17 for ``.cpp``. Use ``.h`` for C interfaces,
``.hpp`` for C++ interfaces, and ``.tpp`` for included template implementations. Public C headers
must also be safe to include from C++17. The top-level project disables compiler-specific language
extensions. The install contract compiles installed C and C++ headers with their corresponding
compilers.

.. code-block:: cmake

   isaacsim_add_module(
       NAME isaacsim.common.logging
       SOURCES src/Logging.cpp
       EXPORT_HEADER isaacsim/common/logging/Export.h
       EXPORT_MACRO ISAACSIM_COMMON_LOGGING_API
       PUBLIC_C_HEADERS isaacsim/common/logging/Logging.h
       PUBLIC_CPP_HEADERS isaacsim/common/logging/Logging.hpp
       PUBLIC_DEPENDENCIES dependency::public
       PRIVATE_DEPENDENCIES dependency::implementation
       PACKAGE_DEPENDENCIES DependencyPackage
       PUBLIC_C_SYMBOLS_FILE abi/c-api.symbols
   )

``NAME``, ``SOURCES``, ``EXPORT_HEADER``, and ``EXPORT_MACRO`` are required. Declare every installed
header in exactly one of ``PUBLIC_C_HEADERS`` or ``PUBLIC_CPP_HEADERS``. ``PUBLIC_C_SYMBOLS_FILE``
is optional and commits the module to that exact C ABI. ABI compatibility remains a manual review
responsibility, especially for C++ APIs. Dependencies are targets. ``PACKAGE_DEPENDENCIES`` names
external packages necessary for installed consumers.

Public headers containing unavoidable inline or template implementation machinery belong under the
namespace-aligned ``include/.../details/`` path and remain part of the declared header inventory.
Private headers and implementations in a module's ``details`` namespace belong under
``src/details/``.

Public and package dependencies must not expose Carbonite types or headers. A Carbonite target is
accepted in ``PRIVATE_DEPENDENCIES`` only when it is a CMake static-library target, and public
headers are checked for Carbonite includes.

The ``isaacsim.common.logging`` infrastructure module calls ``find_package(Carbonite REQUIRED
MODULE)`` and privately links ``carb::static``. Feature modules for which logging is necessary link
``isaacsim::common-logging``. They do not find or link Carbonite themselves. This keeps the static
Carbonite implementation in one shared library and lets a host adapter attach that instance to an
application-owned logging interface.

Discovery remains demand-driven for other legitimate infrastructure consumers: the SDK is not
necessary for projects without a static Carbonite consumer. For ``FindCarbonite.cmake``,
exactly one populated platform directory and both Debug and Release archives must be available.
This prevents an ambiguous cross-platform glob.

Use ``isaacsim_add_header_module()`` for a native module without a binary:

.. code-block:: cmake

   isaacsim_add_header_module(
       NAME isaacsim.example.header_api
       PUBLIC_CPP_HEADERS isaacsim/example/header_api/HeaderApi.hpp
       PUBLIC_DEPENDENCIES dependency::public
       PACKAGE_DEPENDENCIES DependencyPackage
   )

It accepts ``NAME``, ``PUBLIC_C_HEADERS``, ``PUBLIC_CPP_HEADERS``, ``PUBLIC_DEPENDENCIES``, and
``PACKAGE_DEPENDENCIES``. At least one public header is necessary. After a compiled or header-only
native module, you can call ``isaacsim_add_nanobind()``.

.. _isaacsim-libraries-development-cmake-python-modules-and-bindings:

Python modules and bindings
=============================

.. code-block:: cmake

   isaacsim_add_python_module(NAME isaacsim.example.utilities)

This is enough to register a pure Python module. Its ``python/`` directory must contain
``__init__.py``, ``impl/__init__.py``, and ``py.typed``. Define ``__all__`` in the implementation
initializer. The public initializer contains only ``from .impl import *`` and ``from .impl import
__all__ as __all__``.

Modules that load exports on demand may instead forward ``__all__``, ``__dir__``, and
``__getattr__``, in that order, using ``from .impl import <name> as <name>`` for each. Their
implementation owns export lookup and caching. To make lazy exports visible to type checkers, add a
matching ``__init__.pyi`` or use the typed facade below. Development staging and installed packages
include authored stubs.

.. code-block:: python

   from typing import TYPE_CHECKING

   from .impl import __all__ as __all__
   from .impl import __dir__ as __dir__
   from .impl import __getattr__ as __getattr__

   if TYPE_CHECKING:
       from .impl.api import *

For development, the build copies the public initializer and typing marker and links ``impl/`` to
the source directory. Platforms without directory symlinks use a tracked copy instead. Installed
packages always contain regular files. Keep tests outside the package under ``tests/python/``.

Use ``PRESERVE_PACKAGE_LAYOUT`` only when a migration must keep an existing leaf package unchanged.
With this option, ``__init__.py`` and ``py.typed`` must be available to the helper. It stages the
entire ``python/`` directory. ``impl/`` is not necessary. New modules use the standard layout.

Pass ``REQUIRES_BINDINGS`` when importing a pure Python module immediately imports a native binding.
Every Python-enabled profile still installs the module. Installation tests without bindings skip the
import. Use this option only for import-time requirements. The option is not necessary for optional
or function-local binding use.

Use ``isaacsim_add_compat_python_module`` when a compatibility distribution must own a legacy import
outside its logical source namespace:

.. code-block:: cmake

   isaacsim_add_compat_python_module(
       NAME isaacsim.deprecated.core.experimental.objects
       IMPORT_NAME isaacsim.core.experimental.objects
       REQUIRES_BINDINGS
   )

``NAME`` remains subject to the physical identity rule and determines targets, output directories,
tests, changelogs, and distribution membership. ``IMPORT_NAME`` must be a valid ``isaacsim.*``
module name and determines the Python stage, install destination, and package-manifest import. Each
import name can have only one registered provider. ``REQUIRES_BINDINGS`` has the same
install-contract meaning as on ``isaacsim_add_python_module``.

Codeless USD schema packages use the source import layout directly and declare each import root and
schema input:

.. code-block:: cmake

   isaacsim_add_usd_schema_module(
       NAME usd.schema.isaac
       PYTHON_IMPORTS
           usd.schema.isaac
       SCHEMAS
           usd/schema/isaac/robot_schema/RobotSchema.usda
       PUBLIC_CPP_HEADERS
           isaacsim/robot/schema/robot_schema.hpp
   )

Every import root contains ``__init__.py`` and ``py.typed``. The helper copies maintained package
sources into the build tree. It excludes any source-tree ``generatedSchema.usda``. It runs the
OpenUSD generator in the build tree and installs only clean generated packages.

The default ``usd2608`` component uses the standalone dependency under
``ISAACSIM_TARGET_DEPS_DIR/openusd``. The generator verifies the runtime version before producing
resources. A maintained ``plugInfo.json`` beside each input schema seeds generation so intentional
resource-path settings survive regeneration. Tests use the standalone component and the same
``isaacsim_add_python_tests`` helper as other Python modules.

``OUTPUT_RESOURCE_DIRECTORIES`` and ``OUTPUT_STAGE_TARGET`` name caller variables that receive
the generated schema directories (in ``SCHEMAS`` order) and their staging target for the native
USD variant. Consumers can use these outputs without reconstructing build paths or target names.

``NATIVE_RESOURCES`` also generates schemas in native-only builds and installs plugin resources
under ``share/isaacsim/schemas/<group>``. Native builds use the locked ``schema-build`` Pixi
environment for generation. ``PLUGIN_DEPENDENCIES`` lists codeless plugin directories to package
under the primary import's ``dependencies`` directory. Each directory must contain
``plugInfo.json`` and ``generatedSchema.usda``; runtime binaries are not copied.
The generator also uses these dependencies to resolve inherited schema types,
restoring their source inheritance from the manifests in memory.

.. code-block:: cmake

   isaacsim_add_nanobind(
       MODULE isaacsim.common.logging
       SOURCES bindings/python/Bindings.cpp
       DEPENDENCIES binding_support_target
       STUB_PRELOADS dependency.module
   )

Register the compiled or header-only module first. ``SOURCES`` lists one or more binding source
files. ``DEPENDENCIES`` adds targets used only by the binding. ``STUB_PRELOADS`` lists
nanobind modules to import before generating stubs so cross-module C++ types keep their Python
names.

Bindings always use the stable CPython ABI. Generated ``_bindings.pyi`` files remain in the build
tree and are installed beside the binary.

Register each module at or below its distribution root. For example, register
``isaacsim.common.logging`` from ``<ISAACSIM_LIBRARIES_DIR>/isaacsim/common/logging``.
For a flat distribution, the helpers use ``MODULE_PREFIX`` in place of the root directory
name when they derive the module name.

You can register both a parent and its children. Staging the parent preserves the registered
child packages. A parent Python package that contains registered Python packages must come
from a Python or compatibility Python module in the same distribution as all its children.
It cannot use ``PRESERVE_PACKAGE_LAYOUT``. None of the parent's modules, subpackages,
``bindings``, or ``plugins`` can share a child's name. Configuration fails if the parent
violates any of these rules.

Unregistered intermediate directories are namespaces only. Compatibility modules can install at a
different declared Python import without changing their logical identity. The ``docs`` directory
directly below a distribution is reserved for package documentation.

.. _isaacsim-libraries-development-cmake-runtime-payloads:

Runtime payloads
==================

``isaacsim_install_runtime_dependencies(MODULE <name> TARGETS ... [DESTINATION ...] [NATIVE_ONLY] [NATIVE_OWNER <distribution>])``
installs libraries necessary for the standalone native package and stages them with bindings. On
platforms with SONAMEs, it installs both the target file and the name used by the runtime loader.
``DESTINATION`` places libraries below the installed library directory and mirrors that path under
``isaacsim/lib`` in Python packages. Pass only runtime-loadable library targets. Use ``NATIVE_ONLY``
to keep a dependency out of Python packages.

``isaacsim_add_shared_runtime_import(<target> LIBRARY <path> [WINDOWS_NAMES ...])`` declares a
shared imported target for a library that a find module exposes only as a link library, such as
the ``UNKNOWN`` targets of FindPNG and FindZLIB, so that you can pass it to
``isaacsim_install_runtime_dependencies``. On Linux, the target names the resolved file, and its
SONAME is the file name up to the major version. On Windows, ``LIBRARY`` is the import library and
the DLL is the first of ``WINDOWS_NAMES`` in ``${ISAACSIM_PUBLIC_DEPS_NATIVE_ROOT}/bin``;
configuration fails when none of them is there.

``isaacsim_add_runtime_directory(MODULE <name> SOURCE ... DESTINATION ... [NATIVE_ONLY]
[NATIVE_OWNER <distribution>] [WINDOWS_BESIDE_MODULE] [DEPENDS ...])`` registers
non-library data such as schema registries. ``SOURCE`` can be absolute or module-relative.
``DESTINATION`` is relative to the installed library directory and must not contain ``..``.

``WINDOWS_BESIDE_MODULE`` marks a payload the module resolves from its own directory. On Windows it
installs below the binary directory the module's DLL occupies, at the same relative destination.
On Windows, Python packages place the payload beside each importing binding. Files placed under
``resources/`` have no effect until one of these helpers or a test helper explicitly references
them. ``NATIVE_ONLY`` prevents the directory from also being copied into Python packages that use
the module. For generated directories, ``DEPENDS``
lists generation targets and output files. These dependencies order both native and Python staging.

Both helpers accept ``NATIVE_OWNER <distribution>`` when an exact native distribution dependency owns
the installed payload. The owner must be declared with ``isaacsim_add_group_dependency``. Build and
test staging remains intact, but the consumer omits those files from its native archives. Python
packaging is unchanged: with ``NATIVE_ONLY`` the consumer's Python package omits the payload, and
without it the consumer's Python package still carries its own copy. Without ``NATIVE_ONLY``, the
consumer's CMake package still exports the library at the installed path, which the owner supplies
only when both are installed in the same prefix under the same file name.

For OVStage, ``isaacsim_usd`` owns the loader, implementation, plugins, and schemas. Rendering and
the current OVPhysX SDK share that installation. Older OVPhysX SDKs with a bundled OVStage keep
their isolated runtime layout.

``isaacsim_add_notice(GROUP <group> FILE <path> [NAME <name>] [RUNTIME] [DEVELOPMENT] [PYTHON])``
declares a third-party notice for code a group redistributes. ``RUNTIME``, ``DEVELOPMENT`` and
``PYTHON`` select the native runtime, native development, and Python packages that carry it.
Finalization installs it as ``share/licenses/<group>/<name>``, and the install contract fails when
a declared notice is missing. See :ref:`isaacsim-libraries-development-packaging-dependency-notices`.

``isaacsim_add_bundled_headers(MODULE <name> DIRECTORY <dir> REQUIRED_HEADER <file> LICENSE <path>
[LICENSE_NAME <name>])`` gives a module's consumers one third-party header directory from the
Pixi-locked public dependency include tree, such as ``fmt`` or ``dlpack``. It exposes only that
directory, installs it with the development component, and declares its notice. Use it when the
module's public headers include those headers.

``isaacsim_add_bundled_schema_directories(<module> [OVSTAGE_SCHEMAS])`` registers the PhysX,
Newton, OVRTX, physics-sensor, and sensor-publication schemas as runtime directories beside a
module whose USD runtime loads them. ``OVSTAGE_SCHEMAS`` adds the schemas only OVStage's internal
USD needs.

``isaacsim_import_openusd()`` imports the pinned OpenUSD, oneTBB, and MaterialX runtimes as
imported targets and sets ``PXR_INCLUDE_DIRS`` and ``ISAACSIM_OPENUSD_RUNTIME_TARGETS`` in the
caller's scope. ``isaacsim_add_bundled_omniclient_notices(GROUP <group> PLUGINS <dir>)`` declares
the notices of the OmniClient library that an OVStage plugin directory bundles.

Libraries registered through ``isaacsim_install_runtime_dependencies`` also become imported targets
in the installed CMake package, so a consumer can find them through ``$<TARGET_RUNTIME_DLLS>`` or
``$<TARGET_FILE_DIR>`` without explicit library names. Only their locations are exported, because
these libraries are loaded rather than linked.

.. _isaacsim-libraries-development-cmake-native-dependency-notices:

Native dependency notices
---------------------------

Declare each notice with ``isaacsim_add_notice`` beside the runtime payload it covers. Follow
:ref:`isaacsim-libraries-development-packaging-dependency-notices` for which packages need it.

.. _isaacsim-libraries-development-cmake-tests:

Tests
=====

``isaacsim_add_c_tests(MODULE <name> SOURCES ... DEPENDENCIES ... RESOURCE_DIR ... LABELS ...)``
creates one C API doctest executable from ``.cpp`` sources authored under ``tests/c``. The suite
includes the public C headers and exercises the C ABI, but is compiled as C++ for doctest. CTest
registers one test for the executable. The install contract also compiles and links a C consumer.

``isaacsim_add_cpp_tests(MODULE <name> SOURCES ... DEPENDENCIES ... RESOURCE_DIR ... LABELS ...)``
creates one doctest executable. ``REQUIRES_NO_BINDINGS`` limits a test to configurations with
nanobind disabled, including the ``cpp-tests`` and ``python-modules`` profiles.

``isaacsim_add_python_tests(MODULE <name> [REQUIRES_BINDINGS] RESOURCE_DIR ... TIMEOUT <seconds> WORKERS <n> LABELS ...
TEST_SUPPORT <module>... TEST_DEPENDENCIES <target>... ISOLATED_FILES test_<name>.py...)`` runs the editable
build-tree view of ``tests/python/`` against the staged package. ``REQUIRES_BINDINGS`` omits it when nanobind is
disabled and stages the module's compiled bindings when it has them. ``TIMEOUT`` sets a positive
per-test CTest timeout. ``ISOLATED_FILES`` names files in ``tests/python`` that run in their own
process, as ``tests-python-<module>-<name>``, with the
suite's environment, coverage, timeout, and labels plus ``<name>``, and without ``WORKERS``. The
suite skips them. Use it when a native backend's lifetime must not share a process with the rest of
the suite. These tests run serially on platforms where concurrent test processes are not validated;
add a ``RESOURCE_LOCK`` to the named tests for a backend that other suites also use. ``WORKERS``
runs the suite across that many ``pytest-xdist`` worker processes (see
:ref:`isaacsim-libraries-development-testing`). ``TEST_SUPPORT`` stages fixtures from named
modules and adds their ``tests/python`` directories to the isolated test ``PYTHONPATH``. The suite's
own tests take precedence, followed by the support modules in declaration order and then runtime and test
dependencies. This shares module-owned test helpers without installing them or moving them into the
generic ``testing/`` infrastructure. ``TEST_DEPENDENCIES`` names build targets required to stage
this suite. Use it for other modules the suite imports or for test fixtures that have their own
build targets. These dependencies are scoped to the test staging target.

The native test helpers add the shared doctest entry point from ``testing/cpp/DoctestMain.cpp``.
Module source lists must contain only module-owned test sources and must not list ``Main.cpp``.

Every test that these helpers register carries the ``unit`` label, its language label (``c``,
``cpp``, or ``python``), and the module name. ``LABELS`` adds labels to those; do not repeat
``unit``.

Each resource directory must contain a ``TEST_RESOURCES.md`` marker. The marker documents why the
test depends on data outside its source files.

Native test helpers accept only ``.cpp`` files from the matching ``tests/c`` or ``tests/cpp``
directory. Python test registration always uses ``tests/python``. Do not put tests under the
importable ``python/`` directory.

``isaacsim_add_exported_symbol_test(NAME <test> BINARY <path> SYMBOLS_FILE <file> SYMBOL_PREFIX
<prefix> [LABELS ...])`` registers a test that fails unless ``BINARY``, a path or generator
expression, exports exactly the ``SYMBOL_PREFIX`` functions listed in ``SYMBOLS_FILE``. Modules with
a ``PUBLIC_C_SYMBOLS_FILE`` get this test automatically.

.. _isaacsim-libraries-development-cmake-lower-level:

Lower-level helpers
===================

Most modules need only the helpers above. These helpers support modules that build an extra target
or test executable by hand, or that read another module's staged output.

``isaacsim_get_module_names(<module> <target> <alias> <path> <output_dir>)`` returns the generated
names for a module: see :ref:`isaacsim-libraries-development-cmake-generated-names`.
``isaacsim_get_group_component(<group> <kind> <output>)`` returns the install component of a
distribution, where ``<kind>`` is ``runtime``, ``development``, ``python``, or ``documentation``.

``isaacsim_get_python_stage_dir(<output>)`` returns the staged Python package root, which has a
``$<CONFIG>`` suffix under multi-config generators. ``isaacsim_get_python_stage_target(<module>
<target> <stamp>)`` returns the target that stages a registered Python module and the stamp file
that build steps reading the staged package depend on.

``isaacsim_apply_build_options(<target>)`` applies the module warning and MSVC options.
``isaacsim_configure_nanobind_target(<target>)`` applies those options to a
``nanobind_add_module()`` target, with the MSVC Debug workaround for it and its nanobind runtime
libraries.

``isaacsim_stage_windows_test_runtime(<test_target> <module_target> [<dependency>...])`` copies a
test executable's module runtime closure beside it on Windows, and
``isaacsim_configure_windows_test_environment(<test_target> <module_output_dir>)`` adds the staged
runtime directories to the test's ``PATH``. Both do nothing on other platforms.

``isaacsim_collect_imported_runtime_targets(<output> <target>...)`` returns the imported shared
libraries in the link closure of the given targets. Whatever the conditions evaluate to, it follows
the values of ``BUILD_INTERFACE``, ``BUILD_LOCAL_INTERFACE``, ``LINK_ONLY``,
``TARGET_NAME_IF_EXISTS``, and conditional expressions, both results of ``IF``, and the libraries of
``LINK_LIBRARY`` and ``LINK_GROUP``, and it skips ``INSTALL_INTERFACE`` and ``COMPILE_ONLY``.
Expressions concatenated in one item are expanded separately. An item that joins an expression to
plain text, leaves one unclosed, or uses any other expression stops the configuration, as the
libraries it links cannot be listed.

``isaacsim_add_instrumentation(MODULE <name> RUNTIME_OWNER <distribution>)`` links a module to the
profiling region macros. The owner distribution installs the native profiling runtime once.
``isaacsim_find_ovsensors(<group>)`` finds the ovsensors package for a sensors distribution and
skips the calling directory when the package is incomplete. It sets ``ISAACSIM_OVSENSORS_PACKAGE_DIR``
to the package root, whose ``bin/`` holds the ovsensors runtime.
``isaacsim_ovsensors_test_runtime_path(<test>)`` puts that runtime on the test's ``PATH`` on Windows.
``isaacsim_load_system_requirements(<file>)`` reads the shared language and build-tool version
contract.

.. _isaacsim-libraries-development-cmake-generated-names:

Generated names
=================

For ``isaacsim.common.logging``, the helpers derive:

.. list-table::
   :header-rows: 1

   * - Use
     - Name
   * - Build target
     - ``isaacsim-common-logging``
   * - Exported target
     - ``isaacsim::common-logging``
   * - Python import
     - ``isaacsim.common.logging``
   * - Output directory
     - ``modules/isaacsim.common.logging``
   * - C ABI prefix
     - ``isaacsimCommonLogging``

The derivation accepts any number of lowercase module segments below an ``isaacsim/<distribution>``
root. Logical names are explicit and must match their source paths. Only
``isaacsim_add_compat_python_module`` can give a pure-Python module a distinct installed import
identity.

.. _isaacsim-libraries-development-cmake-files:

Find a helper implementation
==============================

Paths in this section are relative to ``source/libraries/cmake``.

.. list-table::
   :header-rows: 1

   * - File
     - Responsibility
   * - ``IsaacSimModule.cmake``
     - Public include point.
   * - ``IsaacSimModuleCore.cmake``
     - Native targets, public headers, runtime payloads, naming, and boundary checks.
   * - ``IsaacSimPackage.cmake``
     - Distribution registration, shared version metadata, install components, and finalization.
   * - ``IsaacSimPackagingFilters.cmake``
     - Shared exclusions for generated caches and Python bytecode in package payloads.
   * - ``IsaacSimPython.cmake``
     - Pure-Python package staging and installation.
   * - ``IsaacSimUsdSchema.cmake``
     - Codeless USD schema generation, Python staging, and SDK header installation.
   * - ``IsaacSimNanobind.cmake``
     - Nanobind targets, generated stubs, loader paths, and native runtime closure.
   * - ``IsaacSimTesting.cmake``
     - C, C++, Python, ABI, documentation snippet, context contract, and relocated install tests.
   * - ``IsaacSimInstrumentation.cmake``
     - Link a module to the profiling region macros and install the profiling runtime once.
   * - ``IsaacSimOvsensors.cmake``
     - Find the ovsensors package for the sensors distributions, or skip them when it is incomplete.
   * - ``IsaacSimDocumentationCatalog.cmake``
     - Generate the public distribution, module, header, and Python API inventory.
   * - ``IsaacSimMaintenance.cmake``
     - Generate the build inventory used to inspect library dependencies and module ownership.
   * - ``IsaacSimSystemRequirements.cmake``
     - Load and validate the shared language and build-tool version contract.
   * - ``FindCarbonite.cmake``
     - Finds the pinned static Carbonite archive when a consuming module requests it.
   * - ``CheckExportedSymbols.cmake``
     - Compare or explicitly update an opt-in stable C symbol baseline.
   * - ``initialize_nanobind_runtime.py``
     - Initialize binding-local Windows runtime search paths in installed packages.
   * - ``run_nanobind_stubgen.py``
     - Run nanobind stub generation with Windows runtime directories and isolated output handles.
   * - ``StageEditableDirectory.cmake``
     - Symlink editable Python directories with a copy fallback.
   * - ``CleanPythonPackage.cmake``
     - Clear a staged Python package while keeping the directories of its registered child packages.
   * - ``CopyRuntimeDirectory.cmake``
     - Copy runtime payloads or schema Python packages while excluding transient Python cache files and,
       on request, generated schemas.
   * - ``IsaacSimOpenUsd.cmake``
     - Import the pinned OpenUSD, oneTBB, and MaterialX native runtime targets.
   * - ``run_usd_gen_schema.py``
     - Run OpenUSD schema generation with isolated module dependencies.
   * - ``RunInstallContractTest.cmake``
     - Install a package closure and exercise downstream native and Python consumers.
   * - ``InstallContractAudit.cmake``
     - Fail an install contract whose binary audit misses one of the group's own binaries.
   * - ``tests/PackageDependencies.cmake``
     - Exercise valid and adversarial exact package dependency declarations and nested distribution
       root validation.
   * - ``tests/PythonImports.cmake``
     - Exercise compatibility import registration, ownership validation, and parent and child
       package staging.
   * - ``tests/Testing.cmake``
     - Exercise module name and path validation, native test-helper source validation, imported runtime
       closure, ``pytest-xdist`` worker selection, documentation snippet locks and timeouts, and OpenGL
       test scheduling.
   * - ``tests/CopyRuntimeDirectory.cmake``
     - Verify runtime staging keeps payloads, excludes Python caches, and relocates linked dependencies.
   * - ``tests/Nanobind.cmake``
     - Verify binding helper configuration contracts and runtime ownership filtering.
   * - ``tests/NativeRuntimeOwnership.cmake``
     - Verify that only the declared owner installs a shared native runtime and its data.
   * - ``tests/Notices.cmake``
     - Verify third-party notice declarations, installation, and OmniClient notice bundling.
   * - ``tests/OpenUsdRelocation.cmake``
     - Verify that OpenUSD dependency links resolve at install time and cannot leave their root, and
       that an imported library's SONAME comes from the library itself.
   * - ``tests/ApplicationClient.cmake``
     - Verify application client staging, installation, and npm dependency preparation.
   * - ``tests/ModuleHelpers.cmake``
     - Verify module helper argument validation; the bundled-header, bundled-schema, and Python
       stage-target contracts; native test ``RESOURCE_DIR`` timing; and exported-symbol test labels.
   * - ``tests/InstallContractAudit.cmake``
     - Exercise the install audit coverage check with missed C++ and Python binaries and invalid arguments.
   * - ``tests/LinkClosure.cmake``
     - Verify the documentation catalog and imported runtime closures follow every link item a target can
       link, and that link items whose libraries cannot be listed stop the configuration.
   * - ``tests/TestUtilities.cmake``
     - Shared assertions for the helper tests, such as expecting a failure with a given diagnostic.
   * - ``IsaacSimPackageConfig.cmake.in``
     - Installed package discovery template.
   * - ``IsaacSimPackageConfigVersion.cmake.in``
     - Installed package version-policy template.
   * - ``IsaacSimPackageManifest.json.in``
     - Installed package identity and component manifest template.

Names beginning with ``_isaacsim_`` are private. Module ``CMakeLists.txt`` files should use only the
public functions on this page and standard target-based CMake commands. Public helpers reject unknown
arguments, so misspelled keywords fail during configuration.
