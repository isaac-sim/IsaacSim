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

.. _isaacsim-libraries-development-add-a-module:

======================
Add a library module
======================

Select the distribution that owns the API, register the module, and validate its public interfaces
and installed package. See :ref:`isaacsim-libraries-development-library-layout` for the source layout.

.. _isaacsim-libraries-development-libraries-add-a-module:

Add a module
==============

1. Select an existing distribution that owns the capability. If none fits, follow
   :ref:`Create a distribution <isaacsim-libraries-create-distribution>` first.
2. Create the module directory below that distribution. For example,
   ``isaacsim.navigation.route_planner`` belongs in ``isaacsim/navigation/route_planner``.
   Add ``CMakeLists.txt`` and ``CHANGELOG.md``.
3. Select a module implementation below. Register it in the distribution's ``MODULES`` list.
   Add its directory explicitly with ``add_subdirectory``. Declare source files, public headers,
   and dependencies with the matching CMake helper.
4. Add tests for each public API under ``tests/c``, ``tests/cpp``, or ``tests/python``.
   Mark binding-dependent Python tests with ``REQUIRES_BINDINGS``. Follow
   :ref:`isaacsim-libraries-development-testing` to register and run them.
5. Declare any new dependencies in the owning Pixi or library Packman manifest. Register native
   dependencies between distributions with ``isaacsim_add_group_dependency``. Follow
   :ref:`isaacsim-libraries-development-packaging-dependencies` for Python wheel requirements.
6. Document the public contract in headers and Python docstrings. If a guide is also necessary for
   callers, add ``docs/index.rst``. Record changes that users can see in ``CHANGELOG.md``. Add a C
   symbol baseline only when the C ABI is intentionally stable.
7. Validate the module with the ``standard``, ``cpp-tests``, ``python-modules``, ``cpp-library``,
   and ``werror`` :ref:`build profiles <isaacsim-libraries-development-libraries-configuration>`.

.. _isaacsim-libraries-create-distribution:

Create a distribution
-----------------------

Create a distribution only when a separate installable package is necessary for the capability. Most
modules can join an existing distribution.

1. Add a two-part source root, such as ``isaacsim/navigation`` for ``isaacsim_navigation``.
   A flat distribution root is also supported, but must declare ``MODULE_PREFIX`` with its dotted
   logical prefix. A separately installed part of an existing domain can use a three-part or
   four-part root, as described in :ref:`isaacsim-libraries-development-cmake-package-registration`.
2. Register it with ``isaacsim_add_group(NAME <distribution-name> MODULES ...)``. List its already
   registered dependencies with ``isaacsim_add_group_dependency``.
3. Add the root explicitly to ``source/libraries/CMakeLists.txt`` in dependency order.
4. Add ``pyproject.toml`` and ``docs/index.rst``. Configure scikit-build-core with
   ``wheel.cmake = false`` and an empty ``wheel.packages`` list: the wheel tool supplies the
   installed component as packaging input.

Distributions share the repository release version. Follow the :ref:`version policy
<isaacsim-libraries-policy-versioning>` rather than adding a module version.

.. _isaacsim-libraries-development-module-variants:

Choose a module implementation
================================

A directory is not built or installed until its distribution registers it with a CMake helper.
Select the helper that matches the module:

- **Compiled:** ``isaacsim_add_module`` creates a shared library from C11, C++17, or both.
- **Header-only:** ``isaacsim_add_header_module`` exports C or C++ headers and their dependencies
  without creating a binary.
- **Pure Python:** ``isaacsim_add_python_module`` installs a typed Python package without a
  compiled target.
- **Compatibility Python:** ``isaacsim_add_compat_python_module`` keeps the module's source identity
  but installs it at an explicitly declared legacy import path.
- **USD schema:** ``isaacsim_add_usd_schema_module`` generates codeless schema resources, typed
  Python imports, and optional public C++ headers.
- **Native with Python bindings:** Register the native module with ``isaacsim_add_module`` or
  ``isaacsim_add_header_module``, then add its private Python binding with
  ``isaacsim_add_nanobind``.

For compatibility migrations, pass ``PRESERVE_PACKAGE_LAYOUT`` to ``isaacsim_add_python_module``
only when you must keep an existing leaf package unchanged. New modules use the standard ``impl/``
layout.

Pass ``REQUIRES_BINDINGS`` to ``isaacsim_add_python_module`` or
``isaacsim_add_compat_python_module`` only when the module cannot be imported without a nanobind
extension. Install tests without bindings skip those imports but still validate the distribution and
all of its dependencies. This module option is separate from the Python test option with the same
name.

.. _isaacsim-libraries-development-register-a-module:

Register the distribution and module
======================================

Register a group before its modules. This example shows two entries from the
``isaacsim_common`` distribution:

.. code-block:: cmake

   isaacsim_add_group(
       NAME isaacsim_common
       MODULES
           isaacsim.common.array
           isaacsim.common.logging
           # Include all other modules owned by this distribution.
   )

   add_subdirectory(array)
   add_subdirectory(logging)

For a normal two-part root, ``isaacsim/<distribution>`` determines the underscore-separated
distribution name. The full module path determines the dotted logical module name. For a flat root,
the directory supplies the distribution name, ``MODULE_PREFIX`` supplies the dotted prefix, and the
path below the root supplies the rest. You still declare CMake names explicitly. If a name does
not match its path, configuration fails. A compatibility Python module keeps this path-based logical
name and declares its legacy import separately:

.. list-table::
   :header-rows: 1

   * - Source path relative to ``source/libraries``
     - CMake group
     - Logical module
     - Python import
   * - ``isaacsim/common/logging``
     - ``isaacsim_common``
     - ``isaacsim.common.logging``
     - ``isaacsim.common.logging``
   * - ``isaacsim/navigation/route_planner``
     - ``isaacsim_navigation``
     - ``isaacsim.navigation.route_planner``
     - ``isaacsim.navigation.route_planner``
   * - ``isaacsim/rendering/lite/gl``
     - ``isaacsim_rendering_lite_gl``
     - ``isaacsim.rendering.lite.gl``
     - ``isaacsim.rendering.lite.gl``
   * - ``isaacsim_deprecated/core/experimental/objects``
     - ``isaacsim_deprecated``
     - ``isaacsim.deprecated.core.experimental.objects``
     - ``isaacsim.core.experimental.objects``

USD schema distributions under ``isaacsim_usd_schemas`` follow the same package boundaries as
``newton-usd-schemas`` and ``physx-usd-schemas``. They declare ``MODULE_PREFIX`` because their
source layout, distribution names, and public import names intentionally differ. Ordinary modules
must still follow the source-path naming rules.

Schema generation uses the standalone OpenUSD ``usd2608`` resources. Pure Python schema wheels use
the build tag ``1usd2608``. These wheels must have a matching OpenUSD runtime.

Put a module at the distribution root only if its name matches the distribution's module
prefix. Otherwise, put it below that root. Reserve the group-level ``docs`` directory for
package documentation.

For nested distributions, use the full path to derive both names. For example,
``isaacsim/sensors/physics`` has the group name ``isaacsim_sensors_physics`` and the module
prefix ``isaacsim.sensors.physics``.

A distribution root can be up to four directories deep. At that depth, its parent must
have no ``pyproject.toml``. Intermediate namespace directories can omit ``CMakeLists.txt``.
For example, ``isaacsim/rendering`` calls ``add_subdirectory(lite/gl)`` directly.

You can register both a parent module and its children, such as ``isaacsim.viewports`` and
``isaacsim.viewports.adapters``. If a registered Python package contains other registered
Python packages, configuration fails unless all these conditions hold.

* The parent is a Python or compatibility Python module without ``PRESERVE_PACKAGE_LAYOUT``.
* The parent and all children belong to the same distribution.
* No child shares a name with the parent's own modules, subpackages, ``bindings``, or ``plugins``.

Unregistered Python parent packages use implicit namespaces, as defined by PEP 420. For example,
the ``isaacsim-common`` wheel includes ``isaacsim/common/logging/__init__.py``, but not
``isaacsim/__init__.py`` or ``isaacsim/common/__init__.py``. As a result, independently installed
distributions can share the ``isaacsim`` namespace. A distribution root becomes an importable API
only when it also registers a Python module. Compatibility distributions can declare legacy
imports outside their logical namespace, but each import must still have exactly one owner.

After you register a group, declare each dependency on another package with
``isaacsim_add_group_dependency``. Register dependency groups first. All dependencies use the shared
version in ``source/libraries/VERSION``. You cannot supply a different version.

The ``MODULES`` list must exactly match the modules registered for the package. CMake generates
package metadata and install tests only when the list matches and all dependencies can be packaged.
To make an incomplete package a configuration error, set ``ISAACSIM_PACKAGE_GROUP=<name>`` or
``ISAACSIM_ENFORCE_COMPLETE_PACKAGES=ON``.

When the distribution ships a wheel, follow
:ref:`isaacsim-libraries-development-packaging-dependencies`.

Create only the directories a group or module uses. The build does not discover source directories
automatically. The root project adds each distribution with ``add_subdirectory``, and each
distribution adds its module paths.

A group can register a module conditionally when all necessary external targets are available. If
only some necessary targets are available, stop with a configuration error. Do not build a reduced
module. If an optional target set is completely unavailable, report that in the configuration
output.

.. _isaacsim-libraries-development-libraries-compiled-module:

Compiled module
=================

.. code-block:: cmake

   isaacsim_add_module(
       NAME isaacsim.common.logging
       EXPORT_HEADER isaacsim/common/logging/Export.h
       EXPORT_MACRO ISAACSIM_COMMON_LOGGING_API
       PUBLIC_C_HEADERS
           isaacsim/common/logging/Logging.h
           isaacsim/common/logging/LoggingHost.h
       PUBLIC_CPP_HEADERS
           isaacsim/common/logging/Logging.hpp
           isaacsim/common/logging/details/LogMacros.hpp
       PUBLIC_C_SYMBOLS_FILE abi/c-api.symbols
       SOURCES
           src/CApi.cpp
           src/details/CarboniteBackend.hpp
           src/details/CarboniteBackend.cpp
           src/details/LoggingHostInternal.hpp
           src/Logging.cpp
       PRIVATE_DEPENDENCIES
           carb::static
   )

``NAME`` follows the distribution's module prefix and the path below its root. CMake uses this
name to derive the native and exported targets, Python path, test name, and output directory.
For example, ``isaacsim.common.logging`` exports ``isaacsim::common-logging``, while
``isaacsim.navigation.route_planner`` exports ``isaacsim::navigation-route_planner``.

Each compiled module is a C11 or C++17 shared library, or both. It has hidden symbol visibility, a
generated export header, package release metadata, and portable runtime library paths. On platforms
with shared-library versioning, the runtime includes the fully versioned file and an unversioned
link, such as ``libisaacsim-common-logging.so.7.0.0`` and ``libisaacsim-common-logging.so``. This
version identifies the library within its distribution. The module does not have an independent
release. The CMake package installs both public and generated export headers.

.. code-block:: cmake

   find_package(isaacsim_common CONFIG REQUIRED)
   target_link_libraries(application PRIVATE isaacsim::common-logging)

Use ``.h`` for C interfaces, ``.hpp`` for C++ interfaces, and ``.tpp`` for included template
implementations. Use ``.c`` for C implementation sources and ``.cpp`` for C++ implementation
sources. Name C and C++ headers and sources with ``PascalCase``
file stems. Public header extensions and the repository-wide PEP 440 ``VERSION`` file are checked
at configure time. A module can expose a stable C API, a C++ API, or both. C++ sources and consumers
must support C++17.

Keep only public, installed headers under ``include/``. Put private headers under ``src/``. Put
nanobind-only adapters under ``bindings/python/``. You can use a build-only interface target to
share binding code between modules, but do not export it as part of the public C++ package.
``PUBLIC_C_HEADERS`` and ``PUBLIC_CPP_HEADERS`` must list every file under ``include/``. Only those
files and the generated export header are installed.

Use target dependencies rather than ambient include or library directories:

.. code-block:: text

   PUBLIC_DEPENDENCIES isaacsim::other-module ThirdParty::Core
   PRIVATE_DEPENDENCIES ThirdParty::Implementation
   PACKAGE_DEPENDENCIES ThirdParty

``PACKAGE_DEPENDENCIES`` lists external packages that consumers must find before loading exported
targets. CMake also uses internal module dependencies to find all shared libraries necessary for
Python bindings. Declare dependencies on other Isaac Sim distributions at group level instead of
repeating them in ``PACKAGE_DEPENDENCIES``.

Follow the :ref:`cross-distribution dependency example
<isaacsim-libraries-cmake-cross-distribution-dependencies>` to declare both the package dependency
and target link for a module that uses ``isaacsim.common.logging``. If the distribution produces a
wheel, add ``isaacsim-common`` to the ``isaacsim_libraries_metadata`` provider in its
``pyproject.toml``. The dependency supplies the logging library. Do not copy it into the dependent
package.

Use ``isaacsim_add_header_module`` for a header-only C or C++ API. Use
``isaacsim_install_runtime_dependencies`` to copy an imported shared library into the standalone C++
runtime. Use ``isaacsim_add_runtime_directory`` for other runtime data, such as schema registries.
Put these declarations in the module that uses the files. A ``resources/`` directory has no
automatic build behavior. Register test and runtime data explicitly.

Source checks reject Kit, OmniGraph, and pybind11 includes, imports, and dependencies. They also
reject Carbonite in public headers and dependencies, but accept approved private static use. Tests
confirm that built libraries do not link dynamically to Carbonite or Kit. Modules with a stable C
ABI must export only their declared symbols. Keep adapters for external hosts and Kit lifecycle code
in their owning applications or extensions, outside this tree.

.. _isaacsim-libraries-development-libraries-python-module:

Python module
===============

A pure Python module registers its package without declaring a compiled library or binding:

.. code-block:: cmake

   isaacsim_add_python_module(
       NAME isaacsim.example.utilities
   )

A compatibility distribution can keep an old import without placing its logical module under that
deprecated namespace:

.. code-block:: cmake

   isaacsim_add_compat_python_module(
       NAME isaacsim.deprecated.core.experimental.objects
       IMPORT_NAME isaacsim.core.experimental.objects
   )

``NAME`` still matches the source path and identifies the module during the build. ``IMPORT_NAME``
sets the legacy Python import used for staging, installation, manifests, and wheels. Two modules
cannot own the same import.

The ``python/`` directory contains the package for the module. It is not another package root.
Do not repeat the namespace as ``python/isaacsim/...``. Define the public API in
``python/impl/__init__.py`` with ``impl.__all__``. After the necessary license header, use this
fixed public ``python/__init__.py``:

.. code-block:: python

   from .impl import *
   from .impl import __all__ as __all__

For a module that loads exports on demand, use a lazy facade from the
:ref:`CMake reference <isaacsim-libraries-development-cmake-python-modules-and-bindings>`.

Pure-Python implementation files and binding adapters are under ``python/impl/``. Include
``py.typed`` at the ``python/`` root. These directories are not necessary for a pure Python module:
``include/``, ``src/``, ``bindings/``, ``abi/``, ``tests/c/``, and ``tests/cpp/``.

All Python modules stage into one build tree. Unregistered parent directories are implicit
namespace packages. A registered parent module can provide a facade alongside its child modules.
Each registered module contains its own authored facade and typing marker:

.. code-block:: text

   <build>/python/isaacsim/
   ├── lib/                                   # Shared-library closure needed by bindings.
   └── <registered-import-path>/              # Public API, implementation, typing, and optional binding.

For development, the build copies ``__init__.py`` and ``py.typed``, then links ``impl/`` and the
tests to their source directories when the platform supports directory symlinks. This makes Python
code and test changes visible without restaging. Otherwise, the build uses copies that update when
their sources change.

This editable behavior applies only to the build tree. Installs and wheels contain regular copied
files, and tests are never installed. Tools that use the editable package must not write generated
data beside ``__file__``. Use a temporary directory instead.

Each group with Python imports supplies a ``<group>-python`` install component. It contains that
group's Python modules, bindings, generated stubs, and necessary native libraries from the same
group. Code from other groups remains a package dependency and is not copied into the component.

Installing this CMake component creates an importable Python directory, not a complete Python
distribution. The wheel tool packages the component and adds standard distribution metadata. Modules
do not define their own ``__version__``. Use the Python distribution name to read the installed
version, for example ``importlib.metadata.version("isaacsim-common")``.

.. _isaacsim-libraries-development-libraries-python-binding:

Python binding
================

.. code-block:: cmake

   isaacsim_add_nanobind(
       MODULE isaacsim.common.logging
       SOURCES bindings/python/Bindings.cpp
       DEPENDENCIES SomeBindingSupportTarget
       STUB_PRELOADS dependency.module
   )

The helper registers the Python package, then builds a private ``bindings._bindings`` extension
with nanobind and the stable CPython ABI. It generates ``bindings/_bindings.pyi``. It installs the
type stub beside the binary with the authored ``py.typed`` marker and the native shared-library
dependencies necessary for the binding.

Register the native module first with ``isaacsim_add_module`` or ``isaacsim_add_header_module``.
Keep its binding definitions under ``bindings/python``. The public ``__init__.py`` facade re-exports
supported names. Python wrappers can add behavior and annotations around native operations.

``SOURCES`` lists one or more binding source files.
``DEPENDENCIES`` lists extra targets used only by the binding. ``STUB_PRELOADS`` lists nanobind
modules that must load before stub generation so cross-module C++ types receive their Python names.

Export headers, native binding binaries, and ``_bindings.pyi`` files are generated in the build
tree. Do not commit them to a module's source directory. ``py.typed`` is authored source: it tells
type checkers that the installed Python package supplies typing information.

Do not maintain a second package-level ``.pyi`` for re-exported binding functions. Put richer
annotations in Python wrappers, or use ``nb::sig`` when stub generation cannot infer the public
type. The ``check-python-stubs`` target builds all registered stubs without modifying source files.

Relative loader paths are calculated from the full module depth. On Linux, shared
libraries install under ``python/isaacsim/lib``. On Windows, necessary DLLs install next to the
binding.
