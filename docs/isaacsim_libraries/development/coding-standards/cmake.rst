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

.. _isaacsim-libraries-coding-standards-cmake:

===========
CMake style
===========

Use these rules when you write or change ``CMakeLists.txt``, ``*.cmake``, and ``*.cmake.in`` files.
These rules keep the build target-based, explicit, and portable. For the helper functions that the
libraries provide, see :doc:`../cmake-reference`.

.. _isaacsim-libraries-coding-standards-cmake-format:

Format CMake code
=================

Use these formatting rules for all CMake files.

- Use lowercase built-in command names and four-space indentation.
- Format long calls with one logical argument per line. Close the call at the original indentation
  level.

.. _isaacsim-libraries-coding-standards-cmake-targets:

Define targets explicitly
=========================

Use the properties of each target to describe it, so that the build does not depend on directory
state.

- Prefer target properties and ``target_*`` commands over directory-wide include paths, definitions,
  compile options, or link settings.
- Declare the target sources, public headers, dependencies, and install components explicitly.
- Resolve dependencies through imported targets instead of ambient include or library directories.
- Use generator expressions for configuration-dependent target behavior.
- Use ``CONFIGURE_DEPENDS`` only when a glob intentionally detects files for validation or staging.
  Do not use source globs instead of a target inventory that you write explicitly.

.. _isaacsim-libraries-coding-standards-cmake-helpers:

Use and write helper functions
==============================

Use the existing project helper APIs instead of copies of their package, install, or test logic.
See :doc:`../cmake-reference` for the helpers.

- Keep reusable helper APIs independent of particular package, extension, and module names.
- Validate helper arguments. For contract violations, use ``message(FATAL_ERROR ...)`` to stop
  the operation. The message must give information that helps the user correct the problem.

.. _isaacsim-libraries-coding-standards-cmake-quoting:

Quote paths and values
======================

Quote paths and values that can contain spaces. Leave a list expansion unquoted only when you
intend to use it as a list.

.. _isaacsim-libraries-coding-standards-cmake-platforms:

Limit platform branches
=======================

Keep platform branches narrow. Verify every supported platform that a change affects.
