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

.. _isaacsim-libraries-coding-standards-c:

============
C code style
============

Use these rules when you write or change C code in the standalone libraries. The rules apply to the
language level, formatting, file and identifier names, the C API and its ABI, and the
implementation. For the rules that apply to the documentation comments of a C API, see
:ref:`isaacsim-libraries-coding-standards-c-api-docs`. For the C++ rules, see
:ref:`isaacsim-libraries-coding-standards-cpp`. To check formatting and lint before you commit, see
:ref:`isaacsim-libraries-policy-lint`.

.. _isaacsim-libraries-coding-standards-c-language:

Language and formatting
=======================

Write portable C11 and let the repository formatter control the layout of the code.

- Write portable C11. Use compiler extensions only behind a documented platform boundary that
  isolates them.
- Use the repository ``.clang-format``. C and C++ share Allman braces, four-space indentation, and a
  120-column limit.
- Put the opening braces for functions, structures, unions, enumerations, and control statements on
  the following line. The formatter controls braced initializer expressions.

.. _isaacsim-libraries-coding-standards-c-files:

Files and headers
=================

Use the file extensions and include order below. These rules let each header compile by itself
and support inclusion from C++.

- Use ``.c`` for C implementation files and ``.h`` for C headers. C++ headers use ``.hpp``.
- Include the header that belongs to a source file first. A public header must include everything
  necessary to compile by itself.
- Use C standard-library headers in C interfaces, such as ``<stddef.h>`` and ``<stdint.h>``.
- A public C header must compile as both C11 and C++17. It must wrap its declarations in an
  ``extern "C"`` guard.
- Use ``#pragma once`` for header guards. This is the repository-approved portability exception to
  strict C11 syntax.

.. _isaacsim-libraries-coding-standards-c-naming:

Naming
======

Use the same names and casing as the C++ code. Use prefixes to keep C identifiers unique.

.. list-table::
   :header-rows: 1
   :widths: 30 70

   * - Item
     - Convention
   * - Header and implementation files
     - ``PascalCase.h`` and ``PascalCase.c``. This matches the C++ file-stem convention.
   * - Types
     - ``PascalCase``.
   * - Functions, structure fields, parameters, and local variables
     - ``camelCase``.
   * - Exported functions and types
     - Start the name with the owning library or API name.
   * - Public typedef names
     - Do not add the ``_t`` suffix.
   * - Macros and enumeration constants
     - Uppercase names that start with the module name.

Follow these additional rules:

- Use the same identifier casing as C++. See :ref:`isaacsim-libraries-coding-standards-cpp`.
- Split a dotted API name at dots and underscores, and join the parts without separators.
  Capitalize each part after the first in function prefixes, and each part in type prefixes. In
  type prefixes, write ``isaacsim`` as ``IsaacSim``. For example, ``isaacsim.common.logging``
  becomes the ``isaacsimCommonLogging`` function prefix and the ``IsaacSimCommonLogging`` type
  prefix.
- C enumerators are unscoped. The module prefix prevents name collisions. Keep this convention
  when you include a C header from C++. A C++ wrapper can expose a scoped ``enum class`` with
  ``eCamelCase`` values.
- Do not use identifiers that C or C++ reserve. This includes names with a leading double underscore
  and names with a leading underscore followed by a capital letter.

.. _isaacsim-libraries-coding-standards-c-abi:

API and ABI
===========

Design each public C interface so that it is stable across compilers and library versions.

- Do not expose C++ types, exceptions, overloads, references, templates, namespaces, or
  standard-library containers.
- Use fixed-width integers for ABI-visible numeric fields when their width is part of the contract.
  Use ``size_t`` for object and buffer sizes.
- State the ownership and lifetime of each pointer that crosses the API. Do not retain caller memory
  unless the documentation says so.
- Pair each buffer with an explicit size. State whether character data is null terminated.
- Use explicit result values for failures from which the caller can recover. Never let a C++
  exception cross a C boundary.
- When possible, reserve zero values for useful defaults or sentinels. This makes zero-initialized
  structures valid.
- Use a ``structSize`` field or an equivalent version field in public structures that can grow
  without breaking ABI compatibility.
- Keep implementation symbols hidden. Export only the declared C ABI.

.. _isaacsim-libraries-coding-standards-c-implementation:

Implementation
==============

Write implementation code that is simple to read and safe to call.

- Prefer small functions and explicit control flow over macros. Use macros only for constants,
  portability, or call-site metadata that a function cannot capture.
- Validate public inputs before you dereference them.
- Use ``const`` for borrowed read-only data.
- Avoid global mutable state. If you cannot avoid it, document its initialization, its shutdown, and
  its synchronization.
- Document and test the thread-safety and reentrancy guarantees.
