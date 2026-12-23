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

.. _isaacsim-libraries-coding-standards-cpp:

==============
C++ code style
==============

Follow these rules when you write or change C++ code. The shared formatter controls the code
layout. The rules on this page control naming, structure, language features, and conventions.
For Doxygen comments, see :ref:`isaacsim-libraries-coding-standards-cpp-api-docs`.

.. _isaacsim-libraries-coding-standards-cpp-structure:

Code style and structure
========================

Use these rules to decide how to write code and organize files.

- Do not use C++20 or newer features. Write short C++17 code that follows standard C++ patterns.
- Use object-oriented, procedural, or functional patterns as appropriate.
- Use the STL and standard algorithms for collection operations.
- Use descriptive variable and method names, for example ``isUserSignedIn`` and ``calculateTotal``.
- Use US English for all names.
- Use full words. Do not use abbreviations.
- Start method names with a verb.
- Use ``get`` and ``set`` for simple attribute access.
- Use ``compute``, ``read``, and ``write`` for complex operations.
- Use names that describe states for booleans, for example ``enabled`` and ``initialized``.
- Avoid repeated information in method names.
- Divide code into C++ headers (``*.hpp``) and implementation files (``*.cpp``) so that each file
  has a clear purpose.
- Use the ``.h`` extension only for C-compatible headers.
- Use ``#pragma once`` in headers.
- Put the header that belongs to a source file first, after the license.
- End each file with a blank line.

.. _isaacsim-libraries-coding-standards-cpp-naming:

Naming conventions
==================

Use these conventions for file names and identifiers.

.. list-table::
   :header-rows: 1
   :widths: 40 60

   * - Item
     - Convention
   * - C++ headers
     - ``PascalCase.hpp``
   * - C headers
     - ``PascalCase.h``
   * - C++ sources
     - ``PascalCase.cpp``
   * - C sources
     - ``PascalCase.c``
   * - Classes, structs, and enums
     - ``PascalCase``
   * - Local constants
     - ``camelCase``
   * - Class and static constants
     - ``s_kCamelCase``
   * - Global constants
     - ``g_kCamelCase``
   * - Enum values
     - ``eCamelCase``
   * - Public functions
     - ``camelCase()``
   * - Private and protected functions
     - ``_camelCase()``
   * - Public members
     - ``camelCase``
   * - Private and protected members
     - ``m_camelCase``
   * - Static variables
     - ``s_camelCase``
   * - Global variables
     - ``g_camelCase``
   * - Local variables
     - ``camelCase``
   * - Macros
     - ``SCREAMING_SNAKE_CASE``

Never combine a leading underscore with an uppercase letter in a private or protected function
name. The C++ standard reserves names such as ``_Compute``.

.. _isaacsim-libraries-coding-standards-cpp-features:

Language features
=================

Use modern C++ features to make code safer and clearer.

- Prefer modern C++ features, for example ``auto`` and range-based loops.
- Use ``std::unique_ptr`` and ``std::shared_ptr`` for ownership. Raw pointers and references can
  express non-owning access when their lifetime contract is clear.
- Prefer ``std::optional``, ``std::variant``, and ``std::any`` as type-safe alternatives.
- Use ``constexpr`` and ``const`` to optimize compile-time computations.
- Use ``std::string_view`` for read-only string operations to avoid unnecessary copies.
- Prefer ``enum class`` to plain ``enum`` for strongly typed enumerations.
- Use ``size_t`` for counters and sizes.
- Prefer ``constexpr`` to ``#define``.
- Put preprocessor definitions in source files.
- Use ``#if`` instead of ``#ifdef``.
- Always handle platform-specific code properly.

.. _isaacsim-libraries-coding-standards-cpp-classes:

Classes and structs
===================

Use these rules to select and format classes and structs.

- Order the access sections as public, protected, and private. Use each section once.
- Put public members at the start of the class. Do not use a prefix for them.
- Put private and protected members at the end of the class. Use the ``m_`` prefix for them.
- Put constructors and destructors first, after the public members.
- Use ``override`` for virtual methods.
- Use ``struct`` for plain data with members that can change independently. All members are public.
  You can use constructors, comparison operators, and small helpers that operate on the struct's
  own fields.
- Use ``class`` when the type has an invariant, has non-public members, or owns a resource (for
  example, a custom destructor or a deleted copy).

.. _isaacsim-libraries-coding-standards-cpp-namespaces:

Namespaces
==========

Use these rules to name and write namespaces.

- Use lowercase names.
- Derive the namespace from the owning API name. For example, ``isaacsim.foo.bar`` becomes
  ``isaacsim::foo::bar``.
- Do not use the C++17 nested namespace syntax (``namespace a::b::c {}``). Use separate
  declarations instead (``namespace a { namespace b { namespace c {``).
- Do not indent the contents of a namespace.
- Use a ``details`` namespace for internal code.
- Use an anonymous namespace in ``.cpp`` files.

.. _isaacsim-libraries-coding-standards-cpp-formatting:

Syntax and formatting
=====================

Follow this page and the repository ``.clang-format`` file. Before you commit, run the pre-merge
check in :ref:`isaacsim-libraries-policy-lint`. To run the formatter directly, use these commands;
after formatting, stage the resulting edits. Add ``-m`` to format only the changed C++ files, and
use ``--verify`` to check formatting without changing files:

.. code-block:: bash

   ./format_code.sh -c
   ./format_code.sh -c -m
   ./format_code.sh --verify --cpp-only

Use a compilation database from a library or example build to run clang-tidy. See
:ref:`isaacsim-libraries-policy-lint` for the build and database options. To check a specific
library, for example:

.. code-block:: bash

   ./lint_code.sh --cpp-only --path source/libraries/isaacsim/client

Follow these formatting rules:

- Use Allman braces, as the repository ``.clang-format`` file specifies. Put each opening brace on
  the line after the declaration or control statement.
- Apply this rule to namespaces, classes, structures, unions, enums, functions, control
  statements, and ``extern`` blocks. The formatter controls braced initializer expressions and
  short lambda expressions.
- Keep spaces inside the braces of a braced initializer list (``{ 1, 2 }``, and ``{}`` when it is
  empty), as ``Cpp11BracedListStyle: false`` specifies.
- Use west-const style: write ``const int``, not ``int const``.
- Write clear comments in a consistent style.

.. code-block:: cpp

   // Correct: Allman braces.
   class Example
   {
   public:
       void run()
       {
           if (enabled)
           {
               process();
           }
       }
   };

   // Incorrect: attached braces.
   class Example {
   public:
       void run() {
           if (enabled) {
               process();
           }
       }
   };

.. _isaacsim-libraries-coding-standards-cpp-errors:

Error handling and validation
=============================

Use these rules to report errors and manage resources.

- Follow the documented error model of the API. Use exceptions only when the public contract
  permits them. Use explicit result values for no-throw or C-compatible boundaries.
- Use RAII for resource management to avoid memory leaks.
- Validate inputs at function boundaries.
- Use the logging facility that the owning component selects. Do not add a logging dependency
  only for one message.

.. _isaacsim-libraries-coding-standards-cpp-performance:

Performance
===========

Use these practices to keep code efficient.

- Avoid unnecessary heap allocations. Prefer stack-based objects where possible.
- Use ``std::move`` to enable move semantics and avoid copies.
- Optimize loops with algorithms from ``<algorithm>``, for example ``std::sort`` and
  ``std::for_each``.
- Profile and optimize critical sections with tools such as Valgrind or Perf.

.. _isaacsim-libraries-coding-standards-cpp-conventions:

General conventions
===================

Use these conventions for design and type safety.

- Avoid global variables. Use singletons as little as possible.
- Separate the interface from the implementation in classes.
- Use templates and metaprogramming with care for generic solutions.
- Prefer ``std::array`` or ``std::vector`` to raw arrays.
- Avoid C-style casts. Use ``static_cast``, ``dynamic_cast``, or ``reinterpret_cast`` when
  necessary.
- Enforce const-correctness in functions and member variables.

.. _isaacsim-libraries-coding-standards-cpp-testing:

Testing
=======

Use doctest to test C++ code.

- Write unit tests with doctest (``#include <doctest/doctest.h>``).
- Use ``TEST_SUITE`` to group related tests and ``TEST_CASE`` for individual tests.
- Use ``CHECK``, ``CHECK_EQ``, ``CHECK_UNARY``, and related doctest macros for assertions.
- Implement integration tests for system components.

.. _isaacsim-libraries-coding-standards-cpp-comments:

Documentation and comments
==========================

Document code so that other developers can use and maintain it.

- Write clear comments for classes, methods, and critical logic.
- Use Doxygen to generate API documentation.
- Document the assumptions, constraints, and expected behavior of code.
- Document all public functions and variables.

For the Doxygen style, see :ref:`isaacsim-libraries-coding-standards-cpp-api-docs`. For
recommended practices in modern C++, follow the official ISO C++ standards and guidelines.

.. _isaacsim-libraries-coding-standards-cpp-isaac-sim:

Names required by Python and nanobind
=====================================

Keep the CPython module entry point name ``PyInit_<module_name>``. Nanobind type casters use
``from_python``, ``from_cpp``, and ``can_cast`` for conversion hooks and a class constant ``Name``
for the signature name. The repository's ``.clang-tidy`` allows these names because CPython and nanobind
look them up by name.
