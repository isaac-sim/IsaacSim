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

.. _isaacsim-libraries-coding-standards:

================
Coding standards
================

These pages give the code style and API documentation rules for the standalone libraries and
examples. Read the page for the language that you change.

The formatter and the linter apply only the mechanical part of these rules. ``.clang-format``
controls C and C++ layout. ``.clang-tidy`` checks C and C++ identifier names and modern code
patterns. Ruff and pydoclint check Python. Run them as described in
:ref:`isaacsim-libraries-policy-lint`. The pages below also give the rules that tools cannot check,
such as API design, error handling, ownership, and the content of documentation comments.

.. list-table::
   :header-rows: 1
   :widths: 30 70

   * - Language
     - Pages
   * - C++ (``.cpp``, ``.hpp``, ``.cc``, ``.cxx``, ``.hh``, ``.hxx``)
     - :doc:`cpp` and :doc:`cpp-api-docs`
   * - C (``.c``, ``.h``)
     - :doc:`c` and :doc:`c-api-docs`
   * - Python (``.py`` and nanobind docstrings)
     - :doc:`python` and :doc:`python-api-docs`
   * - CMake (``CMakeLists.txt``, ``.cmake``, ``.cmake.in``)
     - :doc:`cmake`

APIs in every language use the units, axes, time units, quaternion order, and rate type that
:ref:`isaacsim-libraries-conventions` gives.

A ``.cpp`` file that implements or tests a C ABI follows the C++ pages. Docstrings for Python in
nanobind C++ sources follow :doc:`python-api-docs`, and the surrounding code follows :doc:`cpp`.

.. toctree::
   :maxdepth: 1

   cpp
   cpp-api-docs
   c
   c-api-docs
   python
   python-api-docs
   cmake
