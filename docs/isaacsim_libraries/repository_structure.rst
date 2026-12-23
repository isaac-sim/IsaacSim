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

.. _isaacsim-libraries-repository-structure:

====================
Find repository code
====================

Use this map when you explore a source checkout. For distributions and modules, see
:doc:`development/library-layout`. For contribution steps, see :doc:`development/add-a-module`.

.. list-table::
   :header-rows: 1
   :widths: 35 65

   * - Location
     - Purpose
   * - ``source/libraries/``
     - Independently packaged libraries and their user and contributor guides.
   * - ``source/examples/``
     - Programs that use public library APIs, grouped by API or workflow.
   * - ``source/benchmarks/``
     - Performance benchmark workloads, run with the examples runner.
   * - ``source/applications/``
     - Complete applications built from the libraries, including the simulation viewer.
   * - ``source/cli/``
     - Command-line interface, shared backends, and optional terminal UI.
   * - ``docs/isaacsim_libraries/``
     - Product guides, tutorials, and shared contributor documentation.

.. _isaacsim-libraries-repository-users:

Find a library or example
=========================

Use the :ref:`library inventory <isaacsim-libraries-libraries>` to select a distribution. Each
distribution page lists its release, dependencies, modules, and available API languages. Use the
:ref:`Catalog <isaacsim-libraries-catalog>` to find examples, benchmarks, applications, and tools.
Browse workloads by language, API, or topic. Follow :ref:`tutorials <isaacsim-libraries-tutorials>` for a guided workflow.

.. _isaacsim-libraries-repository-library-tree:

Develop a library
=================

Follow :doc:`development/library-layout` for the source layout and ownership model. Use
:doc:`development/build` to prepare a build, and :doc:`development/add-a-module` to register a
compiled, Python, binding, or schema module. Keep the user and contributor guides for each module
beside its API. Follow :ref:`isaacsim-libraries-documentation-authoring`.

.. _isaacsim-libraries-repository-example-tree:

Develop an example
==================

Follow :doc:`development/examples` for the runner, manifests, tests, and collection layout. Leaf
examples remain independently runnable. Series group related examples into an ordered sequence or an
unordered collection.
