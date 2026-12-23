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

.. _isaacsim-libraries-development:

=================
Development guide
=================

If you want to use the libraries in an application, follow
:doc:`Install and run </installation>`. Use this guide to change the libraries, examples,
or documentation in a source checkout. For instructions specific to one library,
open its guide in :doc:`Libraries </libraries/index>`.

Build and check a change
========================

#. :doc:`Build the libraries <build>`. Check the prerequisites, choose a build profile,
   and verify that the build works on your platform.
#. :doc:`Run the tests <testing>` for the modules you changed. If you changed a package,
   :doc:`check the installed files <packaging>` too.
#. :doc:`Check the contribution requirements <policy>` for compatibility, changelogs,
   formatting, and lint checks.

Choose a task
=============

* **Change an API.** Find the package in the :doc:`library layout <library-layout>`.
  Check the :doc:`conventions` for units, axes, and time and the
  :doc:`coding standards <coding-standards/index>` for your language.
* **Create a library module.** Follow :doc:`add-a-module`. Use the
  :doc:`CMake reference <cmake-reference>` to look up build options.
* **Add an example.** Use :doc:`examples` to define its dependencies and test it.
* **Write a guide.** See :doc:`documentation` to choose where it belongs, include tested
  examples, and preview the result.

.. toctree::
   :hidden:
   :maxdepth: 1

   build
   testing
   policy
   library-layout
   conventions
   coding-standards/index
   add-a-module
   cmake-reference
   packaging
   examples
   documentation
