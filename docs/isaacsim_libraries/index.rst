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

.. _isaacsim-libraries:

=====================
Isaac Sim 7 libraries
=====================

Build a robotics simulation in Python, C++, or C. You can run physics on its own, add
sensors and a viewer, or connect to a simulation on another machine.

This alpha is for evaluation. Check :ref:`what this release supports
<isaacsim-libraries-about>` before you start. Packages and APIs can change.

.. _isaacsim-libraries-start:

Choose a starting point
=======================

* **Run your first simulation.**
  :doc:`Install and run an example <installation>` to check your setup.
  Then :doc:`simulate a falling cube <tutorials/falling-cube-workflow>` to see gravity in action.
* **Inspect a scene.**
  :ref:`Open the sample scene <isaacsim-app-sim-viewer-open-scene>`
  in the desktop viewer or a browser.
* **Try an example.** Follow a :doc:`tutorial <tutorials/index>` or find a runnable
  example by :ref:`topic <isaacsim-libraries-examples-by-topic>`,
  :ref:`language <isaacsim-libraries-examples-by-language>`, or
  :ref:`API <isaacsim-libraries-examples-by-api>`.
* **Add Isaac Sim to your application.**
  :doc:`Install Python packages or a native SDK
  <installation/libraries>` and :doc:`choose a language interface <api_and_build_system>`.

Find a reference
================

* Read :doc:`Concepts <concepts/index>` to see how the libraries work together. The
  :doc:`glossary <concepts/glossary>` defines the terms used in the guides.
* Browse :doc:`libraries by purpose <libraries/index>` or find a module in the
  :doc:`Python </api/python>` or :doc:`C and C++ </native-api/isaacsim-libraries_api>` API index.
* Open the :doc:`Catalog <catalog/index>` for examples, benchmarks, applications, and tools.
* Use the :doc:`Development guide <development/index>` to build, test, or change the libraries.

.. _isaacsim-libraries-key-terms:

Key terms
=========

* **Isaac Sim libraries** are packages you install to perform tasks such as importing a
  robot or running a physics simulation. For example, the :ref:`physics engine libraries
  <isaacsim-physics-engines-library>` let you use PhysX or Newton.
* **Omniverse libraries** (also called **OV libraries**) provide services that Isaac Sim
  libraries use. For example, :ref:`OVStage <isaacsim-usd-ovstage>` gives them access to
  the scene during a simulation.

.. _isaacsim-libraries-why-change:

Why the architecture is changing
================================

Earlier releases combine scene authoring, robot rigging, synthetic data generation (SDG),
and software-in-the-loop (SIL) testing in a Kit application. This makes it difficult to
use just one feature in another program.

Isaac Sim 7 separates these features into libraries. The complete application will support
all the capabilities of previous Kit-based releases. Each alpha adds features. Workflows
missing from an early alpha are scheduled for later releases.

.. _isaacsim-libraries-architectural-shift:

How you can use the libraries
=============================

* **Embed a simulation.** Call the APIs from your application or service without starting
  Kit. Installing fewer packages can reduce startup time and memory use.
* **Choose a physics engine.** Use the common physics APIs to run the same simulation logic
  with a supported engine such as PhysX or Newton.
* **Choose dependencies.** Select the libraries and providers your application loads.
  This helps you trace its behavior and avoid side effects from unrelated extensions.
* **Distribute the work.** Start in one process. As the workload grows, move parts of the
  simulation to other processes or machines.
* **Automate a task.** Software agents can use typed APIs and runnable examples to select
  and combine the packages they need.

The full Isaac Sim application uses the same libraries as programs that run without a user
interface. For robot learning, continue to use Isaac Lab. It remains the framework for
training robots and can use Isaac Sim features as they become available.

.. _isaacsim-libraries-migration:

Compatibility and migration
===========================

If you rely on a Kit-based workflow in production, keep using a supported release while
you evaluate the alpha. Check the :doc:`roadmap` for the features you need.

Some code that uses Kit extensions must change to use the standalone APIs. As workflows
become available, migration guides will map them to the new libraries. Instructions for
coding agents will help automate common migration tasks. APIs and package contents can
change between alpha releases.

If you have a source checkout, use the :ref:`migration audit tools
<isaacsim-libraries-tools>` to find code that needs review.

.. toctree::
   :hidden:
   :maxdepth: 3

   installation
   tutorials/index
   concepts/index
   catalog/index
   libraries/index
   about
   known_issues
   development/index
