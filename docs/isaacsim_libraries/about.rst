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

.. _isaacsim-libraries-about:
.. _isaacsim-libraries-current-scope:
.. _isaacsim-libraries-current-release:

====================
Isaac Sim 7 overview
====================

.. warning::

   This version is an alpha release for early evaluation. APIs, ABI, packages, examples, and
   compatibility can change between alpha milestones. Do not use this release in production.

Isaac Sim 7 Alpha 2 adds sensors and rendering to the physics tools in Alpha 1. You can
load a scene, advance the simulation, control robots, and read their state without starting
Kit. Choose a physics engine such as PhysX or Newton. You can then add any of these features.

* Physics sensors, such as IMU, joint state, and contact sensors.
* Rendered sensors, such as cameras, lidars, and radars.
* RTX rendering, and lightweight rendering through OpenGL or Vulkan.
* Visualization of rendered frames in viewports and in the viewer.

The current alpha does not yet include these complete workflows from Kit-based Isaac Sim releases:

* Scene authoring and robot rigging.
* Synthetic data generation (SDG).
* Software-in-the-loop (SIL) testing.

.. _isaacsim-libraries-alpha-versioning:

Alpha milestone versioning
==========================

The version ``${isaacsim_libraries_release}`` follows `PEP 440`_. The ``aN`` suffix identifies
alpha milestone *N*: for example, ``7.0.0a2`` is Alpha 2. See the :ref:`roadmap
<isaacsim-libraries-roadmap>` for the capabilities planned for each milestone.

Install all packages from the same alpha release. See the
:ref:`package dependencies <isaacsim-libraries-development-packaging-dependencies>`.

.. _isaacsim-libraries-alpha-audience:

Who should use this release?
============================

Use the alpha to evaluate available APIs and to give feedback about workflows. For guidance on
established production workflows, see :ref:`compatibility and migration
<isaacsim-libraries-migration>`.

.. _isaacsim-libraries-about-sections:

Explore this release
====================

* Compare :ref:`the new architecture <isaacsim-libraries-why-change>` with earlier Kit releases.
* Check the :ref:`library inventory <isaacsim-libraries-current-libraries>` below for the
  packages and language interfaces available now.
* :doc:`Run your first example <installation>` or :doc:`choose a tutorial <tutorials/index>`.
* See :doc:`known_issues` for current limitations and :doc:`roadmap` for planned features.

.. include:: _library_inventory.txt

.. _PEP 440: https://peps.python.org/pep-0440/

.. toctree::
   :hidden:
   :maxdepth: 1

   repository_structure
   api_and_build_system
   roadmap
