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

.. _isaacsim-libraries-roadmap:

========
Roadmap
========

Each planned alpha of Isaac Sim ${isaacsim_version} builds on the previous one. The table
lists the features planned for each milestone. Features, APIs, and packages can change.
The roadmap does not guarantee compatibility between releases.

.. _isaacsim-libraries-roadmap-progression:

Milestone progression
=====================

.. list-table::
   :header-rows: 1
   :widths: 15 32 53

   * - Milestone
     - Capability area
     - Resulting user experience
   * - Alpha 1
     - Physics foundation
     - Run headless simulations, load and step scenes, control robots, query state, and select
       supported physics providers through modular APIs.
   * - Alpha 2
     - Sensors and rendering
     - Add visual and physics sensors, RTX rendering, and lightweight visualization
       to the physics foundation.
   * - Alpha 3
     - Full Software-in-the-Loop (SIL) and data generation
     - Add robotics communication bridges, graph-based orchestration, remote
       streaming, and headless synthetic-data workflows.
   * - Alpha 4
     - Authoring and teleoperation
     - Add remote authoring, interaction, animation, capture, and
       teleoperation workflows.
   * - Alpha 5
     - Full user interface workflows
     - Add robot setup, tuning, debugging, asset validation, and application
       tools on the modular runtime.
   * - Alpha 6
     - Full Isaac Sim experience
     - Deliver the supported Isaac Sim features and tools on the modular architecture. Applications
       and automation can find, combine, and validate capabilities.
   * - Isaac Sim 7.0.0
     - Final release
     - Complete release qualification and deliver the feature-complete experience after all alpha
       milestones.

.. _isaacsim-libraries-roadmap-cumulative:

Deployment options by milestone
===============================

Each milestone also supports smaller configurations as distinct deployment options:

* Use the physics foundation for embedded, headless, and test workflows.
* Add sensors and rendering only when they are necessary for a perception workflow.
* Add process boundaries and communication bridges for SIL deployments.
* Add authoring and user interface layers for interactive workflows.
* Compose all layers for the complete Isaac Sim experience.

As each milestone becomes available, use the :ref:`library inventory
<isaacsim-libraries-current-libraries>` and :ref:`Catalog <isaacsim-libraries-catalog>` to
find the available APIs and workflows.
