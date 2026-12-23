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

.. _isaacsim-libraries-concepts:

========
Concepts
========

Start with the :doc:`architecture diagram <architecture>` for an overview. To see how
the parts work together, follow the :doc:`falling cube tutorial </tutorials/falling-cube-workflow>`.
The :doc:`glossary` defines the terms used in these guides.

Set up a simulation
===================

* :doc:`authoring-and-runtime` describes how to prepare a stage and start a simulation.
* :doc:`scene-and-data` shows how to read and write data before and during a run.

Run and observe the simulation
==============================

* :doc:`simulation-runtime` explains when participants run and how simulation time advances.
* :doc:`engines-and-providers` describes how participants use physics engines, renderers,
  and sensor providers.

Connect another application
===========================

* :doc:`processes-and-deployment` explains how to access and control a simulation from
  another process.
* :doc:`viewers` compares an embedded viewer with the app host.

.. toctree::
   :hidden:
   :maxdepth: 1

   architecture
   authoring-and-runtime
   scene-and-data
   simulation-runtime
   engines-and-providers
   processes-and-deployment
   viewers
   glossary
