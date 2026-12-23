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

.. _isaacsim-libraries-concepts-authoring-and-runtime:

=====================
Authoring and runtime
=====================

A stage holds prims and their attributes. Code first authors a stage, then a simulation runs on it.
Authoring ends at the first start of the simulation. From then on, the stage belongs to the run.

.. figure:: ../images/isim_7.0_base_concepts_authoring_runtime.svg
   :alt: Code creates or opens an OpenUSD stage and edits it. Finalize loads the result into
         OVStage. Code can also author an OVStage stage directly or load it from a file or string.
         The simulation runs on that stage.
   :align: center
   :width: 100%

   How a stage moves from authoring to the run.

.. _isaacsim-libraries-concepts-prepare-asset:

Prepare a USD asset
===================

If you already have a USD file, open it directly. You can use
:ref:`isaacsim.storage <isaacsim-storage-library>` to locate an asset root or retrieve
a SimReady asset. For other formats, use the :ref:`isaacsim.asset <isaacsim-asset-library>`
importers to convert files to USD.

.. figure:: ../images/isim_7.0_base_concepts_asset_preparation.svg
   :alt: Open an existing USD asset or import a URDF, MJCF, or heightmap file into USD.
         You can also export an articulated robot to URDF.
   :align: center
   :width: 100%

   You can import or export assets without starting a simulation.

.. _isaacsim-libraries-concepts-scene-and-data-stages:

Two USD runtimes
================

The libraries use two USD runtimes:

* **OpenUSD** for authoring. A ``LocalContext`` that creates or opens its own stage authors it
  through OpenUSD.
* **OVStage** for simulation. ``isaacsim.usd.ovstage`` is a C++ API over OVStage that identifies
  each stage by an integer handle.

.. _isaacsim-libraries-concepts-authoring-and-runtime-loading:

From authoring to runtime
=========================

A stage gets into OVStage in one of these ways:

* ``LocalContext.finalize()`` exports the layer stack of the OpenUSD stage, loads it into an OVStage
  stage, and closes the OpenUSD stage.
* If your application already owns an OVStage stage, use
  ``make_local_context(stage_id, Backend.OVSTAGE)`` to work with it directly.
* ``openStage()`` and ``importStageFromString()`` in C++ load a USD file or string into OVStage.

An OVStage stage cannot be saved. To keep an authored stage, save the OpenUSD stage before
``finalize()``.

.. _isaacsim-libraries-concepts-authoring-and-runtime-rules:

During the run
==============

After the first start, the simulation has exclusive access to the stage, and the stage authoring
functions fail. A participant can still add and remove prim subtrees through its view. Code
outside the simulation reads and writes attribute values through a context, as
:doc:`scene-and-data` explains.

A simulation stage must be Z-up, with ``metersPerUnit = 1`` and ``kilogramsPerUnit = 1``. The
:ref:`simulation stage convention <isaacsim-libraries-conventions-stages>` gives the details.

.. _isaacsim-libraries-concepts-authoring-and-runtime-related:

Related pages
=============

* :doc:`simulation-runtime` explains how a simulation runs its participants.
* :doc:`scene-and-data` explains how code reads and writes data before and during a run, and shows
  an example that authors a stage and loads it into OVStage.
* :ref:`Simulation stage convention <isaacsim-libraries-conventions-stages>` gives the units and axes
  that a simulation stage uses.
