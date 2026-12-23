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

.. _isaacsim-client-stage-api-cpp:

=========
C++ guide
=========

.. isaacsim-libraries-api-guide-start

All declarations are in the ``isaacsim::client::stage`` namespace. Link ``isaacsim::client-stage`` and,
when creating a local stage as below, ``isaacsim::context-usd``.

.. code-block:: cpp

    #include <isaacsim/client/stage/Stage.hpp>
    #include <isaacsim/client/utils/Context.hpp>
    #include <isaacsim/context/usd/UsdContext.hpp>
    #include <iostream>

    using isaacsim::client::stage::Stage;

    auto context = isaacsim::context::usd::makeUsdContext();
    isaacsim::client::utils::take(context->create()); // throws StatusError on failure

.. _isaacsim-client-stage-api-cpp-stage:

Stage
=====

``Stage`` is a view with scene-level operations on the stage of a context. It takes a non-null
simulation context (``std::shared_ptr<isaacsim::common::interfaces::IContext>``) and
throws ``std::invalid_argument`` for a null one. It does not own the stage and does not create or
open one. First, create the stage through the context implementation. For prim edits, use
a context that implements ``IPrim``. For stage metadata, references, and save operations, use a
context that implements ``IStage``. Other contexts throw a ``StatusError`` with
``StatusCode::eNotSupported``. The edit, save, and close operations return nothing, and every operation throws a
``StatusError`` on failure:

.. code-block:: cpp

    Stage stage(context);
    stage.definePrim("/World", "Xform");
    stage.addReference("/path/to/robot.usd", "/World/Robot");
    stage.saveStage("/tmp/scene.usda");

``exportStageToString`` serializes the stage as a USDA string without access to the filesystem:

.. code-block:: cpp

    std::string usda = stage.exportStageToString();

``generateStringRepresentation`` returns a human-readable summary of the stage hierarchy (``"tree"``
or ``"list"`` mode):

.. code-block:: cpp

    std::cout << stage.generateStringRepresentation("tree");

You can read and write stage metadata (up-axis, units, time codes) at any time. Units and time
codes are passed as ``double``; the context decides the precision it stores. Simulation stages are
Z-up, in meters and kilograms, so the ``isaacsim.context`` contexts refuse other up axes and units
(see :ref:`isaacsim-libraries-conventions`):

.. code-block:: cpp

    stage.setUpAxis("Z");
    stage.setUnits(/*metersPerUnit=*/1.0, /*kilogramsPerUnit=*/1.0);
    auto [metersPerUnit, kilogramsPerUnit] = stage.getUnits();
    auto [start, end, fps] = stage.getTimeCode();

``closeStage`` closes the context's stage and releases its resources. The context can create a
stage again:

.. code-block:: cpp

    stage.closeStage();
