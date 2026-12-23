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

.. _isaacsim-context-local-api-cpp:

=========
C++ guide
=========

.. isaacsim-libraries-api-guide-start

Include ``isaacsim/context/local/LocalContext.hpp``. Link
``isaacsim::context-local``. All declarations are in the
``isaacsim::context::local`` namespace.

.. code-block:: cpp

    #include <isaacsim/context/local/LocalContext.hpp>

    using namespace isaacsim::context::local;

    auto context = makeLocalContext();
    // Each call returns a Result; getValue() throws StatusError for a failure.
    context->create().getValue();
    context->definePrim(std::vector<std::string>{ "/World" }, "Xform").getValue();
    context->definePrim(std::vector<std::string>{ "/World/Cube" }, "Cube").getValue();
    // Apply the physics schemas to /World/Cube, then enter the simulation phase.
    context->finalize().getValue();
    // Initialize the physics manager with context->getStagePointer() and context->getStageId(), then step it.
    auto transforms = context->read(std::vector<std::string>{ "/World/Cube" }, "transforms");

``getSchemaAttributes()`` and ``canApplyApiSchema()`` inspect the OpenUSD schema registry in both
phases, as OVStage has none.

To use a stage that another owner opened, such as a ``usd::UsdContext``, pass its identifier and
backend to the borrowing overload. It returns ``StatusCode::eNotFound`` if no open stage of that
backend has the identifier. A borrowed OVStage stage starts the simulation phase. The context only
detaches a borrowed stage, so the owner keeps it open while the context uses it.

.. code-block:: cpp

    #include <isaacsim/context/local/LocalContext.hpp>
    #include <isaacsim/context/usd/UsdContext.hpp>

    namespace usd = isaacsim::context::usd;
    using namespace isaacsim::context::local;

    auto owner = usd::makeUsdContext(usd::Backend::eOvStage);
    owner->create().getValue();
    auto borrowed = makeLocalContext(owner->getStageId(), usd::Backend::eOvStage);
    if (borrowed)
    {
        auto context = borrowed.getValue(); // context->isSimulating() is true
    }

The C++ example is :ref:`Borrow an open stage <isaacsim-libraries-example-context.borrowed_stage.cpp>`.
