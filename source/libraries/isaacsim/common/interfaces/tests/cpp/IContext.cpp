// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
// http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <doctest/doctest.h>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/IPrim.hpp>
#include <isaacsim/common/interfaces/ISimulation.hpp>
#include <isaacsim/common/interfaces/ISimulationView.hpp>
#include <isaacsim/common/interfaces/IStage.hpp>

#include <memory>
#include <type_traits>

using namespace isaacsim::common::interfaces;

static_assert(std::is_polymorphic_v<IContext>);
static_assert(std::has_virtual_destructor_v<IContext>);
static_assert(!std::is_base_of_v<IData, IContext>);
static_assert(!std::is_base_of_v<IContext, IStage>);
// Views are contexts, so client APIs accept them; a simulation handles the lifecycle only and is not one.
static_assert(!std::is_base_of_v<IContext, ISimulation>);
static_assert(std::is_base_of_v<IContext, ISimulationView>);

namespace
{

// A context with no capabilities, to check that capabilities are discovered rather than implied.
class EmptyContext final : public IContext
{
};

} // namespace

TEST_SUITE("IContext")
{
    TEST_CASE("a context without capabilities casts to no capability interface")
    {
        const std::shared_ptr<IContext> context = std::make_shared<EmptyContext>();
        CHECK_UNARY(dynamic_cast<IData*>(context.get()) == nullptr);
        CHECK_UNARY(dynamic_cast<IPrim*>(context.get()) == nullptr);
        CHECK_UNARY(dynamic_cast<IStage*>(context.get()) == nullptr);
    }
}
