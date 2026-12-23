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
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/IRunBoundData.hpp>

#include <string>

using namespace isaacsim::common::interfaces;

TEST_SUITE("isaacsim.common.interfaces.IRunBoundData")
{
    TEST_CASE("A refusal for a retired run is PRECONDITION_FAILED with its detail, which only it carries")
    {
        const auto refused = details::makeRunRetired("The simulation is closed");
        CHECK(refused.code == StatusCode::ePreconditionFailed);
        CHECK_EQ(refused.message, "The simulation is closed");
        CHECK(details::isRunRetired(refused));
        CHECK_FALSE(details::isRunRetired(Status{ StatusCode::ePreconditionFailed, "The simulation is closed", {} }));
        auto cleared = refused;
        cleared.details[std::string(details::g_kRunRetiredDetail)] = false;
        CHECK_FALSE(details::isRunRetired(cleared));
    }
}
