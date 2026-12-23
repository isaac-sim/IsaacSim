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
#include <isaacsim/common/interfaces/details/Absence.hpp>

#include <string>

using namespace isaacsim::common::interfaces;

TEST_SUITE("isaacsim.common.interfaces.Absence")
{
    TEST_CASE("An absence failure is INVALID_ARGUMENT that names the first absent path and what is absent")
    {
        const auto prim = details::makeAbsent("/World/Missing", details::Absence::ePrim, "no prim");
        CHECK(prim.code == StatusCode::eInvalidArgument);
        CHECK(prim.message == "no prim");
        CHECK(details::isAbsent(prim));
        CHECK(details::getAbsence(prim) == details::Absence::ePrim);
        CHECK(std::get<std::string>(prim.details.at("path")) == "/World/Missing");
        const auto attribute = details::makeAbsent("/World/A", details::Absence::eAttribute, "no value");
        CHECK(details::isAbsent(attribute));
        CHECK(details::getAbsence(attribute) == details::Absence::eAttribute);
    }

    TEST_CASE("Other failures are not absences, including an ordinary INVALID_ARGUMENT and NOT_FOUND")
    {
        for (const auto& status :
             { Status{ StatusCode::eInvalidArgument, "malformed", {} }, Status{ StatusCode::eNotFound, "no prim", {} },
               Status{ StatusCode::eNotFound, "no prim", { { "absent", std::string("prim") } } } })
        {
            CAPTURE(status.message);
            CHECK_FALSE(details::isAbsent(status));
            CHECK_FALSE(details::getAbsence(status).has_value());
        }
    }
}
