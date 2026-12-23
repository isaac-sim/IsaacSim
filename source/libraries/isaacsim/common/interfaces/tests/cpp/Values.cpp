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
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/interfaces/Types.hpp>

#include <optional>
#include <string>
#include <utility>
#include <vector>

using namespace isaacsim::common::array;
using namespace isaacsim::common::interfaces;

TEST_SUITE("Values")
{
    TEST_CASE("String values count one value per entry")
    {
        CHECK_EQ(Values(Values::StringList{ "a", "b" }).getBatchSize(), 2);
        CHECK_EQ(Values(Values::NestedStringList{ { "a", "b" }, {}, { "c" } }).getBatchSize(), 3);
        CHECK_EQ(Values(Values::StringList{}).getBatchSize(), 0);
    }

    TEST_CASE("A braced list of strings is string values")
    {
        const Values values({ "a", "b" });
        CHECK_EQ(std::get<Values::StringList>(values.getStorage()), Values::StringList{ "a", "b" });
    }

    TEST_CASE("Numeric values count the leading dimension, and a scalar as one value")
    {
        CHECK_EQ(Values(Array(1.0)).getBatchSize(), 1);
        CHECK_EQ(Values(Array(std::vector<float>{ 1.f, 2.f, 3.f })).getBatchSize(), 3);
        CHECK_EQ(Values(Array(std::vector<float>{})).getBatchSize(), 0);
        CHECK_EQ(
            Values(Array(std::vector<std::vector<float>>{ { 1.f, 2.f, 3.f }, { 4.f, 5.f, 6.f } })).getBatchSize(), 2);
    }

    TEST_CASE("Multi-array values count the leading dimension of the first array")
    {
        const Values values(Values::ArrayList{ Array(std::vector<std::vector<float>>{ { 1.f }, { 2.f } }),
                                               Array(std::vector<float>{ 3.f, 4.f }) });
        CHECK_EQ(values.getBatchSize(), 2);
        CHECK_EQ(std::get<Values::ArrayList>(values.getStorage()).size(), 2);
        CHECK_EQ(Values(Values::ArrayList{ Array(1.0) }).getBatchSize(), 1);
        CHECK_EQ(Values(Values::ArrayList{}).getBatchSize(), 0);
    }

    TEST_CASE("Storage is readable and writable")
    {
        Values values(Values::StringList{ "a" });
        std::get<Values::StringList>(values.getStorage()).push_back("b");
        const Values& constant = values;
        CHECK_EQ(std::get<Values::StringList>(constant.getStorage()), Values::StringList{ "a", "b" });
    }

    TEST_CASE("The declared type name is optional, copied with the values and independent of storage")
    {
        Values values(Values::StringList{ "a", "b" });
        CHECK_FALSE(values.getTypeName().has_value());

        values.setTypeName("token");
        REQUIRE(values.getTypeName().has_value());
        CHECK_EQ(*values.getTypeName(), "token");
        CHECK_EQ(values.getBatchSize(), 2);

        const Values copy = values;
        values.setTypeName("asset");
        CHECK_EQ(copy.getTypeName(), std::optional<std::string>("token"));

        values.getStorage() = Values::StringList{ "c" };
        CHECK_EQ(values.getTypeName(), std::optional<std::string>("asset"));

        Values moved = std::move(values);
        CHECK_EQ(moved.getTypeName(), std::optional<std::string>("asset"));
        moved.setTypeName(std::nullopt);
        CHECK_FALSE(moved.getTypeName().has_value());

        // Numeric storage that cannot tell its type apart keeps the name it is given.
        Values quaternions(Array(std::vector<std::vector<float>>{ { 0.f, 0.f, 0.f, 1.f } }));
        quaternions.setTypeName("quatf");
        CHECK_EQ(quaternions.getTypeName(), std::optional<std::string>("quatf"));
    }
}
