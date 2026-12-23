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
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>
#include <isaacsim/common/interfaces/details/PhysicsFields.hpp>
#include <isaacsim/common/interfaces/details/QueryAccess.hpp>

#include <map>
#include <optional>
#include <ostream> // IWYU pragma: keep
#include <string>
#include <string_view>
#include <utility>
#include <vector>

using namespace isaacsim::common;
using namespace isaacsim::common::interfaces;

namespace
{

// Serves `physics:mass` for the bodies that author it and counts the `usd-path` reads.
class MassData : public IData
{
public:
    using IData::read;
    std::map<std::string, float> masses;
    std::optional<Status> failure; ///< Returned for any mass read that names this path.
    std::string failing;
    bool flat = true; ///< Whether a bulk read returns one number per body.
    mutable int pathReads = 0;

    Result<Values> read(const Query& paths, std::string_view attribute, std::optional<Timestamp> = std::nullopt) const override
    {
        const auto& listed = *details::QueryAccess::pathList(paths);
        if (attribute == "usd-path")
        {
            ++pathReads;
            return Values(listed);
        }
        std::vector<float> values;
        for (const auto& path : listed)
        {
            if (failure && path == failing)
            {
                return Unexpected(*failure);
            }
            const auto found = masses.find(path);
            if (found == masses.end())
            {
                return Unexpected(details::makeAbsent(path, details::Absence::eAttribute, "No mass"));
            }
            values.push_back(found->second);
            if (!flat)
            {
                values.push_back(found->second);
            }
        }
        return Values(array::Array(std::move(values)));
    }

    Result<void> write(const Query&, std::string_view, Values, std::optional<Timestamp> = std::nullopt) override
    {
        return Unexpected(Status{ StatusCode::eNotSupported, "read-only" });
    }
};

std::vector<float> column(const array::Array& values)
{
    CHECK(values.dtype() == array::Dtype::Float32());
    CHECK(values.ndim() == 2);
    CHECK(values.shape()[1] == 1);
    return values.flatten().get<std::vector<float>>();
}

} // namespace

TEST_SUITE("PhysicsFields")
{
    TEST_CASE("readAuthoredMasses reads authored masses in one call without resolving paths")
    {
        MassData data;
        data.masses = { { "/A", 1.f }, { "/B", 2.f } };
        const auto values = details::readAuthoredMasses(data, Query({ "/B", "/A", "/B" }), "physics:mass");
        REQUIRE(values.hasValue());
        CHECK(column(values.getValue()) == std::vector<float>{ 2.f, 1.f, 2.f });
        CHECK(data.pathReads == 0);
    }

    TEST_CASE("readAuthoredMasses reports zero for each body without an authored mass")
    {
        MassData data;
        data.masses = { { "/B", 2.f } };
        const auto values = details::readAuthoredMasses(data, Query({ "/A", "/B", "/A" }), "physics:mass");
        REQUIRE(values.hasValue());
        CHECK(column(values.getValue()) == std::vector<float>{ 0.f, 2.f, 0.f });
        CHECK(data.pathReads == 1);
        CHECK(details::inverseMass(column(values.getValue()).at(1)) == doctest::Approx(0.5f));
    }

    TEST_CASE("readAuthoredMasses keeps failures other than an absent attribute")
    {
        MassData data;
        data.masses = { { "/A", 1.f } };
        data.failure = Status{ StatusCode::eUnavailable, "busy" };
        SUBCASE("in the bulk read")
        {
            data.failing = "/A";
            const auto values = details::readAuthoredMasses(data, Query({ "/A" }), "physics:mass");
            REQUIRE_FALSE(values.hasValue());
            CHECK(values.getError().code == StatusCode::eUnavailable);
        }
        SUBCASE("in a body's own read after another body was absent")
        {
            // The bulk read stops at the absent /B, so only the separate read of /C reaches the failure.
            data.failing = "/C";
            const auto values = details::readAuthoredMasses(data, Query({ "/A", "/B", "/C" }), "physics:mass");
            REQUIRE_FALSE(values.hasValue());
            CHECK(values.getError().code == StatusCode::eUnavailable);
        }
    }

    TEST_CASE("readAuthoredMasses refuses values that are not one number per body")
    {
        MassData data;
        data.masses = { { "/A", 1.f } };
        data.flat = false;
        const auto values = details::readAuthoredMasses(data, Query({ "/A" }), "physics:density");
        REQUIRE_FALSE(values.hasValue());
        CHECK(values.getError().code == StatusCode::eInvalidArgument);
        CHECK(values.getError().message.find("physics:density") != std::string::npos);
    }
    TEST_CASE("isMaskedArticulationField names an operation between the articulation scope and the masked suffix")
    {
        for (const auto* masked :
             { "articulation:dof-positions:masked", "articulation:dof-limits:masked", "articulation:inv-masses:masked",
               "articulation::masked", "articulation:vendor:field:masked" })
        {
            CAPTURE(masked);
            CHECK(details::isMaskedArticulationField(masked));
        }
        for (const auto* other :
             { "articulation:masked", "articulation:dof-limits", "articulation:dof-limits:masked:shape", ":masked",
               "masked", "rigid-body:x:masked", "custom:masked", "articulation:" })
        {
            CAPTURE(other);
            CHECK_FALSE(details::isMaskedArticulationField(other));
        }
    }

    TEST_CASE("entityScope names the entity scope before a field's first colon, and nothing for other names")
    {
        for (const std::string_view scope :
             { "articulation", "rigid-body", "surface-deformable-body", "volume-deformable-body" })
        {
            const auto name = std::string(scope) + ":field";
            CAPTURE(name);
            CHECK_EQ(details::entityScope(name), scope);
            CHECK_EQ(details::entityScope(name + ":masked"), scope);
        }
        for (const auto* other : { "articulation", "rigid-body", "physics:velocity", "physxArticulation:sleepThreshold",
                                   "articulations:field", "deformable-body:field", ":articulation", "size", "" })
        {
            CAPTURE(other);
            CHECK(details::entityScope(other).empty());
        }
    }

    TEST_CASE("The physics output names, of which only body velocities have an authored type")
    {
        for (const std::string_view name : { "physics:velocity", "physics:angularVelocity",
                                             "articulation:dof-positions", "articulation:dof-velocities",
                                             "articulation:dof-projected-joint-forces", "articulation:root-velocities" })
        {
            CAPTURE(name);
            CHECK(details::isPhysicsOutputName(name));
            CHECK_EQ(details::isDofOutputName(name), name.find(":dof-") != std::string_view::npos);
        }
        CHECK_EQ(details::physicsRowType("physics:velocity"), "vector3f");
        CHECK_EQ(details::physicsRowType("physics:angularVelocity"), "vector3f");
        CHECK(details::physicsRowType("articulation:dof-positions").empty());
        CHECK(details::physicsRowType("articulation:root-velocities").empty());
        // Names that physics only reads or keeps as given, such as joint forces, or that the stage serves, including
        // the dropped accelerations and compensation forces, and near misses, keep their own names.
        for (const std::string_view name :
             { "", "physics:velocities", "physics:mass", "rigid-body:transforms", "rigid-body:velocities",
               "articulation:dof-actuation-forces", "articulation:dof-position-targets",
               "articulation:dof-velocity-targets", "accelerations", "articulation:gravity-compensation-forces",
               "articulation:coriolis-and-centrifugal-compensation-forces", "articulation:root-transforms",
               "Physics:velocity" })
        {
            CAPTURE(name);
            CHECK_FALSE(details::isPhysicsOutputName(name));
            CHECK_FALSE(details::isDofOutputName(name));
        }
    }
}
