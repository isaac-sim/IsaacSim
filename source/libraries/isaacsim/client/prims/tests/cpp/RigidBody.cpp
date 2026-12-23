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

#include "TestContext.hpp"

#include <doctest/doctest.h>
#include <isaacsim/client/prims/physics/Articulation.hpp>
#include <isaacsim/client/prims/physics/ColliderBody.hpp>
#include <isaacsim/client/prims/physics/RigidBody.hpp>
#include <isaacsim/client/stage/Stage.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/QueryAccess.hpp>

#include <IsaacSimTest.hpp>
#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

using namespace isaacsim::client::prims::physics;

namespace
{

// The referenced articulation ('ant.usda') is composed of 8 revolute joints (all of them DOFs) and 9 links.
constexpr size_t g_kAntDofCount = 8;
constexpr size_t g_kAntLinkCount = 9;

std::string getAntPath()
{
    return isaacsim::common::test::resolveResourcePath("isaacsim.client.prims", "ant.usda");
}

std::vector<bool> getFlags(const array::Array& flags)
{
    return flags.flatten().get<std::vector<bool>>();
}

// A data-only context that stores each prim's velocities and records paired and individual velocity writes.
class VelocityContext final : public interfaces::IContext, public interfaces::IData
{
public:
    using Rows = std::map<std::string, std::vector<float>>;

    interfaces::Result<interfaces::Values> read(const interfaces::Query& query,
                                                std::string_view name,
                                                std::optional<interfaces::Timestamp>) const override
    {
        const auto& paths = _listed(query);
        if (name == "usd-prim-type")
        {
            return interfaces::Values(interfaces::Values::StringList(paths.size(), "Cube"));
        }
        return interfaces::Values(_gather(paths, name));
    }

    interfaces::Result<void> write(const interfaces::Query& query,
                                   std::string_view name,
                                   interfaces::Values values,
                                   std::optional<interfaces::Timestamp>) override
    {
        singleWrites.emplace_back(name);
        _scatter(_listed(query), name, std::get<array::Array>(values.getStorage()));
        return {};
    }

    interfaces::Result<std::vector<interfaces::Values>> readBatch(const interfaces::Query& query,
                                                                  const std::vector<std::string>& names,
                                                                  std::optional<interfaces::Timestamp>) const override
    {
        CHECK(names == std::vector<std::string>{ "physics:velocity", "physics:angularVelocity" });
        const auto& paths = _listed(query);
        // A dense batch, like a context's, takes each prim once.
        CHECK(interfaces::details::QueryAccess::hasDistinctNames(paths));
        batchReads.push_back(paths);
        return std::vector<interfaces::Values>{ _gather(paths, names[0]), _gather(paths, names[1]) };
    }

    interfaces::Result<void> writeBatch(const std::vector<interfaces::AttributeWrite>& writes,
                                        std::optional<interfaces::Timestamp>) override
    {
        if (batchFailure)
        {
            return interfaces::Unexpected(*batchFailure);
        }
        std::vector<std::string> fields;
        for (const auto& field : writes)
        {
            fields.push_back(field.attribute);
            _scatter(_listed(field.paths), field.attribute, std::get<array::Array>(field.values.getStorage()));
        }
        batches.push_back(std::move(fields));
        return {};
    }

    std::optional<interfaces::Status> batchFailure;
    std::vector<std::string> singleWrites;
    std::vector<std::vector<std::string>> batches;
    mutable std::vector<std::vector<std::string>> batchReads;
    Rows linear;
    Rows angular;

private:
    static const std::vector<std::string>& _listed(const interfaces::Query& query)
    {
        const auto* paths = interfaces::details::QueryAccess::pathList(query);
        REQUIRE(paths != nullptr);
        return *paths;
    }

    const Rows& _field(std::string_view name) const
    {
        CHECK((name == "physics:velocity" || name == "physics:angularVelocity"));
        return name == "physics:velocity" ? linear : angular;
    }

    array::Array _gather(const std::vector<std::string>& paths, std::string_view name) const
    {
        std::vector<float> cells;
        for (const auto& path : paths)
        {
            const auto& row = _field(name).at(path);
            cells.insert(cells.end(), row.begin(), row.end());
        }
        return array::Array(std::move(cells)).reshape({ paths.size(), 3 });
    }

    void _scatter(const std::vector<std::string>& paths, std::string_view name, const array::Array& values)
    {
        CHECK((name == "physics:velocity" || name == "physics:angularVelocity"));
        auto& rows = name == "physics:velocity" ? linear : angular;
        const auto cells = values.toDtype(array::Dtype::Float32()).flatten().get<std::vector<float>>();
        REQUIRE(cells.size() == paths.size() * 3);
        for (size_t i = 0; i < paths.size(); ++i)
        {
            rows[paths[i]] = std::vector<float>(cells.begin() + static_cast<std::ptrdiff_t>(i * 3),
                                                cells.begin() + static_cast<std::ptrdiff_t>(i * 3 + 3));
        }
    }
};

} // namespace

TEST_SUITE("RigidBody")
{
    TEST_CASE("Velocity reads and writes use the fields supplied by a data-only context")
    {
        const auto context = std::make_shared<VelocityContext>();
        RigidBody body(context, "/A");
        const auto linear = array::Array(std::vector<float>{ 1, 2, 3 }).reshape({ 1, 3 });
        const auto angular = array::Array(std::vector<float>{ 4, 5, 6 }).reshape({ 1, 3 });
        body.setVelocities(linear, angular);
        body.setVelocities(std::nullopt, linear);
        CHECK(context->batches == std::vector<std::vector<std::string>>{
                                      { "physics:velocity", "physics:angularVelocity" }, { "physics:angularVelocity" } });
        CHECK(context->singleWrites.empty());
        const auto& degrees = context->angular.at("/A");
        REQUIRE(degrees.size() == 3);
        CHECK(degrees[0] == doctest::Approx(57.2957795));
        CHECK(degrees[1] == doctest::Approx(114.591559));
        CHECK(degrees[2] == doctest::Approx(171.887339));

        context->angular["/A"] = { 0, 90, -180 };
        auto [first, second] = body.getVelocities();
        CHECK(first.flatten().get<std::vector<float>>() == std::vector<float>{ 1, 2, 3 });
        const auto radians = second.flatten().get<std::vector<float>>();
        REQUIRE(radians.size() == 3);
        CHECK(radians[0] == 0.0f);
        CHECK(radians[1] == doctest::Approx(1.57079633));
        CHECK(radians[2] == doctest::Approx(-3.14159265));
    }

    TEST_CASE("Paired velocity reads keep each body's row for reordered and repeated indices")
    {
        const auto context = std::make_shared<VelocityContext>();
        RigidBody bodies(context, std::vector<std::string>{ "/A", "/B", "/C" });
        const auto linear = array::Array(std::vector<float>{ 1, 1, 1, 2, 2, 2, 3, 3, 3 }).reshape({ 3, 3 });
        const auto angular = array::Array(std::vector<float>{ 0, 0, 0, 90, 0, 0, 0, 180, 0 }).reshape({ 3, 3 });
        // The client stores radians as degrees and converts them back on read.
        bodies.setVelocities(linear, angular * 0.0174532925f);
        // Write a reordered selection: /C then /A.
        bodies.setVelocities(array::Array(std::vector<float>{ 30, 30, 30, 10, 10, 10 }).reshape({ 2, 3 }), std::nullopt,
                             array::Array(std::vector<int64_t>{ 2, 0 }));
        CHECK(context->linear.at("/A") == std::vector<float>{ 10, 10, 10 });
        CHECK(context->linear.at("/B") == std::vector<float>{ 2, 2, 2 });
        CHECK(context->linear.at("/C") == std::vector<float>{ 30, 30, 30 });

        auto [lin, ang] = bodies.getVelocities(array::Array(std::vector<int64_t>{ 2, 0, 2, 1 }));
        CHECK(context->batchReads.back() == std::vector<std::string>{ "/C", "/A", "/B" });
        CHECK(lin.shape() == array::Shape({ 4, 3 }));
        CHECK(lin.flatten().get<std::vector<float>>() ==
              std::vector<float>{ 30, 30, 30, 10, 10, 10, 30, 30, 30, 2, 2, 2 });
        const auto radians = ang.flatten().get<std::vector<float>>();
        REQUIRE(radians.size() == 12);
        CHECK(radians[1] == doctest::Approx(3.14159265));
        CHECK(radians[3] == doctest::Approx(0.0));
        CHECK(radians[7] == doctest::Approx(3.14159265));
        CHECK(radians[9] == doctest::Approx(1.57079633));
        CHECK(context->singleWrites.empty());
    }

    TEST_CASE("Paired velocities retry separately only when the context permits it")
    {
        const auto context = std::make_shared<VelocityContext>();
        RigidBody body(context, "/A");
        const auto velocity = array::Array(std::vector<float>{ 1, 2, 3 });
        context->batchFailure = interfaces::Status{ interfaces::StatusCode::eNotSupported, "Setter refused" };
        CHECK(test::getThrownCode([&] { body.setVelocities(velocity, velocity); }) ==
              interfaces::StatusCode::eNotSupported);
        CHECK(context->singleWrites.empty());

        context->batchFailure = interfaces::details::allowScalarFallback(*context->batchFailure);
        body.setVelocities(velocity, velocity);
        CHECK(context->singleWrites == std::vector<std::string>{ "physics:velocity", "physics:angularVelocity" });
    }

    TEST_CASE("RigidBody::context")
    {
        const auto context = test::makeTestContext();
        isaacsim::client::stage::Stage stage(context);
        stage.definePrim("/World/Cube", "Cube");

        CHECK_EQ(RigidBody(context, "/World/Cube").getContext(), context);
        CHECK_EQ(RigidBody::apply(context, "/World/Cube").getContext(), context);
        CHECK_EQ(ColliderBody::apply(context, "/World/Cube").getContext(), context);

        stage.addReference(
            isaacsim::common::test::resolveResourcePath("isaacsim.client.prims", "ant.usda"), "/World/Ant");
        CHECK_EQ(Articulation(context, "/World/Ant").getContext(), context);
        CHECK_EQ(Articulation::apply(context, "/World/Ant").getContext(), context);
        // A wrapper selects at least one prim, so its metadata always has a row to read.
        CHECK_THROWS_AS(Articulation(context, std::vector<std::string>{}), std::runtime_error);

        stage.closeStage();
    }

    TEST_CASE("RigidBody::context (null context throws)")
    {
        const std::shared_ptr<interfaces::IContext> missing;
        CHECK_THROWS_AS(RigidBody(missing, "/World/Cube"), std::invalid_argument);
        CHECK_THROWS_AS(RigidBody::apply(missing, "/World/Cube"), std::invalid_argument);
        CHECK_THROWS_AS(ColliderBody(missing, "/World/Cube"), std::invalid_argument);
        CHECK_THROWS_AS(ColliderBody::apply(missing, "/World/Cube"), std::invalid_argument);
        CHECK_THROWS_AS(Articulation(missing, "/World/Ant"), std::invalid_argument);
        CHECK_THROWS_AS(Articulation::apply(missing, "/World/Ant"), std::invalid_argument);
    }

    TEST_CASE("RigidBody | ColliderBody | Articulation (engine-only methods over a stage)")
    {
        const auto context = test::makeTestContext();
        isaacsim::client::stage::Stage stage(context);
        stage.definePrim("/World/Cube", "Cube");
        stage.addReference(getAntPath(), "/World/Ant");

        const RigidBody rigidBody = RigidBody::apply(context, "/World/Cube");
        CHECK_THROWS_AS(rigidBody.getAccelerations(), interfaces::StatusError);
        CHECK_THROWS_AS(rigidBody.setVelocities(), std::invalid_argument);
        CHECK_THROWS_AS(ColliderBody::apply(context, "/World/Cube").setOffsets(), std::invalid_argument);

        const Articulation articulation(context, "/World/Ant");
        CHECK_THROWS_AS(articulation.getDofPositions(), interfaces::StatusError);
        CHECK_THROWS_AS(articulation.setDofLimits(), std::invalid_argument);
        stage.closeStage();
    }

    TEST_CASE("RigidBody::apply | ColliderBody::apply")
    {
        auto backend = GENERATE(test::Backend::eOpenUsd, test::Backend::eOvStage);
        CAPTURE(test::getBackendName(backend));

        const auto context = test::makeTestContext(backend);
        isaacsim::client::stage::Stage stage(context);
        stage.definePrim("/World/Cube_0", "Cube");
        stage.definePrim("/World/Cube_1", "Cube");

        // Missing prims are not wrapped
        CHECK_THROWS_AS(RigidBody(context, "/World/Missing"), std::runtime_error);
        CHECK_THROWS_AS(ColliderBody(context, "/World/Missing"), std::runtime_error);

        const RigidBody rigidBodies = RigidBody::apply(context, "/World/Cube_.*");
        CHECK_EQ(rigidBodies.paths(), (std::vector<std::string>{ "/World/Cube_0", "/World/Cube_1" }));
        for (const char* schemaType : { "PhysicsRigidBodyAPI", "PhysicsMassAPI", "PhysxRigidBodyAPI" })
        {
            CAPTURE(schemaType);
            CHECK_EQ(getFlags(rigidBodies.hasApi(schemaType)), (std::vector<bool>{ true, true }));
        }

        const ColliderBody colliderBodies = ColliderBody::apply(context, "/World/Cube_0");
        for (const char* schemaType : { "PhysicsCollisionAPI", "PhysicsMeshCollisionAPI", "PhysxCollisionAPI" })
        {
            CAPTURE(schemaType);
            CHECK_EQ(getFlags(colliderBodies.hasApi(schemaType)), (std::vector<bool>{ true }));
        }

        stage.closeStage();
    }

    TEST_CASE("RigidBody::setMasses | getMasses")
    {
        const auto context = test::makeTestContext();
        isaacsim::client::stage::Stage stage(context);
        stage.definePrim("/World/Cube_0", "Cube");
        stage.definePrim("/World/Cube_1", "Cube");

        RigidBody rigidBodies = RigidBody::apply(context, "/World/Cube_.*", array::Array(std::vector<float>{ 2.0f }));
        CHECK_EQ(rigidBodies.getMasses().flatten().get<std::vector<double>>(), (std::vector<double>{ 2.0, 2.0 }));
        rigidBodies.setMasses(array::Array(std::vector<float>{ 4.0f }), array::Array(std::vector<int64_t>{ 1 }));
        CHECK_EQ(rigidBodies.getMasses().flatten().get<std::vector<double>>(), (std::vector<double>{ 2.0, 4.0 }));

        stage.closeStage();
    }
}

TEST_SUITE("Articulation")
{
    TEST_CASE("Articulation")
    {
        SUBCASE("referenced articulation")
        {
            const auto context = test::makeTestContext();
            isaacsim::client::stage::Stage stage(context);
            stage.addReference(getAntPath(), "/World/Ant_0");
            stage.addReference(getAntPath(), "/World/Ant_1");

            const Articulation articulations(context, "/World/Ant_.*");
            CHECK_EQ(articulations.size(), 2u);
            CHECK_EQ(articulations.numDofs(), g_kAntDofCount);
            CHECK_EQ(articulations.numJoints(), g_kAntDofCount);
            CHECK_EQ(articulations.numLinks(), g_kAntLinkCount);
            stage.closeStage();
        }

        SUBCASE("opened articulation")
        {
            isaacsim::client::stage::Stage stage(test::openTestContext(getAntPath()));
            const Articulation articulation(stage.getContext(), "/Ant");
            CHECK_EQ(articulation.numDofs(), g_kAntDofCount);
            CHECK_EQ(articulation.numJoints(), g_kAntDofCount);
            CHECK_EQ(articulation.numLinks(), g_kAntLinkCount);
            stage.closeStage();
        }

        SUBCASE("a prim without articulation root throws")
        {
            const auto context = test::makeTestContext();
            isaacsim::client::stage::Stage stage(context);
            stage.definePrim("/World/Xform", "Xform");
            CHECK_THROWS_AS(Articulation(context, "/World/Xform"), isaacsim::common::interfaces::StatusError);
            stage.closeStage();
        }
    }
}
