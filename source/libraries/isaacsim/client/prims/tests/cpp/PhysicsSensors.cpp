// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "TestContext.hpp"

#include <doctest/doctest.h>
#include <isaacsim/client/prims/render/RenderProduct.hpp>
#include <isaacsim/client/prims/sensors/Sensor.hpp>
#include <isaacsim/client/prims/sensors/physics/PhysicsSensor.hpp>
#include <isaacsim/client/prims/sensors/physics/Sensors.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/IStage.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/context/usd/Backend.hpp>
#include <isaacsim/context/usd/UsdContext.hpp>

#include <IsaacSimTest.hpp>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

using namespace isaacsim::client::prims::sensors::physics;
using isaacsim::context::usd::Backend;
namespace array = isaacsim::common::array;
namespace interfaces = isaacsim::common::interfaces;

static_assert(std::is_base_of_v<isaacsim::client::prims::sensors::Sensor, PhysicsSensor>);

TEST_CASE("Physics sensor APIs use packaged schemas without a Python runtime")
{
    for (const auto backend : { Backend::eOpenUsd, Backend::eOvStage })
    {
        auto context = isaacsim::context::usd::makeUsdContext(backend);
        REQUIRE(context->create().hasValue());
        auto contact = ContactSensor::define(context, std::vector<std::string>{ "/A", "/B" });
        CHECK(contact.getTypeName() == std::vector<std::string>{ "IsaacContactSensor", "IsaacContactSensor" });
        auto products = contact.getRenderProducts();
        CHECK(products.paths() == std::vector<std::string>{ "/A/RenderProduct", "/B/RenderProduct" });
        CHECK(products.getCameraPaths() == contact.paths());
        CHECK(contact.getRenderVars().getSourceNames() ==
              std::vector<std::string>{ "ForceMagnitude", "InContact", "ForceMagnitude", "InContact" });
        CHECK(contact.getRenderVars("InContact").paths() ==
              std::vector<std::string>{ "/A/RenderProduct/InContact", "/B/RenderProduct/InContact" });
        auto rayOutputs = RaycastSensor::define(
            context, "/SelectedRays", {}, std::nullopt, { { "PointCloud", { "ObjectId", "Flags", "Coordinates" } } });
        CHECK(std::get<std::vector<std::vector<std::string>>>(rayOutputs.getRenderVars().getAttributeValues("channels")) ==
              std::vector<std::vector<std::string>>{ { "ObjectId", "Flags", "Coordinates" } });
        CHECK_THROWS_AS(
            ContactSensor::define(context, "/Invalid", {}, std::vector<std::string>{ "Time" }), std::invalid_argument);
        auto selectedImu = ImuSensor::define(
            context, "/SelectedImu", {}, std::vector<std::string>{ "Orientation", "CoordinateAcceleration" });
        CHECK(selectedImu.getRenderVars().getDataTypes() == std::vector<std::string>{ "float4", "float3" });
        contact.setThresholds(array::Array(std::vector<float>{ 0.1f, 10.f }));
        CHECK(contact.getThresholds().flatten().get<std::vector<float>>() == std::vector<float>{ 0.1f, 10.f, 0.1f, 10.f });
        contact.setFrameRates(interfaces::RationalRate{ 120, 1 });
        CHECK(test::getFrameRateLanes(contact.getFrameRates()) == std::vector<uint64_t>{ 120, 1, 120, 1 });
        auto imu = ImuSensor::define(context, "/Imu", { "/Products/Imu" });
        CHECK(imu.getTypeName() == std::vector<std::string>{ "IsaacImuSensor" });
        CHECK(imu.getRenderProducts().paths() == std::vector<std::string>{ "/Products/Imu" });
        CHECK(imu.getRenderProducts().getCameraPaths() == imu.paths());
        imu.setFilterWidths(array::Array(std::vector<int32_t>{ 1, 2, 3 }));
        CHECK(imu.getFilterWidths().flatten().get<std::vector<int32_t>>() == std::vector<int32_t>{ 1, 2, 3 });
        CHECK_THROWS_AS(ImuSensor(context, "/A"), std::invalid_argument);
        auto jointState = JointStateSensor::define(context, "/Robot/JointState");
        CHECK(jointState.getTypeName() == std::vector<std::string>{ "IsaacJointStateSensor" });
        CHECK(jointState.getModelSchemas() == std::vector<std::string>{ "IsaacJointStateSensorAPI" });
        CHECK(jointState.getRenderVars().getSourceNames() ==
              std::vector<std::string>{ "Positions", "Velocities", "Efforts" });
        CHECK(jointState.getRenderVars().getDataTypes() == std::vector<std::string>{ "float", "float", "float" });
        CHECK(jointState.getRenderProducts().getCameraPaths() == jointState.paths());
        CHECK_THROWS_AS(JointStateSensor(context, "/A"), std::invalid_argument);
        CHECK_THROWS_AS(ImuSensor(context, "/Robot/JointState"), std::invalid_argument);
        REQUIRE(context->close().hasValue());
        REQUIRE(context
                    ->create(interfaces::SerializedUsd{
                        ISAACSIM_TEST_STAGE_HEADER
                        R"usd(            def OmniSensor "Raycast" (prepend apiSchemas = ["IsaacRaycastSensorAPI"]) {}
            def IsaacContactSensor "LegacyContact" {
                float radius = 0.25
                float sensorPeriod = 999
            }
            def IsaacImuSensor "LegacyImu" {}
            def IsaacRaycastSensor "LegacyRaycast" {}
        )usd",
                        std::nullopt })
                    .hasValue());
        auto rays = RaycastSensor(context, "/Raycast");
        CHECK(rays.getModelSchemas() == std::vector<std::string>{ "IsaacRaycastSensorAPI" });
        CHECK(test::getFrameRateLanes(rays.getFrameRates()) == std::vector<uint64_t>{ 0, 1 });
        CHECK(rays.getRanges().flatten().get<std::vector<float>>() == std::vector<float>{ 0.4f, 100.f });
        auto legacyContact = ContactSensor(context, "/LegacyContact");
        CHECK_THROWS_AS(legacyContact.getRenderProducts(), std::runtime_error);
        CHECK(legacyContact.getTypeName() == std::vector<std::string>{ "IsaacContactSensor" });
        CHECK(legacyContact.getRadii().flatten().get<std::vector<float>>() == std::vector<float>{ 0.25f });
        CHECK(legacyContact.getThresholds().flatten().get<std::vector<float>>() == std::vector<float>{ 0.01f, 100000.f });
        CHECK(test::getFrameRateLanes(legacyContact.getFrameRates()) == std::vector<uint64_t>{ 0, 1 });
        auto legacyImu = ImuSensor(context, "/LegacyImu");
        CHECK(legacyImu.getFilterWidths().flatten().get<std::vector<int32_t>>() == std::vector<int32_t>{ 1, 1, 1 });
        auto legacyRays = RaycastSensor(context, "/LegacyRaycast");
        CHECK(legacyRays.getRanges().flatten().get<std::vector<float>>() == std::vector<float>{ 0.4f, 100.f });
        REQUIRE(context->close().hasValue());
    }
}

namespace
{
class RequiredImu : public PhysicsSensor
{
public:
    RequiredImu(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths)
        : PhysicsSensor(std::move(context),
                        paths,
                        "IsaacImuSensorAPI",
                        {},
                        { "IsaacPhysicsSensorAPI" },
                        { { "SpecificForce", "float3" }, { "AngularVelocity", "float3" } })
    {
    }
};

// A subclass can name a model schema that is not a packaged physics model.
class UnknownModel : public PhysicsSensor
{
public:
    UnknownModel(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths)
        : PhysicsSensor(std::move(context), paths, "IsaacUnknownSensorAPI", {})
    {
    }
};
} // namespace

TEST_CASE("Physics models can require inputs without restricting optional outputs")
{
    for (const auto backend : { Backend::eOpenUsd, Backend::eOvStage })
    {
        auto context = isaacsim::context::usd::makeUsdContext(backend);
        REQUIRE(context->create().hasValue());
        auto sensors = ImuSensor::define(context, std::vector<std::string>{ "/A", "/B" });
        CHECK(RequiredImu(context, sensors.paths()).paths() == sensors.paths());
        CHECK_THROWS_AS(UnknownModel(context, sensors.paths()), std::invalid_argument);
        auto products = sensors.getRenderProducts();
        auto variables = products.getOrderedVarPaths();
        variables.back().erase(variables.back().begin());
        products.setOrderedVarPaths(variables);
        CHECK_THROWS_AS(RequiredImu(context, sensors.paths()), std::invalid_argument);
        // Ordinary IMUs continue to accept optional outputs and legacy assets without products.
        CHECK(ImuSensor(context, sensors.paths()).paths() == sensors.paths());
        REQUIRE(context->close().hasValue());
    }
}
