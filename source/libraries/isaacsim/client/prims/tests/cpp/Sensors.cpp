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

#include "../../src/sensors/SensorAuthoring.hpp"
#include "TestContext.hpp"

#include <doctest/doctest.h>
#include <isaacsim/client/prims/Prim.hpp>
#include <isaacsim/client/prims/sensors/Sensor.hpp>
#include <isaacsim/client/prims/sensors/physics/PhysicsSensor.hpp>
#include <isaacsim/client/prims/sensors/physics/Sensors.hpp>
#include <isaacsim/client/prims/sensors/rendered/RenderedSensor.hpp>
#include <isaacsim/client/prims/sensors/rendered/Sensors.hpp>
#include <isaacsim/client/prims/sensors/rendered/StructuredLightSensor.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Functions.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/context/usd/Backend.hpp>
#include <isaacsim/context/usd/UsdContext.hpp>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

using namespace isaacsim::client::prims::sensors::rendered;
using isaacsim::context::usd::Backend;

static_assert(std::is_abstract_v<prims::sensors::Sensor>);
static_assert(std::is_base_of_v<prims::sensors::Sensor, RenderedSensor>);
static_assert(std::is_base_of_v<RenderedSensor, LidarSensor>);
static_assert(std::is_base_of_v<RenderedSensor, RadarSensor>);
static_assert(std::is_base_of_v<RenderedSensor, AcousticSensor>);
static_assert(std::is_base_of_v<RenderedSensor, CameraSensor>);
static_assert(std::is_base_of_v<RenderedSensor, DepthCameraSensor>);
static_assert(std::is_base_of_v<RenderedSensor, StructuredLightSensor>);

namespace
{
// Detects a callable static define(context, paths), which the abstract sensor bases delete.
template <typename T, typename = void>
struct CanDefine : std::false_type
{
};

template <typename T>
struct CanDefine<T,
                 std::void_t<decltype(T::define(std::declval<const std::shared_ptr<interfaces::IContext>&>(),
                                                std::declval<const interfaces::Paths&>()))>> : std::true_type
{
};
} // namespace

static_assert(!CanDefine<prims::sensors::Sensor>::value);
static_assert(!CanDefine<RenderedSensor>::value);
static_assert(!CanDefine<prims::sensors::physics::PhysicsSensor>::value);
static_assert(CanDefine<LidarSensor>::value);
static_assert(CanDefine<prims::sensors::physics::ContactSensor>::value);

namespace
{
namespace physics = isaacsim::client::prims::sensors::physics;

// The provider tokens a sensor batch's render products name.
template <typename SensorT>
std::vector<std::string> providerTokens(const SensorT& sensor)
{
    return std::get<std::vector<std::string>>(sensor.getRenderProducts().getAttributeValues("isaac:sensor:provider"));
}
} // namespace

TEST_CASE("Standalone rendered sensor batches")
{
    for (auto backend : { Backend::eOpenUsd, Backend::eOvStage })
    {
        auto context = isaacsim::context::usd::makeUsdContext(backend);
        REQUIRE(context->create().hasValue());
        auto sensors = LidarSensor::define(context, std::vector<std::string>{ "/A", "/B" });
        prims::sensors::Sensor& sensorBase = sensors;
        RenderedSensor& renderedBase = sensors;
        CHECK(sensorBase.getTypeName() == std::vector<std::string>(2, "OmniLidar"));
        CHECK(renderedBase.getRenderProducts().getCameraPaths() == sensorBase.paths());
        CHECK(sensors.getRenderVars("PointCloud").size() == 2);
        sensorBase.setFrameRates(interfaces::RationalRate{ 30000, 1001 });
        CHECK(test::getFrameRateLanes(sensorBase.getFrameRates()) == std::vector<uint64_t>{ 30000, 1001, 30000, 1001 });
        CHECK(sensorBase.getModelSchemas() == std::vector<std::string>(2, "OmniSensorGenericLidarWpmAPI"));
        auto legacy = LidarSensor::define(context, "/Legacy", {}, "OmniSensorGenericLidarCoreAPI");
        CHECK(legacy.getModelSchemas() == std::vector<std::string>{ "OmniSensorGenericLidarCoreAPI" });
        auto wrapped = LidarSensor(context, sensors.paths());
        CHECK(wrapped.paths() == sensors.paths());
        auto acoustic = AcousticSensor::define(context, "/Acoustic");
        if (backend == Backend::eOpenUsd)
        {
            acoustic.applySensorApi("OmniSensorWpmAcousticSensorMountAPI", "m002");
            acoustic.setConfiguration(
                "omni:sensor:WpmAcoustic:sensorMount:m002:position", array::Array(std::vector<float>{ 1, 2, 3 }));
        }
        else
        {
            acoustic.applyApi("OmniSensorWpmAcousticSensorMountAPI", "m002");
            acoustic.createAttribute("omni:sensor:WpmAcoustic:sensorMount:m002:position", "float3");
            acoustic.setAttributeValues(
                "omni:sensor:WpmAcoustic:sensorMount:m002:position", array::Array(std::vector<float>{ 1, 2, 3 }));
        }
        auto structured =
            StructuredLightSensor::define(context, "/Structured", { "/one.png", "/two.png" }, "/direction.exr");
        structured.setActivePatterns(array::Array(std::vector<int32_t>{ 1 }));
        CHECK(structured.getPatternLights().getVisibilities().flatten().get<std::vector<bool>>() ==
              std::vector<bool>{ false, true });
        CHECK_THROWS_AS(sensors.setFrameRates(interfaces::RationalRate{ 1, 0 }), std::invalid_argument);
        // The provider's cadence is nullopt, not a RationalRate with a zero numerator.
        CHECK_THROWS_AS(sensors.setFrameRates(interfaces::RationalRate{ 0, 1 }), std::invalid_argument);
        CHECK_THROWS_AS(sensors.setFrameRates(
                            std::vector<std::optional<interfaces::RationalRate>>(3, interfaces::RationalRate{ 10, 1 })),
                        std::invalid_argument);
        sensors.setFrameRates(
            std::vector<std::optional<interfaces::RationalRate>>{ interfaces::RationalRate{ 10, 1 }, std::nullopt });
        CHECK(test::getFrameRateLanes(sensors.getFrameRates()) == std::vector<uint64_t>{ 10, 1, 0, 1 });
        CHECK_FALSE(sensors.getFrameRates()[1].has_value());
        sensors.setFrameRates(std::nullopt);
        CHECK(test::getFrameRateLanes(sensors.getFrameRates()) == std::vector<uint64_t>{ 0, 1, 0, 1 });
        // A rate that a double cannot hold exactly is refused rather than rounded.
        CHECK_THROWS_AS(
            sensors.setFrameRates(interfaces::RationalRate{ (uint64_t{ 1 } << 53) + 1, 1 }), std::invalid_argument);
        // define() checks its frame rate before it authors any prim.
        CHECK_THROWS_AS(LidarSensor::define(context, "/BadRate", {}, "OmniSensorGenericLidarWpmAPI", std::nullopt, {},
                                            std::nullopt, std::nullopt, std::nullopt, interfaces::RationalRate{ 0, 1 }),
                        std::invalid_argument);
        CHECK(std::get<0>(prims::Prim::resolvePaths(context, std::vector<std::string>{ "/BadRate" }, false)).empty());
        // So does a lane that a double cannot hold exactly.
        CHECK_THROWS_AS(
            LidarSensor::define(context, "/BigRate", {}, "OmniSensorGenericLidarWpmAPI", std::nullopt, {}, std::nullopt,
                                std::nullopt, std::nullopt, interfaces::RationalRate{ 1, (uint64_t{ 1 } << 53) + 1 }),
            std::invalid_argument);
        CHECK(std::get<0>(prims::Prim::resolvePaths(context, std::vector<std::string>{ "/BigRate" }, false)).empty());
        const auto rated =
            LidarSensor::define(context, "/Rated", {}, "OmniSensorGenericLidarWpmAPI", std::nullopt, {}, std::nullopt,
                                std::nullopt, std::nullopt, interfaces::RationalRate{ 20, 1 });
        CHECK(test::getFrameRateLanes(rated.getFrameRates()) == std::vector<uint64_t>{ 20, 1 });
        // setFrameRates() authors frame rates; setConfiguration() refuses them, whatever the values.
        CHECK_THROWS_AS(sensors.setConfiguration("omni:sensor:frameRate", std::string("24")), std::invalid_argument);
        CHECK_THROWS_AS(sensors.setConfiguration("omni:sensor:frameRate", array::Array(std::vector<double>{ 24, 1 })),
                        std::invalid_argument);
    }
}

TEST_CASE("Final wrapper validation is inside the authoring rollback scope")
{
    for (auto backend : { Backend::eOpenUsd, Backend::eOvStage })
    {
        auto context = isaacsim::context::usd::makeUsdContext(backend);
        REQUIRE(context->create().hasValue());
        const auto existing = LidarSensor::define(context, "/Existing");
        const std::vector<std::string> sensors{ "/NewA", "/NewB" };
        const std::vector<std::string> products{ "/Render/A", "/Render/B" };
        const auto checkCleanup = [&]()
        {
            CHECK(std::get<0>(prims::Prim::resolvePaths(context, sensors)).empty());
            CHECK(std::get<0>(prims::Prim::resolvePaths(context, products)).empty());
            CHECK(LidarSensor(context, existing.paths()).getRenderProducts().getCameraPaths() == existing.paths());
        };

        // Authoring succeeds, but the final sensor constructor must reject the missing API.
        CHECK_THROWS_WITH_AS(
            details::defineSensor<LidarSensor>(
                context, sensors, "OmniLidar", "OmniSensorGenericLidarWpmAPI", products,
                { { "PointCloud", "float3", { "Counts" } } }, std::nullopt, std::nullopt, std::nullopt, std::nullopt,
                [&](const details::AuthoredSensor& rig)
                { prims::Prim(context, rig.sensors.back()).removeApi("OmniSensorGenericLidarWpmAPI"); }),
            "Missing sensor model schema for the OmniLidar prim at '/NewB'", std::invalid_argument);
        checkCleanup();

        // The shared transaction also covers the final physics wrapper validation.
        CHECK_THROWS_AS(prims::sensors::details::defineSensor<prims::sensors::physics::ContactSensor>(
                            context, sensors, "IsaacContactSensor",
                            { "IsaacContactSensorAPI", "IsaacPhysicsSensorAPI", "OmniSensorAPI" }, products,
                            { { "ForceMagnitude", "float", {} } }, std::nullopt, std::nullopt, std::nullopt, std::nullopt,
                            [&](const details::AuthoredSensor& rig)
                            { prims::Prim(context, rig.sensors.back()).applyApi("OmniSensorGenericLidarWpmAPI"); }),
                        std::invalid_argument);
        checkCleanup();
        CHECK(std::get<0>(prims::Prim::resolvePaths(context, "/Render")).empty());

        // Common camera authoring cannot bypass the derived depth-model checks.
        CHECK_THROWS_WITH_AS(
            details::defineSensor<DepthCameraSensor>(context, sensors, "Camera", "OmniSensorAPI", products,
                                                     { { "LdrColor", "color4f", {} } }, std::nullopt, std::nullopt,
                                                     std::nullopt, std::nullopt),
            "Missing required sensor schema: OmniSensorGenericDepthSensorSingleViewAPI", std::invalid_argument);
        checkCleanup();

        // Common camera validation succeeds; the derived constructor rejects the incomplete projectors.
        CHECK_THROWS_WITH_AS(details::defineSensor<StructuredLightSensor>(
                                 context, sensors, "Camera", "OmniSensorAPI", products, { { "LdrColor", "color4f", {} } },
                                 std::nullopt, std::nullopt, std::nullopt, std::nullopt,
                                 [&](const details::AuthoredSensor& rig)
                                 {
                                     for (const auto& path : rig.sensors)
                                     {
                                         REQUIRE(context->definePrim({ path + "/Projector" }, "Xform").hasValue());
                                     }
                                 }),
                             "A projector must contain at least one pattern light: the projector '/NewA/Projector' "
                             "has no RectLight child",
                             std::invalid_argument);
        checkCleanup();

        // Leave an implicitly created parent intact if another child was added during authoring.
        CHECK_THROWS_AS(
            details::defineSensor<LidarSensor>(
                context, sensors, "OmniLidar", "OmniSensorGenericLidarWpmAPI", products,
                { { "PointCloud", "float3", { "Counts" } } }, std::nullopt, std::nullopt, std::nullopt, std::nullopt,
                [&](const details::AuthoredSensor& rig)
                {
                    REQUIRE(context->definePrim({ "/Render/Keep" }, "Xform").hasValue());
                    prims::Prim(context, rig.sensors.back()).removeApi("OmniSensorGenericLidarWpmAPI");
                }),
            std::invalid_argument);
        CHECK(std::get<0>(prims::Prim::resolvePaths(context, "/Render/Keep")) ==
              std::vector<std::string>{ "/Render/Keep" });
        checkCleanup();

        // The same paths can be authored successfully after each failed final validation.
        CHECK(LidarSensor::define(context, sensors, products).getRenderProducts().paths() == products);
    }
}

TEST_CASE("Selected rendered sensor outputs")
{
    for (auto backend : { Backend::eOpenUsd, Backend::eOvStage })
    {
        auto context = isaacsim::context::usd::makeUsdContext(backend);
        REQUIRE(context->create().hasValue());
        auto cameras = CameraSensor::define(context, std::vector<std::string>{ "/A", "/B" }, {}, "OmniSensorAPI",
                                            std::vector<std::string>{ "NormalSD", "HdrColor" });
        CHECK(cameras.getRenderVars().getSourceNames() ==
              std::vector<std::string>{ "NormalSD", "HdrColor", "NormalSD", "HdrColor" });
        auto lidar = LidarSensor::define(context, "/Lidar", {}, "OmniSensorGenericLidarWpmAPI", std::nullopt,
                                         { { "PointCloud", { "Counts", "Coordinates" } } });
        CHECK(std::get<std::vector<std::vector<std::string>>>(lidar.getRenderVars().getAttributeValues("channels")) ==
              std::vector<std::vector<std::string>>{ { "Counts", "Coordinates" } });
        CHECK_THROWS_AS(LidarSensor::define(context, "/Bad", {}, "OmniSensorGenericLidarWpmAPI", std::nullopt,
                                            { { "PointCloud", { "RCS" } } }),
                        std::invalid_argument);
        CHECK(std::get<0>(prims::Prim::resolvePaths(context, "/Bad")).empty());
        auto depth = DepthCameraSensor::define(context, "/Depth", {}, "OmniSensorGenericDepthSensorSingleViewAPI",
                                               std::vector<std::string>{ "DepthSensorDistance" });
        CHECK(depth.getRenderVars().getSourceNames() == std::vector<std::string>{ "Camera3dPositionSD",
                                                                                  "DistanceToImagePlaneSD", "LdrColor",
                                                                                  "DepthSensorDistance" });
        CHECK(AcousticSensor::define(context, "/Acoustic").getRenderVars().getSourceNames() ==
              std::vector<std::string>{ "SignalWays" });
    }
}

namespace
{
// A sensor family can use the shared contract without any RTX product or output APIs.
class TestSensor : public prims::sensors::Sensor
{
public:
    TestSensor(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths)
        : Sensor(std::move(context), paths, "Camera")
    {
    }

    std::vector<std::string> getModelSchemas(const std::optional<array::Array>& indices = std::nullopt) const override
    {
        return std::vector<std::string>(static_cast<size_t>(_resolveIndexedSize(indices)), "OmniSensorAPI");
    }
};
}

TEST_CASE("Common sensor methods do not require a rendered sensor subclass")
{
    for (const auto backend : { Backend::eOpenUsd, Backend::eOvStage })
    {
        auto context = isaacsim::context::usd::makeUsdContext(backend);
        REQUIRE(context->create().hasValue());
        REQUIRE(context->definePrim({ "/A", "/B" }, "Camera").hasValue());
        TestSensor sensor(context, std::vector<std::string>{ "/A", "/B" });
        prims::sensors::Sensor& base = sensor;
        const auto selection = array::Array(std::vector<int64_t>{ 1 });
        CHECK(base.getModelSchemas(selection) == std::vector<std::string>{ "OmniSensorAPI" });
        base.setFrameRates(interfaces::RationalRate{ 24, 1 });
        base.setFrameRates(
            std::vector<std::optional<interfaces::RationalRate>>{ interfaces::RationalRate{ 12, 1 } }, selection);
        CHECK(test::getFrameRateLanes(base.getFrameRates()) == std::vector<uint64_t>{ 24, 1, 12, 1 });
        CHECK(base.getFrameRates(array::Array(std::vector<int64_t>{})).empty());
        // A frame rate authored without two numeric components is reported with the sensor path.
        REQUIRE(context->definePrim({ "/C" }, "Camera").hasValue());
        TestSensor malformed(context, "/C");
        malformed.createAttribute("omni:sensor:frameRate", "double");
        malformed.setAttributeValues("omni:sensor:frameRate", array::Array(std::vector<double>{ 24 }));
        CHECK_THROWS_WITH_AS(malformed.getFrameRates(),
                             "The 'omni:sensor:frameRate' values of the sensors ['/C'] must hold two numeric "
                             "components per sensor",
                             std::runtime_error);
        // A value that is neither a frame rate nor the provider's cadence is reported with the sensor path too.
        REQUIRE(context->definePrim({ "/D" }, "Camera").hasValue());
        TestSensor fractional(context, "/D");
        fractional.createAttribute("omni:sensor:frameRate", "double2");
        fractional.setAttributeValues("omni:sensor:frameRate", array::Array(std::vector<double>{ 29.97, 1 }));
        CHECK_THROWS_WITH_AS(fractional.getFrameRates(),
                             "The 'omni:sensor:frameRate' of the sensor '/D' is (29.97, 1), which is neither a frame "
                             "rate nor the provider's cadence: expected integer lanes of at most 2^53 over a positive "
                             "denominator",
                             std::runtime_error);
        if (backend == Backend::eOpenUsd)
        {
            base.applySensorApi("OmniSensorAPI", std::nullopt, selection);
            CHECK(base.hasApi("OmniSensorAPI").flatten().get<std::vector<bool>>() == std::vector<bool>{ false, true });
        }
        else
        {
            try
            {
                base.applySensorApi("OmniSensorAPI");
                FAIL("Expected unsupported schema applicability inspection");
            }
            catch (const interfaces::StatusError& error)
            {
                CHECK(error.getStatus().code == interfaces::StatusCode::eNotSupported);
            }
        }
    }
}

TEST_CASE("Sensor participant provider, host and enablement on new products")
{
    for (auto backend : { Backend::eOpenUsd, Backend::eOvStage })
    {
        auto context = isaacsim::context::usd::makeUsdContext(backend);
        REQUIRE(context->create().hasValue());
        const auto products = LidarSensor::define(context, std::vector<std::string>{ "/A", "/B" }, {},
                                                  "OmniSensorGenericLidarWpmAPI", std::nullopt, {}, "lite.gl", 2u, false)
                                  .getRenderProducts();
        const auto providers = products.getAttributeValues("isaac:sensor:provider");
        const auto* tokens = std::get_if<std::vector<std::string>>(&providers);
        REQUIRE(tokens != nullptr);
        CHECK(*tokens == std::vector<std::string>(2, "lite.gl"));
        const auto hosts = products.getAttributeValues("isaac:sensor:host");
        const auto* values = std::get_if<array::Array>(&hosts);
        REQUIRE(values != nullptr);
        CHECK(values->flatten().get<std::vector<uint32_t>>() == std::vector<uint32_t>(2, 2));
        const auto enabled = products.getAttributeValues("isaac:sensor:enabled");
        const auto* flags = std::get_if<array::Array>(&enabled);
        REQUIRE(flags != nullptr);
        CHECK(flags->flatten().get<std::vector<bool>>() == std::vector<bool>(2, false));

        // Without a provider, every class's define() names the default one: the RTX renderer's ID for rendered
        // sensors, and the physics provider's token for physics sensors. An explicit nullopt authors no token.
        const std::vector<std::string> rtx{ "full.rtx" };
        const std::vector<std::string> physicsToken{ "physics" };
        CHECK(providerTokens(LidarSensor::define(context, "/DefaultLidar")) == rtx);
        CHECK(providerTokens(RadarSensor::define(context, "/DefaultRadar")) == rtx);
        CHECK(providerTokens(AcousticSensor::define(context, "/DefaultAcoustic")) == rtx);
        CHECK(providerTokens(CameraSensor::define(context, "/DefaultCamera")) == rtx);
        CHECK(providerTokens(DepthCameraSensor::define(context, "/DefaultDepth")) == rtx);
        CHECK(providerTokens(StructuredLightSensor::define(
                  context, "/DefaultStructured", { "/one.png" }, "/direction.exr")) == rtx);
        CHECK(providerTokens(physics::ContactSensor::define(context, "/DefaultContact")) == physicsToken);
        CHECK(providerTokens(physics::ImuSensor::define(context, "/DefaultImu")) == physicsToken);
        CHECK(providerTokens(physics::JointStateSensor::define(context, "/DefaultJointState")) == physicsToken);
        CHECK(providerTokens(physics::RaycastSensor::define(context, "/DefaultRaycast")) == physicsToken);
        const auto untokened =
            CameraSensor::define(context, "/Untokened", {}, "OmniSensorAPI", std::nullopt, {}, std::nullopt)
                .getRenderProducts();
        CHECK_THROWS_AS(untokened.getAttributeValues("isaac:sensor:provider"), interfaces::StatusError);

        // define() applies IsaacSensorPublicationAPI when it authors one of its attributes, and the products'
        // setPublication() does the same for existing sensors, authoring only what it is given.
        CHECK(array::all(products.hasApi("IsaacSensorPublicationAPI")).item<bool>());
        CHECK_FALSE(array::any(untokened.hasApi("IsaacSensorPublicationAPI")).item<bool>());
        untokened.setPublication();
        CHECK_FALSE(array::any(untokened.hasApi("IsaacSensorPublicationAPI")).item<bool>());
        untokened.setPublication("lite.gl", std::nullopt, true);
        CHECK(array::all(untokened.hasApi("IsaacSensorPublicationAPI")).item<bool>());
        CHECK(std::get<std::vector<std::string>>(untokened.getAttributeValues("isaac:sensor:provider")) ==
              std::vector<std::string>{ "lite.gl" });
        CHECK_THROWS_AS(untokened.setPublication(std::nullopt, 1u, std::nullopt, array::Array(std::vector<int64_t>{ 1 })),
                        std::out_of_range);
    }
}
