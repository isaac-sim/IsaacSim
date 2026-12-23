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

/**
 * @file
 * @brief Tests how the IMU sensor reads its rigid body over a PhysicsContext with a registered test engine that serves
 * float32 data.
 */

#include "isaacsim/common/interfaces/IContext.hpp"
#include "isaacsim/common/interfaces/IData.hpp"
#include "isaacsim/common/interfaces/IPrim.hpp"
#include "isaacsim/sensors/models/RigidBodyState.hpp"

#include <doctest/doctest.h>
#include <isaacsim/client/prims/Xform.hpp>
#include <isaacsim/client/prims/physics_scenes/PhysicsScene.hpp>
#include <isaacsim/client/prims/sensors/physics/Sensors.hpp>
#include <isaacsim/client/stage/Stage.hpp>
#include <isaacsim/client/utils/Context.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>
#include <isaacsim/context/local/LocalContext.hpp>
#include <isaacsim/context/physics/PhysicsContext.hpp>
#include <isaacsim/physics/manager/EntityView.hpp>
#include <isaacsim/physics/manager/PhysicsManager.hpp>
#include <isaacsim/physics/registration/Metadata.hpp>
#include <isaacsim/physics/registration/Physics.hpp>
#include <isaacsim/physics/registration/TensorRegistry.hpp>
#include <isaacsim/physics/registration/TensorSpecification.hpp>
#include <isaacsim/physics/registration/simulator/Simulator.hpp>
#include <isaacsim/sensors/interfaces/Sensor.hpp>
#include <isaacsim/sensors/models/imu/ImuModel.hpp>
#include <isaacsim/sensors/models/imu/NoisyImuModel.hpp>
#include <isaacsim/sensors/physics/sensor/imu/ImuSensor.hpp>

#include <cstddef>
#include <cstdint>
#include <exception>
#include <memory>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

using namespace isaacsim::sensors::physics::sensor;
using namespace isaacsim::sensors::interfaces;
using namespace isaacsim::sensors::models;

using isaacsim::common::interfaces::Duration;
using isaacsim::common::interfaces::StatusCode;
using isaacsim::common::interfaces::StatusError;
namespace
{

namespace array = isaacsim::common::array;
namespace manager = isaacsim::physics::manager;
namespace registration = isaacsim::physics::registration;

const std::string g_kEngine = "sensors-sensor-engine-test";

/** The number of a body: /World/A is 1, /World/B is 2, and so on. Each body's data depends on its number. */
float numberOf(const std::string& path)
{
    return static_cast<float>(path.back() - 'A' + 1);
}

array::Array floats(std::vector<float> values, int64_t rows, int64_t columns)
{
    return array::Array(std::move(values)).reshape(array::Shape({ rows, columns }));
}

/** How the test engine serves accelerations. */
enum class Accelerations
{
    eReported, ///< Served.
    eAbsent, ///< Not registered.
    eUnsupported, ///< Registered as unsupported, as Newton does with a solver that does not report them.
    eMisshaped, ///< Served with one column too few.
};

/** Rigid bodies with float32 data. The data of each entity follows its path, in the order of the paths. */
class EngineRigidBodies : public manager::EntityView
{
public:
    EngineRigidBodies(std::vector<std::string> paths, Accelerations served) : EntityView(std::move(paths))
    {
        const auto count = static_cast<int64_t>(getPrimPathPatterns().size());
        setEntityCount(count);
        std::vector<float> transforms, velocities, accelerations;
        for (const std::string& path : getPrimPathPatterns())
        {
            const float n = numberOf(path);
            transforms.insert(transforms.end(), { n, 2 * n, 3 * n, 0.5f, 0.5f, 0.5f, 0.5f });
            velocities.insert(velocities.end(), { n, 0.f, 0.f, 0.f, 0.5f * n, 0.f });
            accelerations.insert(accelerations.end(), { 0.f, 0.f, -n, 0.f, 0.f, 0.25f * n });
        }
        _add("transforms", floats(std::move(transforms), count, 7));
        _add("velocities", floats(std::move(velocities), count, 6));
        if (served == Accelerations::eReported || served == Accelerations::eUnsupported)
        {
            _add("accelerations", floats(std::move(accelerations), count, 6), served == Accelerations::eReported);
        }
        else if (served == Accelerations::eMisshaped)
        {
            _add("accelerations", floats(std::vector<float>(static_cast<std::size_t>(count * 5), 0.f), count, 5));
        }
        registerMetadata("num-shapes", [] { return registration::Metadata(int64_t{ 1 }); });
    }

private:
    void _add(const std::string& name, array::Array data, bool supports = true)
    {
        registration::TensorSpecification specification;
        specification.dtype = data.dtype();
        specification.shapeHint = data.shape().shape();
        specification.supports = supports;
        registerImplementation(
            name, manager::GetImplementationFunction([data](const auto&, const auto&) { return data.copy(); }),
            specification);
    }
};

/** Registers the test engine, with its rigid bodies, as the active engine. Unregisters it on destruction. */
struct Engine
{
    explicit Engine(Accelerations served = Accelerations::eReported)
    {
        registration::TensorRegistry::getInstance().registerEntity(
            g_kEngine, "rigid-body",
            [served](const std::vector<std::string>& paths, const std::optional<registration::EntityOptions>&)
            { return std::make_shared<EngineRigidBodies>(paths, served); });
        registration::TensorRegistry::getInstance().registerEntityTypeResolver(
            g_kEngine, [](const std::vector<std::string>&) { return std::vector<std::string>{ "rigid-body" }; });
        registration::SimulationBackend simulation;
        simulation.simulationFunctions.initialize = [](void*, const char*) { return true; };
        simulation.simulationFunctions.close = [] { return true; };
        simulation.simulationFunctions.hasAttachedStage = [] { return false; };
        simulation.simulationFunctions.getAttachedStage = []() -> int64_t { return 0; };
        simulationId = registration::registerSimulation(simulation, g_kEngine);
        REQUIRE(manager::PhysicsManager::getInstance().switchPhysicsEngine(g_kEngine));
    }

    ~Engine()
    {
        registration::unregisterSimulation(simulationId);
        registration::TensorRegistry::getInstance().unregisterEntityTypeResolver(g_kEngine);
        registration::TensorRegistry::getInstance().unregisterEntity(g_kEngine, "rigid-body");
    }

    registration::SimulationId simulationId;
};

std::unique_ptr<Sensor> makeSensor(const std::shared_ptr<isaacsim::common::interfaces::IContext>& context,
                                   const std::string& path)
{
    static const Imu s_kModel(vec3(0.0, 0.0, 0.0));
    return s_kModel.create(context, SensorSpec{ "/Render/Product", { path } });
}

std::vector<double> tensorOf(const Sample& sample, const std::string& name)
{
    for (const SampleTensor& tensor : sample.tensors)
    {
        if (tensor.name == name)
        {
            return tensor.values.get<std::vector<double>>();
        }
    }
    FAIL("the sample has no tensor named " << name);
    return {};
}


/**
 * A stage that follows the convention, Z up in meters, with an IMU on /World/A and the given number of PhysicsScenes,
 * none of which authors a gravity.
 */
std::shared_ptr<isaacsim::context::local::LocalContext> makeStage(std::size_t scenes)
{
    namespace prims = isaacsim::client::prims;
    const auto context = isaacsim::context::local::makeLocalContext();
    REQUIRE(context->create().hasValue());
    isaacsim::client::stage::Stage stage(context);
    stage.setUpAxis("Z");
    stage.setUnits(1.0, 1.0);
    prims::Xform::define(context, std::vector<std::string>{ "/World", "/World/A" });
    for (std::size_t scene = 0; scene < scenes; ++scene)
    {
        prims::physics_scenes::PhysicsScene::define(context, { "/World/PhysicsScene" + std::to_string(scene) });
    }
    prims::sensors::physics::ImuSensor::define(context, { "/World/A/Imu" });
    REQUIRE(context->finalize().hasValue());
    return context;
}

/**
 * A context that serves another one, except that its reads of the named attributes fail: with eInternalError, as a
 * context whose transport fails would, or with the given failure.
 */
class FailingReads final : public isaacsim::common::interfaces::IContext,
                           public isaacsim::common::interfaces::IData,
                           public isaacsim::common::interfaces::IPrim
{
    using AttributeConnections = isaacsim::common::interfaces::AttributeConnections;
    using Query = isaacsim::common::interfaces::Query;
    template <class T>
    using Result = isaacsim::common::interfaces::Result<T>;
    using Status = isaacsim::common::interfaces::Status;
    using Timestamp = isaacsim::common::interfaces::Timestamp;
    using Unexpected = isaacsim::common::interfaces::Unexpected;
    using Values = isaacsim::common::interfaces::Values;
    using VariantSelection = isaacsim::common::interfaces::VariantSelection;
    using VariantSets = isaacsim::common::interfaces::VariantSets;

public:
    FailingReads(std::shared_ptr<isaacsim::common::interfaces::IContext> inner,
                 std::set<std::string> failing,
                 std::optional<Status> failure = std::nullopt)
        : m_inner(std::move(inner)),
          m_data(isaacsim::client::utils::getDataInterface(m_inner)),
          m_prim(isaacsim::client::utils::getPrimInterface(m_inner)),
          m_failing(std::move(failing)),
          m_failure(std::move(failure))
    {
    }

    Result<Values> read(const Query& paths, std::string_view attribute, std::optional<Timestamp> time) const override
    {
        if (m_failing.count(std::string(attribute)) != 0)
        {
            if (m_failure)
            {
                return Unexpected(*m_failure);
            }
            return Unexpected(Status{ StatusCode::eInternalError, "the read of " + std::string(attribute) + " failed" });
        }
        return m_data.read(paths, attribute, time);
    }

    Result<void> write(const Query& paths, std::string_view attribute, Values values, std::optional<Timestamp> time) override
    {
        return m_data.write(paths, attribute, std::move(values), time);
    }

    Result<std::vector<VariantSets>> getVariantSets(const Query& paths) const override
    {
        return m_prim.getVariantSets(paths);
    }

    Result<std::vector<VariantSelection>> getVariantSelection(const Query& paths) const override
    {
        return m_prim.getVariantSelection(paths);
    }

    Result<void> setVariantSelection(const Query& paths, const VariantSelection& variants) override
    {
        return m_prim.setVariantSelection(paths, variants);
    }

    Result<std::vector<bool>> applyApi(const Query& paths,
                                       std::string_view schemaType,
                                       std::optional<std::string_view> instanceName = std::nullopt) override
    {
        return m_prim.applyApi(paths, schemaType, instanceName);
    }

    Result<std::vector<bool>> removeApi(const Query& paths,
                                        std::string_view schemaType,
                                        std::optional<std::string_view> instanceName = std::nullopt) override
    {
        return m_prim.removeApi(paths, schemaType, instanceName);
    }

    Result<std::vector<bool>> isA(const Query& paths, std::string_view schemaType) const override
    {
        return m_prim.isA(paths, schemaType);
    }

    Result<std::vector<bool>> hasApi(const Query& paths,
                                     std::string_view schemaType,
                                     std::optional<std::string_view> instanceName = std::nullopt) const override
    {
        return m_prim.hasApi(paths, schemaType, instanceName);
    }

    Result<void> definePrim(const Query& paths, std::string_view typeName) override
    {
        return m_prim.definePrim(paths, typeName);
    }

    Result<void> removePrim(const Query& paths) override
    {
        return m_prim.removePrim(paths);
    }

    Result<void> movePrim(std::string_view from, std::string_view to) override
    {
        return m_prim.movePrim(from, to);
    }

    Result<void> createPrimAttribute(const Query& paths, std::string_view attribute, std::string_view typeName) override
    {
        return m_prim.createPrimAttribute(paths, attribute, typeName);
    }

    Result<void> removePrimAttribute(const Query& paths, std::string_view attribute) override
    {
        return m_prim.removePrimAttribute(paths, attribute);
    }

    Result<std::vector<AttributeConnections>> getPrimAttributeConnections(const Query& paths,
                                                                          std::string_view attribute) const override
    {
        return m_prim.getPrimAttributeConnections(paths, attribute);
    }

    Result<void> setPrimAttributeConnections(const Query& paths,
                                             std::string_view attribute,
                                             const std::vector<AttributeConnections>& sources) override
    {
        return m_prim.setPrimAttributeConnections(paths, attribute, sources);
    }

private:
    std::shared_ptr<isaacsim::common::interfaces::IContext> m_inner;
    isaacsim::common::interfaces::IData& m_data;
    isaacsim::common::interfaces::IPrim& m_prim;
    std::set<std::string> m_failing;
    std::optional<Status> m_failure;
};

} // namespace

TEST_CASE("each body is read from the engine's float32 data, whatever order the sensors are created in")
{
    Engine engine;
    const auto context = isaacsim::context::physics::makePhysicsContext();
    // Sensors on bodies created out of path order, as a scene lists them.
    const auto c = makeSensor(context, "/World/C/Imu");
    const auto a = makeSensor(context, "/World/A/Imu");
    const auto b = makeSensor(context, "/World/B/Imu");

    for (const auto& [sensor, n] :
         { std::make_pair(b.get(), 2.0), std::make_pair(c.get(), 3.0), std::make_pair(a.get(), 1.0) })
    {
        RigidBodyState state;
        state.orientation = quat(0.5, 0.5, 0.5, 0.5);
        state.linearVelocity = vec3(n, 0.0, 0.0);
        state.angularVelocity = vec3(0.0, 0.5 * n, 0.0);
        state.linearAcceleration = vec3(0.0, 0.0, -n);
        const ImuSample expected = ImuModel(vec3(0.0, 0.0, 0.0)).measure(state);

        const std::optional<Sample> sample = sensor->compute(Duration::zero());
        REQUIRE(sample.has_value());
        CHECK(tensorOf(*sample, g_kImuSpecificForceName) == expected.specificForce.flatten().get<std::vector<double>>());
        CHECK(tensorOf(*sample, g_kImuAngularVelocityName) ==
              expected.angularVelocity.flatten().get<std::vector<double>>());
        CHECK(tensorOf(*sample, g_kImuOrientationName) == expected.orientation.flatten().get<std::vector<double>>());
    }
}

TEST_CASE("an engine that reports no accelerations is refused when a sensor is created")
{
    // An engine that does not register them, and one that registers them as unsupported, as Newton does.
    for (const Accelerations served : { Accelerations::eAbsent, Accelerations::eUnsupported })
    {
        CAPTURE(static_cast<int>(served));
        Engine engine(served);
        const auto context = isaacsim::context::physics::makePhysicsContext();
        CHECK_THROWS_WITH_AS(makeSensor(context, "/World/A/Imu"),
                             doctest::Contains("does not report rigid-body accelerations"), std::runtime_error);
    }
}

TEST_CASE("accelerations that the context serves but the sensor cannot use keep their own error")
{
    Engine engine(Accelerations::eMisshaped);
    const auto context = isaacsim::context::physics::makePhysicsContext();
    try
    {
        (void)makeSensor(context, "/World/A/Imu");
        FAIL("misshaped accelerations were accepted");
    }
    catch (const std::exception& error)
    {
        // The client's own error for a row it cannot split, not one that blames missing accelerations.
        CHECK_FALSE(std::string(error.what()).empty());
        CHECK(std::string(error.what()).find("does not report rigid-body accelerations") == std::string::npos);
    }
}

TEST_CASE("a context with no engine running refuses a body rather than read authored values")
{
    const auto context = isaacsim::context::physics::makePhysicsContext();
    CHECK_THROWS(makeSensor(context, "/World/A/Imu"));
}

TEST_CASE("an IMU without a gravity reads standard gravity, 9.81 m/s^2 down -Z, from a scene that authors none")
{
    Engine engine;
    // A stage that follows the convention, Z up in meters, with a PhysicsScene that authors no gravity: the scene's
    // direction is the stage's down, -Z, and its magnitude is standard gravity.
    namespace prims = isaacsim::client::prims;
    const auto context = isaacsim::context::local::makeLocalContext();
    REQUIRE(context->create().hasValue());
    isaacsim::client::stage::Stage stage(context);
    stage.setUpAxis("Z");
    stage.setUnits(1.0, 1.0);
    prims::Xform::define(context, std::vector<std::string>{ "/World", "/World/A" });
    prims::physics_scenes::PhysicsScene::define(context, { "/World/PhysicsScene" });
    prims::sensors::physics::ImuSensor::define(context, { "/World/A/Imu" });
    REQUIRE(context->finalize().hasValue());

    static const Imu s_kSceneGravity;
    REQUIRE_FALSE(s_kSceneGravity.gravity().has_value());
    const auto sensor = s_kSceneGravity.create(context, SensorSpec{ "/World/A/Imu/RenderProduct", { "/World/A/Imu" } });
    const std::optional<Sample> sample = sensor->compute(Duration::zero());
    REQUIRE(sample.has_value());

    // The engine's state of /World/A, measured under (0, 0, -9.81) m/s^2.
    RigidBodyState state;
    state.orientation = quat(0.5, 0.5, 0.5, 0.5);
    state.linearVelocity = vec3(1.0, 0.0, 0.0);
    state.angularVelocity = vec3(0.0, 0.5, 0.0);
    state.linearAcceleration = vec3(0.0, 0.0, -1.0);
    const ImuSample expected = ImuModel(vec3(0.0, 0.0, -9.81)).measure(state);
    const std::vector<double> specificForce = tensorOf(*sample, g_kImuSpecificForceName);
    const std::vector<double> want = expected.specificForce.flatten().get<std::vector<double>>();
    REQUIRE(specificForce.size() == 3);
    for (std::size_t axis = 0; axis < 3; ++axis)
    {
        CHECK(specificForce[axis] == doctest::Approx(want[axis]).epsilon(1e-6));
    }
}

TEST_CASE("an IMU without a gravity is refused unless the context holds exactly one PhysicsScene")
{
    Engine engine;
    static const Imu s_kSceneGravity;
    for (const std::size_t scenes : { std::size_t{ 0 }, std::size_t{ 2 } })
    {
        CAPTURE(scenes);
        const auto context = makeStage(scenes);
        CHECK_THROWS_WITH_AS(
            s_kSceneGravity.create(context, SensorSpec{ "/Render/Product", { "/World/A/Imu" } }),
            doctest::Contains("expected one PhysicsScene to read the gravity from, found " + std::to_string(scenes)),
            std::runtime_error);
    }
}

TEST_CASE("a gravity, a filter width or a parent that the context fails to read refuses the IMU with that status")
{
    Engine engine;
    static const Imu s_kSceneGravity;
    for (const char* attribute :
         { "physics:gravityMagnitude", "physics:gravityDirection", "angularVelocityFilterWidth", "usd-parent" })
    {
        CAPTURE(attribute);
        const auto context = std::make_shared<FailingReads>(makeStage(1), std::set<std::string>{ attribute });
        try
        {
            (void)s_kSceneGravity.create(context, SensorSpec{ "/Render/Product", { "/World/A/Imu" } });
            FAIL("a failed read was accepted");
        }
        catch (const StatusError& error)
        {
            CHECK(error.getStatus().code == StatusCode::eInternalError);
            CHECK(std::string(error.what()).find(attribute) != std::string::npos);
        }
    }
}

TEST_CASE("a scene gravity attribute that is absent takes its default, but a scene prim that is gone refuses the IMU")
{
    namespace details = isaacsim::common::interfaces::details;
    Engine engine;
    static const Imu s_kSceneGravity;
    const SensorSpec spec{ "/Render/Product", { "/World/A/Imu" } };
    for (const char* attribute : { "physics:gravityMagnitude", "physics:gravityDirection" })
    {
        CAPTURE(attribute);
        // The scene holds no value for the attribute: the attribute's default applies.
        const auto noValue = std::make_shared<FailingReads>(
            makeStage(1), std::set<std::string>{ attribute },
            details::makeAbsent("/World/PhysicsScene0", details::Absence::eAttribute, "no value"));
        CHECK(s_kSceneGravity.create(noValue, spec) != nullptr);

        // The scene prim is gone, for example removed after the scene was found: no default stands in for it.
        const auto noScene = std::make_shared<FailingReads>(
            makeStage(1), std::set<std::string>{ attribute },
            details::makeAbsent("/World/PhysicsScene0", details::Absence::ePrim, "no prim /World/PhysicsScene0"));
        try
        {
            (void)s_kSceneGravity.create(noScene, spec);
            FAIL("a gravity read of a scene prim that is gone was accepted");
        }
        catch (const StatusError& error)
        {
            CHECK(error.getStatus().code == StatusCode::eInvalidArgument);
            CHECK(details::getAbsence(error.getStatus()) == details::Absence::ePrim);
        }
    }
}

TEST_CASE("an IMU needs a simulation data context")
{
    CHECK_THROWS_WITH_AS(Imu().create(nullptr, SensorSpec{ "/Render/Product", { "/World/A/Imu" } }),
                         "an IMU sensor needs a simulation data context", std::invalid_argument);
    CHECK_THROWS_WITH_AS(NoisyImu(ImuNoise{}).create(nullptr, SensorSpec{ "/Render/Product", { "/World/A/Imu" } }),
                         "an IMU sensor needs a simulation data context", std::invalid_argument);
}
