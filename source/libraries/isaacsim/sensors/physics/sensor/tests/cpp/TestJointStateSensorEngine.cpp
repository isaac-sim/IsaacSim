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
 * @brief Tests how the joint state sensor reads its articulation over a PhysicsContext with a registered test engine
 * that serves float32 data.
 */

#include "WarningLog.hpp"

#include <doctest/doctest.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/context/physics/PhysicsContext.hpp>
#include <isaacsim/physics/manager/EntityView.hpp>
#include <isaacsim/physics/manager/PhysicsManager.hpp>
#include <isaacsim/physics/registration/Metadata.hpp>
#include <isaacsim/physics/registration/Physics.hpp>
#include <isaacsim/physics/registration/TensorRegistry.hpp>
#include <isaacsim/physics/registration/TensorSpecification.hpp>
#include <isaacsim/physics/registration/simulator/Simulator.hpp>
#include <isaacsim/sensors/interfaces/Sensor.hpp>
#include <isaacsim/sensors/physics/sensor/DefaultModels.hpp>
#include <isaacsim/sensors/physics/sensor/joint_state/JointStateSensor.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

using namespace isaacsim::sensors::physics::sensor;
using namespace isaacsim::sensors::interfaces;
using isaacsim::sensors::physics::sensor::testing::WarningLog;

using isaacsim::common::interfaces::Duration;
namespace
{

namespace array = isaacsim::common::array;
namespace manager = isaacsim::physics::manager;
namespace registration = isaacsim::physics::registration;

const std::string g_kEngine = "sensors-joint-state-engine-test";
constexpr int64_t g_kDofCount = 3;

/** The number of an articulation: /World/A is 1, /World/B is 2, and so on. Each articulation's data depends on it. */
float numberOf(const std::string& path)
{
    return static_cast<float>(path.back() - 'A' + 1);
}

array::Array floats(std::vector<float> values, int64_t rows, int64_t columns)
{
    return array::Array(std::move(values)).reshape(array::Shape({ rows, columns }));
}

/** What the test engine serves. */
struct EngineOptions
{
    bool poison = false; ///< Put a NaN in the first position.
    bool projectedJointForces = true; ///< Serve the projected joint forces.
    bool projectedJointForcesMisshaped = false; ///< Serve them with one column too few.
    bool projectedJointForcesUnsupported = false; ///< Register them as unsupported, as Newton can.
    bool projectedJointForcesFailing = false; ///< Register them with a reader that throws, as a failing engine would.
    std::string unservedState{}; ///< "dof-positions" or "dof-velocities" leaves that quantity out.
    bool noDofs = false; ///< Report articulations with no DOFs.
};

/**
 * Articulations with three DOFs and float32 data. DOF j of articulation n has position n * (j + 1), velocity
 * 0.5 * n * (j + 1), projected joint force 10 * n * (j + 1) and actuation force -7 * n * (j + 1).
 */
class EngineArticulations : public manager::EntityView
{
public:
    EngineArticulations(std::vector<std::string> paths, const EngineOptions& options) : EntityView(std::move(paths))
    {
        const auto count = static_cast<int64_t>(getPrimPathPatterns().size());
        setEntityCount(count);
        std::vector<float> positions, velocities, applied, commanded;
        for (const std::string& path : getPrimPathPatterns())
        {
            const float n = numberOf(path);
            for (int64_t j = 0; j < g_kDofCount; ++j)
            {
                const auto scale = n * static_cast<float>(j + 1);
                positions.push_back(scale);
                velocities.push_back(0.5f * scale);
                applied.push_back(10.0f * scale);
                commanded.push_back(-7.0f * scale);
            }
        }
        if (options.poison)
        {
            positions.front() = std::numeric_limits<float>::quiet_NaN();
        }
        if (options.unservedState != "dof-positions")
        {
            _add("dof-positions", floats(std::move(positions), count, g_kDofCount));
        }
        if (options.unservedState != "dof-velocities")
        {
            _add("dof-velocities", floats(std::move(velocities), count, g_kDofCount));
        }
        _add("dof-actuation-forces", floats(std::move(commanded), count, g_kDofCount));
        if (options.projectedJointForcesMisshaped)
        {
            _add("dof-projected-joint-forces",
                 floats(std::vector<float>(static_cast<std::size_t>(count * (g_kDofCount - 1)), 1.0f), count,
                        g_kDofCount - 1));
        }
        else if (options.projectedJointForcesFailing)
        {
            registration::TensorSpecification specification;
            specification.dtype = array::Dtype::Float32();
            specification.shapeHint = { count, g_kDofCount };
            registerImplementation("dof-projected-joint-forces",
                                   manager::GetImplementationFunction([](const auto&, const auto&) -> array::Array
                                                                      { throw std::runtime_error("solver diverged"); }),
                                   specification);
        }
        else if (options.projectedJointForcesUnsupported)
        {
            _add("dof-projected-joint-forces", floats(std::move(applied), count, g_kDofCount), false);
        }
        else if (options.projectedJointForces)
        {
            _add("dof-projected-joint-forces", floats(std::move(applied), count, g_kDofCount));
        }
        const std::vector<std::string> names{ "joint_0", "joint_1", "joint_2" };
        registerMetadata("num-dofs", [noDofs = options.noDofs]
                         { return registration::Metadata(noDofs ? int64_t{ 0 } : g_kDofCount); });
        registerMetadata("dof-names", [names] { return registration::Metadata(names); });
        registerMetadata("num-joints", [] { return registration::Metadata(g_kDofCount); });
        registerMetadata("joint-names", [names] { return registration::Metadata(names); });
        registerMetadata("num-links", [] { return registration::Metadata(g_kDofCount + 1); });
        registerMetadata("link-names",
                         [] {
                             return registration::Metadata(std::vector<std::string>{ "l_0", "l_1", "l_2", "l_3" });
                         });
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

/** Registers the test engine, with its articulations, as the active engine. Unregisters it on destruction. */
class Engine
{
public:
    explicit Engine(EngineOptions options = {})
    {
        registration::TensorRegistry::getInstance().registerEntity(
            g_kEngine, "articulation",
            [options](const std::vector<std::string>& paths, const std::optional<registration::EntityOptions>&)
            { return std::make_shared<EngineArticulations>(paths, options); });
        registration::TensorRegistry::getInstance().registerEntityTypeResolver(
            g_kEngine, [](const std::vector<std::string>&) { return std::vector<std::string>{ "articulation" }; });
        registration::SimulationBackend simulation;
        simulation.simulationFunctions.initialize = [](void*, const char*) { return true; };
        simulation.simulationFunctions.close = [] { return true; };
        simulation.simulationFunctions.hasAttachedStage = [] { return false; };
        simulation.simulationFunctions.getAttachedStage = []() -> int64_t { return 0; };
        m_simulationId = registration::registerSimulation(simulation, g_kEngine);
        REQUIRE(manager::PhysicsManager::getInstance().switchPhysicsEngine(g_kEngine));
    }

    ~Engine()
    {
        registration::unregisterSimulation(m_simulationId);
        registration::TensorRegistry::getInstance().unregisterEntityTypeResolver(g_kEngine);
        registration::TensorRegistry::getInstance().unregisterEntity(g_kEngine, "articulation");
    }

private:
    registration::SimulationId m_simulationId;
};

std::unique_ptr<Sensor> makeSensor(const std::shared_ptr<isaacsim::common::interfaces::IContext>& context,
                                   const std::string& path)
{
    static const JointState s_kModel;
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

bool hasTensor(const Sample& sample, const std::string& name)
{
    return std::any_of(
        sample.tensors.begin(), sample.tensors.end(), [&](const SampleTensor& tensor) { return tensor.name == name; });
}

} // namespace

TEST_SUITE("joint state sensor")
{

    TEST_CASE(
        "each articulation is read from the engine's float32 data, whatever order the sensors are created in, "
        "and Efforts is the applied effort, not the commanded one")
    {
        Engine engine;
        const auto context = isaacsim::context::physics::makePhysicsContext();
        // Sensors on articulations created out of path order, as a scene lists them.
        const auto c = makeSensor(context, "/World/C/JointState");
        const auto a = makeSensor(context, "/World/A/JointState");
        const auto b = makeSensor(context, "/World/B/JointState");

        for (const auto& [sensor, n] :
             { std::make_pair(b.get(), 2.0), std::make_pair(c.get(), 3.0), std::make_pair(a.get(), 1.0) })
        {
            const std::optional<Sample> sample = sensor->compute(std::chrono::milliseconds(10));
            REQUIRE(sample.has_value());
            CHECK(sample->tensors.size() == 3);
            CHECK(tensorOf(*sample, g_kJointStatePositionsName) == std::vector<double>{ n, 2 * n, 3 * n });
            CHECK(tensorOf(*sample, g_kJointStateVelocitiesName) == std::vector<double>{ 0.5 * n, n, 1.5 * n });
            CHECK(tensorOf(*sample, g_kJointStateEffortsName) == std::vector<double>{ 10 * n, 20 * n, 30 * n });
        }
    }

    TEST_CASE("a joint state sensor reads only when a sample is due, and keeps no history")
    {
        Engine engine;
        const auto context = isaacsim::context::physics::makePhysicsContext();
        const auto sensor = makeSensor(context, "/World/B/JointState");
        CHECK_FALSE(sensor->needsEveryStep());

        const std::optional<Sample> first = sensor->compute(std::chrono::milliseconds(10));
        REQUIRE(first.has_value());
        sensor->reset(); // The sensor keeps no history, so a reset changes nothing.
        const std::optional<Sample> second = sensor->compute(std::chrono::milliseconds(10));
        REQUIRE(second.has_value());
        CHECK(tensorOf(*second, g_kJointStatePositionsName) == tensorOf(*first, g_kJointStatePositionsName));
    }

    TEST_CASE("the invalid sample has the tensors of a valid sample, with zeros")
    {
        const WarningLog warnings;
        Engine engine;
        const auto context = isaacsim::context::physics::makePhysicsContext();
        const auto sensor = makeSensor(context, "/World/A/JointState");
        CHECK(warnings.count("reports no Efforts") == 0);

        const Sample invalid = sensor->invalidSample();
        REQUIRE(invalid.tensors.size() == 3);
        for (const std::string name :
             { g_kJointStatePositionsName, g_kJointStateVelocitiesName, g_kJointStateEffortsName })
        {
            CHECK(tensorOf(invalid, name) == std::vector<double>(g_kDofCount, 0.0));
        }
    }

    TEST_CASE("a context that does not serve projected joint forces gets a sensor without Efforts, with one warning")
    {
        // An engine that does not register them at all, and one that registers them as unsupported, as Newton does
        // without link_incoming_joint_force.
        for (const EngineOptions& options :
             { EngineOptions{ false, false, false, false }, EngineOptions{ false, true, false, true } })
        {
            CAPTURE(options.projectedJointForcesUnsupported);
            const WarningLog warnings;
            Engine engine(options);
            const auto context = isaacsim::context::physics::makePhysicsContext();
            const auto sensor = makeSensor(context, "/World/B/JointState");
            CHECK(warnings.count("/World/B/JointState reports no Efforts") == 1);
            CHECK(warnings.count("link_incoming_joint_force set to True") == 1);
            // The module logs on its own name.
            CHECK(warnings.count("[isaacsim.sensors.physics.sensor] the joint state sensor /World/B/JointState") == 1);

            // Every sample has the positions and the velocities, and no Efforts, which the provider then publishes as
            // an invalid output.
            for (int step = 0; step < 2; ++step)
            {
                const std::optional<Sample> sample = sensor->compute(std::chrono::milliseconds(10));
                REQUIRE(sample.has_value());
                CHECK(sample->tensors.size() == 2);
                CHECK(tensorOf(*sample, g_kJointStatePositionsName) == std::vector<double>{ 2.0, 4.0, 6.0 });
                CHECK(tensorOf(*sample, g_kJointStateVelocitiesName) == std::vector<double>{ 1.0, 2.0, 3.0 });
                CHECK_FALSE(hasTensor(*sample, g_kJointStateEffortsName));
            }
            const Sample invalid = sensor->invalidSample();
            CHECK(invalid.tensors.size() == 3);
            CHECK(hasTensor(invalid, g_kJointStateEffortsName));
            CHECK(warnings.count("reports no Efforts") == 1);
        }
    }

    TEST_CASE("projected joint forces that the context serves but the sensor cannot use keep their own error")
    {
        Engine engine(EngineOptions{ false, true, true });
        const auto context = isaacsim::context::physics::makePhysicsContext();
        try
        {
            (void)makeSensor(context, "/World/A/JointState");
            FAIL("misshaped projected joint forces were accepted");
        }
        catch (const std::exception& error)
        {
            CHECK(std::string(error.what()).find("unexpected shape") != std::string::npos);
            CHECK(std::string(error.what()).find("link_incoming_joint_force") == std::string::npos);
        }
    }

    TEST_CASE("projected joint forces that the engine fails to read refuse the sensor, with no Efforts warning")
    {
        // The engine serves them, so the read is an error of its own (eInternalError), not a context without them.
        EngineOptions options;
        options.projectedJointForcesFailing = true;
        const WarningLog warnings;
        Engine engine(options);
        const auto context = isaacsim::context::physics::makePhysicsContext();
        CHECK_THROWS_WITH_AS(makeSensor(context, "/World/A/JointState"), doctest::Contains("solver diverged"),
                             isaacsim::common::interfaces::StatusError);
        CHECK(warnings.count("reports no Efforts") == 0);
    }

    TEST_CASE("positions or velocities that the context does not serve refuse the sensor, with no Efforts warning")
    {
        for (const std::string name : { "dof-positions", "dof-velocities" })
        {
            CAPTURE(name);
            EngineOptions options;
            options.unservedState = name;
            const WarningLog warnings;
            Engine engine(options);
            const auto context = isaacsim::context::physics::makePhysicsContext();
            CHECK_THROWS_WITH_AS(makeSensor(context, "/World/A/JointState"), doctest::Contains(name),
                                 isaacsim::common::interfaces::StatusError);
            CHECK(warnings.count("reports no Efforts") == 0);
        }
    }

    TEST_CASE("a joint state that is not finite fails the sensor")
    {
        Engine engine(EngineOptions{ true, true });
        const auto context = isaacsim::context::physics::makePhysicsContext();
        // The first read happens when the sensor is created, but it checks only the shape of the data.
        const auto sensor = makeSensor(context, "/World/A/JointState");
        CHECK_THROWS_AS(sensor->compute(std::chrono::milliseconds(10)), std::runtime_error);
    }

    TEST_CASE("creating a joint state sensor is refused for a bad descriptor or without an engine")
    {
        static const JointState s_kModel;
        {
            Engine engine;
            const auto context = isaacsim::context::physics::makePhysicsContext();
            // No parent articulation to read.
            CHECK_THROWS_AS(makeSensor(context, "/JointState"), isaacsim::common::interfaces::StatusError);
            CHECK_THROWS_AS(makeSensor(context, "relative/JointState"), isaacsim::common::interfaces::StatusError);
            // Not exactly one source.
            CHECK_THROWS_AS(s_kModel.create(context, SensorSpec{ "/Render/Product", {} }),
                            isaacsim::common::interfaces::StatusError);
            CHECK_THROWS_AS(s_kModel.create(context, SensorSpec{ "/Render/Product", { "/World/A/J", "/World/B/J" } }),
                            isaacsim::common::interfaces::StatusError);
        }
        CHECK_THROWS_AS(s_kModel.create(nullptr, SensorSpec{ "/Render/Product", { "/World/A/JointState" } }),
                        std::invalid_argument);
    }

    TEST_CASE("an articulation with no degrees of freedom is refused when a sensor is created")
    {
        EngineOptions options;
        options.noDofs = true;
        Engine engine(options);
        const auto context = isaacsim::context::physics::makePhysicsContext();
        CHECK_THROWS_WITH_AS(makeSensor(context, "/World/A/JointState"),
                             "'/World/A' has no degrees of freedom to report", std::runtime_error);
    }

    TEST_CASE("the joint state model claims its schema, and defaultModels includes it")
    {
        CHECK(JointState().schema() == g_kJointStateSchema);
        CHECK(JointState("CustomJointStateAPI").schema() == "CustomJointStateAPI");
        CHECK_THROWS_AS(JointState(""), std::invalid_argument);

        bool found = false;
        for (const auto& model : defaultModels())
        {
            found = found || model->schema() == g_kJointStateSchema;
        }
        CHECK(found);
    }

} // TEST_SUITE
