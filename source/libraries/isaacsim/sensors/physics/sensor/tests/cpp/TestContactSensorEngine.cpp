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
 * @brief Tests how the contact sensor reads the net contact force of its rigid body over a PhysicsContext with a
 * registered test engine that serves float32 contacts.
 */

#include "WarningLog.hpp"
#include "isaacsim/common/interfaces/IContext.hpp"

#include <doctest/doctest.h>
#include <isaacsim/client/prims/Xform.hpp>
#include <isaacsim/client/prims/render/RenderProduct.hpp>
#include <isaacsim/client/prims/sensors/physics/Sensors.hpp>
#include <isaacsim/client/utils/Context.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/context/local/LocalContext.hpp>
#include <isaacsim/context/physics/PhysicsContext.hpp>
#include <isaacsim/physics/manager/EntityView.hpp>
#include <isaacsim/physics/manager/PhysicsManager.hpp>
#include <isaacsim/physics/registration/Physics.hpp>
#include <isaacsim/physics/registration/TensorRegistry.hpp>
#include <isaacsim/physics/registration/TensorSpecification.hpp>
#include <isaacsim/physics/registration/simulator/Simulator.hpp>
#include <isaacsim/sensors/interfaces/Sensor.hpp>
#include <isaacsim/sensors/physics/sensor/DefaultModels.hpp>
#include <isaacsim/sensors/physics/sensor/contact/ContactSensor.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

using namespace isaacsim::sensors::physics::sensor;
using namespace isaacsim::sensors::interfaces;
using isaacsim::common::interfaces::StatusCode;
using isaacsim::common::interfaces::StatusError;
using isaacsim::sensors::physics::sensor::testing::WarningLog;

using isaacsim::common::interfaces::Duration;
namespace
{

namespace array = isaacsim::common::array;
namespace interfaces = isaacsim::common::interfaces;
namespace manager = isaacsim::physics::manager;
namespace registration = isaacsim::physics::registration;

const std::string g_kEngine = "sensors-contact-sensor-engine-test";
const std::string g_kSensor = "ContactSensor";

/** The net contact forces of the test bodies, in newtons. A body that is not listed has no contact. */
const std::map<std::string, std::vector<float>>& forces()
{
    static const std::map<std::string, std::vector<float>> s_kForces{
        { "/World/A", { 0.f, 0.f, 0.f } },       { "/World/B", { 3.f, 4.f, 0.f } }, // Length 5 from two components.
        { "/World/C", { 0.f, 0.f, -200000.f } }, // Past the default maximum, and downward.
        { "/World/D", { 0.003f, 0.f, 0.f } }, // Below the default minimum.
        { "/World/F", { 0.f, 0.f, 6.f } },       { "/World/N", { std::nanf(""), 0.f, 0.f } }, // Not a number.
        { "/World/T", { 3.f, 0.f, 4.f } }, // Length 5, of which 3 is friction along x.
    };
    return s_kForces;
}

/** One contact record of a body: its point, its normal and its force. */
struct Record
{
    std::array<float, 3> point;
    std::array<float, 3> normal;
    float force;
};

/**
 * The contact records of the test bodies. The sum of force * normal over the records of a body is its net force, except
 * for /World/E, whose two opposite records cancel.
 */
const std::map<std::string, std::vector<Record>>& records()
{
    static const std::map<std::string, std::vector<Record>> s_kRecords{
        { "/World/B",
          { { { 1.5f, 2.f, 3.25f }, { 1.f, 0.f, 0.f }, 3.f }, // 0.25 from the sensor at (1.5, 2, 3)
            { { 4.5f, 2.f, 3.f }, { 0.f, 1.f, 0.f }, 4.f } } }, // 3 from the sensor
        { "/World/E", { { { 1.f, 2.f, 3.f }, { 0.f, 0.f, 1.f }, 3.f }, { { 1.f, 2.f, 3.f }, { 0.f, 0.f, -1.f }, 3.f } } },
        { "/World/F", { { { 1.f, 2.5f, 3.25f }, { 0.f, 0.f, 1.f }, 6.f } } }, // 0.25 from the sensor at (1, 2.5, 3)
        { "/World/N", { { { 1.f, 2.f, 3.f }, { 0.f, 0.f, 1.f }, std::nanf("") } } },
        { "/World/T", { { { 1.f, 2.f, 3.f }, { 0.f, 0.f, 1.f }, 4.f } } }, // The normal force alone, without the
                                                                           // friction
    };
    return s_kRecords;
}

constexpr int64_t g_kRecordCapacity = 4;

/** Rigid-contact views whose net forces follow the paths, in the order of the paths. A path not in forces() has none.
 */
class EngineContacts : public manager::EntityView
{
public:
    explicit EngineContacts(std::vector<std::string> paths) : EntityView(std::move(paths))
    {
        const auto count = static_cast<int64_t>(getPrimPathPatterns().size());
        setEntityCount(count);
        std::vector<float> values;
        for (const std::string& path : getPrimPathPatterns())
        {
            // A path that is not a body, such as a sensor prim that the context asks about, has no contact.
            const auto found = forces().find(path);
            const std::vector<float> none{ 0.f, 0.f, 0.f };
            const std::vector<float>& force = found != forces().end() ? found->second : none;
            values.insert(values.end(), force.begin(), force.end());
        }
        const array::Array net = array::Array(std::move(values)).reshape(array::Shape(std::vector<int64_t>{ count, 3 }));
        registration::TensorSpecification specification;
        specification.dtype = net.dtype();
        specification.shapeHint = net.shape().shape();
        registerImplementation(
            "net-contact-forces",
            manager::GetImplementationFunction([net](const auto&, const auto&) { return net.copy(); }), specification);

        // The records of the bodies in the order of the paths, in buffers of g_kRecordCapacity rows.
        std::vector<float> recordForces(static_cast<size_t>(g_kRecordCapacity), 0.f);
        std::vector<float> recordPoints(static_cast<size_t>(g_kRecordCapacity) * 3, 0.f);
        std::vector<float> recordNormals(static_cast<size_t>(g_kRecordCapacity) * 3, 0.f);
        std::vector<int32_t> counts;
        std::vector<int32_t> starts;
        size_t row = 0;
        for (const std::string& path : getPrimPathPatterns())
        {
            const auto found = records().find(path);
            if (path == "/World/O")
            {
                // A range that starts and ends past the buffers, which an engine should never report.
                starts.push_back(100);
                counts.push_back(5);
                continue;
            }
            starts.push_back(static_cast<int32_t>(row));
            const size_t bodyRecords = found != records().end() ? found->second.size() : 0;
            counts.push_back(static_cast<int32_t>(bodyRecords));
            for (size_t i = 0; i < bodyRecords; ++i, ++row)
            {
                const Record& record = found->second[i];
                recordForces[row] = record.force;
                for (size_t axis = 0; axis < 3; ++axis)
                {
                    recordPoints[3 * row + axis] = record.point[axis];
                    recordNormals[3 * row + axis] = record.normal[axis];
                }
            }
        }
        const auto capacity = static_cast<size_t>(g_kRecordCapacity);
        const auto column = [](std::vector<float> values, int64_t width) {
            return array::Array(std::move(values)).reshape(array::Shape(std::vector<int64_t>{ g_kRecordCapacity, width }));
        };
        // /World/M gets points of two components, which an engine should never report.
        const bool misshaped = std::find(getPrimPathPatterns().begin(), getPrimPathPatterns().end(), "/World/M") !=
                               getPrimPathPatterns().end();
        const std::vector<array::Array> raw{ column(recordForces, 1),
                                             misshaped ? column(std::vector<float>(capacity * 2, 0.f), 2) :
                                                         column(recordPoints, 3),
                                             column(recordNormals, 3),
                                             column(std::vector<float>(capacity, 0.f), 1),
                                             array::Array(counts),
                                             array::Array(starts),
                                             array::Array(std::vector<int64_t>(capacity, 0)) };
        registration::TensorSpecification rawSpecification;
        rawSpecification.dtype = array::Dtype::Float32();
        rawSpecification.shapeHint = { g_kRecordCapacity, 1 };
        registerImplementation("raw-contact-data",
                               manager::GetMultiImplementationFunction([raw](const auto&, const auto&) { return raw; }),
                               rawSpecification);
    }
};

/**
 * Rigid-body views whose bodies are all at (1, 2, 3), with no rotation except /World/F, which is turned 90 degrees
 * about z: the pose of the body of a radius filter. /World/P has a position that is not a number.
 */
class EngineBodies : public manager::EntityView
{
public:
    explicit EngineBodies(std::vector<std::string> paths) : EntityView(std::move(paths))
    {
        const auto count = static_cast<int64_t>(getPrimPathPatterns().size());
        setEntityCount(count);
        std::vector<float> values;
        for (const std::string& path : getPrimPathPatterns())
        {
            const float half = std::sqrt(0.5f);
            // Position, then the orientation (x, y, z, w).
            const std::vector<float> pose =
                path == "/World/F" ?
                    std::vector<float>{ 1.f, 2.f, 3.f, 0.f, 0.f, half, half } :
                    std::vector<float>{ path == "/World/P" ? std::nanf("") : 1.f, 2.f, 3.f, 0.f, 0.f, 0.f, 1.f };
            values.insert(values.end(), pose.begin(), pose.end());
        }
        const array::Array transforms =
            array::Array(std::move(values)).reshape(array::Shape(std::vector<int64_t>{ count, 7 }));
        registration::TensorSpecification specification;
        specification.dtype = transforms.dtype();
        specification.shapeHint = transforms.shape().shape();
        registerImplementation(
            "transforms",
            manager::GetImplementationFunction([transforms](const auto&, const auto&) { return transforms.copy(); }),
            specification);
    }
};

/** Registers the test engine, with its contact views, as the active engine. Unregisters it on destruction. */
struct Engine
{
    explicit Engine(std::vector<std::string> entityTypes = { "rigid-contact", "rigid-body" })
    {
        registration::TensorRegistry::getInstance().registerEntity(
            g_kEngine, "rigid-contact",
            [](const std::vector<std::string>& paths, const std::optional<registration::EntityOptions>&)
            { return std::make_shared<EngineContacts>(paths); });
        registration::TensorRegistry::getInstance().registerEntity(
            g_kEngine, "rigid-body",
            [](const std::vector<std::string>& paths, const std::optional<registration::EntityOptions>&)
            { return std::make_shared<EngineBodies>(paths); });
        registration::TensorRegistry::getInstance().registerEntityTypeResolver(
            g_kEngine, [entityTypes](const std::vector<std::string>&) { return entityTypes; });
        registration::SimulationBackend simulation;
        simulation.simulationFunctions.initialize = [](void*, const char*) { return true; };
        simulation.simulationFunctions.close = [] { return true; };
        simulation.simulationFunctions.hasAttachedStage = [] { return false; };
        simulation.simulationFunctions.getAttachedStage = []() -> long { return 0; };
        simulationId = registration::registerSimulation(simulation, g_kEngine);
        REQUIRE(manager::PhysicsManager::getInstance().switchPhysicsEngine(g_kEngine));
    }

    ~Engine()
    {
        registration::unregisterSimulation(simulationId);
        registration::TensorRegistry::getInstance().unregisterEntityTypeResolver(g_kEngine);
        registration::TensorRegistry::getInstance().unregisterEntity(g_kEngine, "rigid-contact");
        registration::TensorRegistry::getInstance().unregisterEntity(g_kEngine, "rigid-body");
    }

    registration::SimulationId simulationId;
};

/**
 * A context that authors attributes of the sensor prims, which a PhysicsContext, with no stage, does not hold, and
 * serves every other read through the PhysicsContext.
 */
class AuthoredContext final : public interfaces::IContext, public interfaces::IData
{
public:
    explicit AuthoredContext(std::shared_ptr<interfaces::IContext> inner) : m_inner(std::move(inner))
    {
    }

    void author(const std::string& attribute, std::vector<double> values)
    {
        m_authored.insert_or_assign(attribute, interfaces::Values(array::Array(std::move(values))));
    }

    /** Authors an attribute that holds text, as another tool could write it. */
    void authorText(const std::string& attribute, std::string value)
    {
        m_authored.insert_or_assign(attribute, interfaces::Values(std::move(value)));
    }

    interfaces::Result<interfaces::Values> read(const interfaces::Query& query,
                                                std::string_view attribute,
                                                std::optional<interfaces::Timestamp> timestamp) const override
    {
        const auto found = m_authored.find(std::string(attribute));
        if (found != m_authored.end())
        {
            return found->second;
        }
        return isaacsim::client::utils::getDataInterface(m_inner).read(query, attribute, timestamp);
    }

    interfaces::Result<void> write(const interfaces::Query& query,
                                   std::string_view attribute,
                                   interfaces::Values values,
                                   std::optional<interfaces::Timestamp> timestamp) override
    {
        return isaacsim::client::utils::getDataInterface(m_inner).write(query, attribute, std::move(values), timestamp);
    }

private:
    std::shared_ptr<interfaces::IContext> m_inner;
    std::map<std::string, interfaces::Values> m_authored;
};

std::unique_ptr<Sensor> makeSensor(const std::shared_ptr<interfaces::IContext>& context, const std::string& body)
{
    static const Contact s_kModel;
    return s_kModel.create(context, SensorSpec{ "/Render/Product", { body + "/" + g_kSensor } });
}

std::vector<double> tensorOf(const Sample& sample, const std::string& name)
{
    for (const SampleTensor& tensor : sample.tensors)
    {
        if (tensor.name == name)
        {
            return tensor.values.flatten().get<std::vector<double>>();
        }
    }
    FAIL("the sample has no tensor named " << name);
    return {};
}

/** Reads a sensor and returns its force magnitude and whether it is in contact. */
std::pair<double, bool> read(Sensor& sensor)
{
    const std::optional<Sample> sample = sensor.compute(Duration::zero());
    REQUIRE(sample.has_value());
    const std::vector<double> force = tensorOf(*sample, g_kContactForceMagnitudeName);
    const std::vector<double> contact = tensorOf(*sample, g_kContactInContactName);
    REQUIRE(force.size() == 1);
    REQUIRE(contact.size() == 1);
    return { force.front(), contact.front() == 1.0 };
}

} // namespace

TEST_CASE("each body reports the length of its own net contact force, whatever order the sensors are created in")
{
    Engine engine;
    const auto context = isaacsim::context::physics::makePhysicsContext();
    // Sensors on bodies created out of path order, as a scene lists them.
    const auto b = makeSensor(context, "/World/B");
    const auto a = makeSensor(context, "/World/A");

    // The length of (3, 4, 0), with the default threshold.
    CHECK(read(*b) == std::make_pair(5.0, true));
    // A body with no contact force is not in contact.
    CHECK(read(*a) == std::make_pair(0.0, false));
    // The sample carries both outputs, each one tensor of its name.
    const std::optional<Sample> sample = b->compute(Duration::zero());
    REQUIRE(sample.has_value());
    REQUIRE(sample->tensors.size() == 2);
    CHECK(sample->tensors[0].name == g_kContactForceMagnitudeName);
    CHECK(sample->tensors[1].name == g_kContactInContactName);
}

TEST_CASE("the default threshold clamps a force to its maximum and drops one below its minimum")
{
    Engine engine;
    const auto context = isaacsim::context::physics::makePhysicsContext();
    const auto c = makeSensor(context, "/World/C");
    const auto d = makeSensor(context, "/World/D");

    // The force is 200000 N downward, and the schema's default maximum is 100000.
    CHECK(read(*c) == std::make_pair(100000.0, true));
    // 0.003 N is below the schema's default minimum of 0.01.
    CHECK(read(*d) == std::make_pair(0.0, false));
}

TEST_CASE("an authored threshold sets the clamp and the minimum")
{
    Engine engine;
    const auto world = std::make_shared<AuthoredContext>(isaacsim::context::physics::makePhysicsContext());
    world->author("threshold", { 1.0, 4.0 });
    const auto b = makeSensor(world, "/World/B");
    CHECK(read(*b) == std::make_pair(4.0, true)); // 5 N, clamped to 4

    world->author("threshold", { 6.0, 100.0 });
    const auto below = makeSensor(world, "/World/B");
    CHECK(read(*below) == std::make_pair(0.0, false)); // 5 N is below a minimum of 6

    world->author("threshold", { 5.0, 100.0 });
    const auto at = makeSensor(world, "/World/B");
    CHECK(read(*at) == std::make_pair(5.0, true)); // A force at the minimum is a contact
}

TEST_CASE("a threshold that is not a finite, ascending, non-negative pair is refused")
{
    Engine engine;
    const auto world = std::make_shared<AuthoredContext>(isaacsim::context::physics::makePhysicsContext());
    for (const std::vector<double>& bad : { std::vector<double>{ -1.0, 5.0 }, std::vector<double>{ 5.0, 1.0 },
                                            std::vector<double>{ 1.0 }, std::vector<double>{ 1.0, std::nan("") } })
    {
        CAPTURE(bad.size());
        world->author("threshold", bad);
        try
        {
            makeSensor(world, "/World/B");
            FAIL("the threshold was accepted");
        }
        catch (const StatusError& error)
        {
            CHECK(error.getStatus().code == StatusCode::eInvalidArgument);
            CHECK(std::string(error.what()).find("threshold") != std::string::npos);
        }
    }
}

TEST_CASE("a threshold or a radius that is not numbers, or a radius that is not finite, is refused")
{
    Engine engine;
    const auto check = [](const std::string& attribute, const std::function<void(AuthoredContext&)>& author)
    {
        CAPTURE(attribute);
        auto world = std::make_shared<AuthoredContext>(isaacsim::context::physics::makePhysicsContext());
        author(*world);
        try
        {
            makeSensor(world, "/World/B");
            FAIL("the attribute was accepted");
        }
        catch (const StatusError& error)
        {
            CHECK(error.getStatus().code == StatusCode::eInvalidArgument);
            CHECK(std::string(error.what()).find(attribute) != std::string::npos);
        }
    };
    check("threshold", [](AuthoredContext& world) { world.authorText("threshold", "high"); });
    check("radius", [](AuthoredContext& world) { world.authorText("radius", "wide"); });
    check("radius", [](AuthoredContext& world) { world.author("radius", { std::nan("") }); });
    check("radius", [](AuthoredContext& world) { world.author("radius", { std::numeric_limits<double>::infinity() }); });
}

TEST_CASE("a threshold with the same minimum and maximum reports that force, or none")
{
    Engine engine;
    const auto world = std::make_shared<AuthoredContext>(isaacsim::context::physics::makePhysicsContext());
    world->author("threshold", { 5.0, 5.0 });
    CHECK(read(*makeSensor(world, "/World/B")) == std::make_pair(5.0, true));
    CHECK(read(*makeSensor(world, "/World/D")) == std::make_pair(0.0, false));
}

/**
 * A stage that holds the sensor on a body, with the radius and the offset of the sensor prim and the scale of the body
 * and of its parent, which the test engine's pose of the body does not have.
 */
std::unique_ptr<Sensor> makeRadiusSensor(const std::string& body,
                                         double radius,
                                         const std::array<double, 3>& offset,
                                         double parentScale = 1.0,
                                         double bodyScale = 1.0)
{
    namespace prims = isaacsim::client::prims;
    const auto context = isaacsim::context::local::makeLocalContext();
    REQUIRE(context->create().hasValue());
    const auto scale = [](double value) { return array::Array(std::vector<double>{ value, value, value }); };
    prims::Xform::define(context, { "/World" }).setLocalScales(scale(parentScale));
    prims::Xform::define(context, { body }).setLocalScales(scale(bodyScale));
    const std::string sensorPath = body + "/" + g_kSensor;
    prims::sensors::physics::ContactSensor::define(context, sensorPath, {}, std::vector<std::string>{ "ForceMagnitude" })
        .setRadii(array::Array(std::vector<double>{ radius }));
    prims::Xform(context, sensorPath)
        .setLocalPoses(array::Array(std::vector<double>{ offset[0], offset[1], offset[2] }).reshape({ 1, 3 }));
    REQUIRE(context->finalize().hasValue());
    static const Contact s_kModel;
    return s_kModel.create(context, SensorSpec{ sensorPath + "/RenderProduct", { sensorPath } });
}

TEST_CASE("a radius counts only the contacts within that distance of the sensor prim")
{
    Engine engine;
    // The body is at (1, 2, 3), so with this offset the sensor prim is at (1.5, 2, 3): 0.25 from the first record of
    // /World/B, which pushes along x with 3 N, and 3 from the second, which pushes along y with 4 N.
    for (const auto& [radius, expected] :
         std::vector<std::pair<double, double>>{ { 1.0, 3.0 }, { 5.0, 5.0 }, { 0.1, 0.0 } })
    {
        CAPTURE(radius);
        CHECK(read(*makeRadiusSensor("/World/B", radius, { 0.5, 0.0, 0.0 })) == std::make_pair(expected, expected > 0.0));
    }
    // From the body's origin, with no offset, the first record is 0.56 away, so a radius of 0.5 reaches neither.
    CHECK(read(*makeRadiusSensor("/World/B", 0.5, { 0.0, 0.0, 0.0 })) == std::make_pair(0.0, false));
}

TEST_CASE("the offset of the sensor prim turns with the body")
{
    Engine engine;
    // /World/F is turned 90 degrees about z, so an offset of 0.5 along its x axis is 0.5 along the world y axis: the
    // sensor prim is at (1, 2.5, 3), 0.25 from the record. Unturned, it would be at (1.5, 2, 3), 0.75 away.
    CHECK(read(*makeRadiusSensor("/World/F", 0.3, { 0.5, 0.0, 0.0 })) == std::make_pair(6.0, true));
}

TEST_CASE("the offset of the sensor prim takes the scale of the body and of its parent")
{
    Engine engine;
    // The sensor prim is 0.25 along x of /World/B, which is at (1, 2, 3), so at (1.25, 2, 3) when nothing is scaled:
    // 0.354 from the first record, at (1.5, 2, 3.25), which a radius of 0.3 does not reach.
    CHECK(read(*makeRadiusSensor("/World/B", 0.3, { 0.25, 0.0, 0.0 })) == std::make_pair(0.0, false));
    // A scale of 2 on the body, or on its parent, puts the sensor prim at (1.5, 2, 3), 0.25 from the record.
    CHECK(read(*makeRadiusSensor("/World/B", 0.3, { 0.25, 0.0, 0.0 }, 1.0, 2.0)) == std::make_pair(3.0, true));
    CHECK(read(*makeRadiusSensor("/World/B", 0.3, { 0.25, 0.0, 0.0 }, 2.0, 1.0)) == std::make_pair(3.0, true));
}

TEST_CASE("a force that is not finite is refused when a sensor reads it, with or without a radius")
{
    Engine engine;
    const auto world = std::make_shared<AuthoredContext>(isaacsim::context::physics::makePhysicsContext());
    CHECK_THROWS_AS(makeSensor(world, "/World/N"), std::invalid_argument);
    CHECK_THROWS_AS(makeRadiusSensor("/World/N", 1.0, { 0.0, 0.0, 0.0 }), std::invalid_argument);
}

TEST_CASE("a range of records that lies outside the engine's buffers reads as no contacts")
{
    Engine engine;
    CHECK(read(*makeRadiusSensor("/World/O", 1.0, { 0.0, 0.0, 0.0 })) == std::make_pair(0.0, false));
}

TEST_CASE("with friction, the force is the net contact force without a radius and the normal force with one")
{
    Engine engine;
    const auto world = std::make_shared<AuthoredContext>(isaacsim::context::physics::makePhysicsContext());
    // The net force of /World/T is (3, 0, 4), and its record holds the normal force of 4 N.
    CHECK(read(*makeSensor(world, "/World/T")) == std::make_pair(5.0, true));
    CHECK(read(*makeRadiusSensor("/World/T", 1.0e9, { 0.0, 0.0, 0.0 })) == std::make_pair(4.0, true));
}

TEST_CASE("records within the radius add as vectors, so opposite forces cancel")
{
    Engine engine;
    // Both records of /World/E are at the body's position, which is where the sensor prim is.
    CHECK(read(*makeRadiusSensor("/World/E", 1.0, { 0.0, 0.0, 0.0 })) == std::make_pair(0.0, false));
}

TEST_CASE("a radius of 0 or less counts every contact")
{
    Engine engine;
    const auto world = std::make_shared<AuthoredContext>(isaacsim::context::physics::makePhysicsContext());
    for (const double radius : { -1.0, 0.0 })
    {
        CAPTURE(radius);
        world->author("radius", { radius });
        CHECK(read(*makeSensor(world, "/World/B")) == std::make_pair(5.0, true));
    }
}

/**
 * A context over a stage that authors the contact sensors with the client API and then simulates them, with the test
 * engine as the physics engine, as a simulation does. The product of each sensor selects the outputs that its author
 * asked for.
 */
struct StagedSensors
{
    StagedSensors()
    {
        namespace sensors = isaacsim::client::prims::sensors::physics;
        context = isaacsim::context::local::makeLocalContext();
        REQUIRE(context->create().hasValue());
        // /World/A has no contact records, and /World/B has two.
        sensors::ContactSensor::define(context, "/World/A/ContactSensor", {}, std::vector<std::string>{ "Contacts" },
                                       { { "Contacts", { "Position" } } });
        sensors::ContactSensor::define(context, "/World/B/ContactSensor", {},
                                       std::vector<std::string>{ "ForceMagnitude", "Contacts" },
                                       { { "Contacts", { "Position", "Impulse" } } });
        sensors::ContactSensor::define(context, "/World/C/ContactSensor", {}, std::vector<std::string>{ "Contacts" });
        // The authoring API refuses a channel that is listed twice, so it is written directly.
        sensors::ContactSensor::define(context, "/World/H/ContactSensor", {}, std::vector<std::string>{ "Contacts" })
            .getRenderVars("Contacts")
            .setAttributeValues("channels", std::vector<std::vector<std::string>>{ { "Position", "Position" } });
        sensors::ContactSensor::define(context, "/World/D/ContactSensor", {}, std::vector<std::string>{ "InContact" });
        // The authoring API offers no channel but the three that the sensor reports, so a RenderVar that lists another
        // one is written directly, as another tool could write it.
        auto other = sensors::ContactSensor::define(
            context, "/World/E/ContactSensor", {}, std::vector<std::string>{ "Contacts" });
        other.getRenderVars("Contacts")
            .setAttributeValues("channels", std::vector<std::vector<std::string>>{ { "Object0Id" } });
        // Two RenderVars select Contacts, one with the Position channel and one with Normal: the sensor publishes one
        // Contacts tensor, so it cannot serve both.
        auto conflicting = sensors::ContactSensor::define(context, "/World/G/ContactSensor", {},
                                                          std::vector<std::string>{ "ForceMagnitude", "Contacts" },
                                                          { { "Contacts", { "Position" } } });
        auto second = conflicting.getRenderVars("ForceMagnitude");
        second.setSourceNames(std::string(g_kContactContactsName));
        second.createAttribute("channels", "token[]");
        second.setAttributeValues("channels", std::vector<std::vector<std::string>>{ { "Normal" } });
        // A product with no RenderVars.
        isaacsim::client::prims::render::RenderProduct::define(context, { "/World/EmptyProduct" });
        REQUIRE(context->finalize().hasValue());
    }

    std::shared_ptr<isaacsim::context::local::LocalContext> context;
};

std::unique_ptr<Sensor> makeStagedSensor(const StagedSensors& staged, const std::string& body)
{
    static const Contact s_kModel;
    const std::string sensor = body + "/" + g_kSensor;
    return s_kModel.create(staged.context, SensorSpec{ sensor + "/RenderProduct", { sensor } });
}

std::vector<int64_t> contactsShape(const Sample& sample)
{
    for (const SampleTensor& tensor : sample.tensors)
    {
        if (tensor.name == g_kContactContactsName)
        {
            return tensor.values.shape().shape();
        }
    }
    return {};
}

TEST_CASE("a product that does not select Contacts gets no contacts")
{
    StagedSensors staged;
    Engine engine;
    const auto sensor = makeStagedSensor(staged, "/World/D");
    const std::optional<Sample> sample = sensor->compute(std::chrono::milliseconds(500));
    REQUIRE(sample.has_value());
    CHECK(sample->tensors.size() == 2);
    CHECK(contactsShape(*sample).empty());
}

TEST_CASE("a product that selects Contacts gets the contacts of the body, with the channels it lists in order")
{
    StagedSensors staged;
    Engine engine;
    const auto sensor = makeStagedSensor(staged, "/World/B");
    // The step lasts 0.5 s. The records are 3 N along x at (1.5, 2, 3.25) and 4 N along y at (4.5, 2, 3).
    const std::optional<Sample> sample = sensor->compute(std::chrono::milliseconds(500));
    REQUIRE(sample.has_value());
    CHECK(sample->tensors.size() == 3);
    CHECK(contactsShape(*sample) == std::vector<int64_t>{ 2, 2, 3 });
    // Per contact: the position, then the impulse, which is the force times the normal and the step.
    CHECK(tensorOf(*sample, g_kContactContactsName) ==
          std::vector<double>{ 1.5, 2.0, 3.25, 1.5, 0.0, 0.0, 4.5, 2.0, 3.0, 0.0, 2.0, 0.0 });
    // The force reading is the same as it is without the contacts.
    CHECK(tensorOf(*sample, g_kContactForceMagnitudeName) == std::vector<double>{ 5.0 });
    // The invalid sample has the same tensors, with no contacts.
    const Sample invalid = sensor->invalidSample();
    CHECK(invalid.tensors.size() == 3);
    CHECK(contactsShape(invalid) == std::vector<int64_t>{ 0, 2, 3 });
}

TEST_CASE("a body with no contacts has a Contacts tensor with no rows")
{
    StagedSensors staged;
    Engine engine;
    const auto sensor = makeStagedSensor(staged, "/World/A");
    const std::optional<Sample> sample = sensor->compute(std::chrono::milliseconds(500));
    REQUIRE(sample.has_value());
    CHECK(contactsShape(*sample) == std::vector<int64_t>{ 0, 1, 3 });
}

TEST_CASE("Contacts with no channels listed has the position, the normal and the impulse")
{
    StagedSensors staged;
    Engine engine;
    const auto sensor = makeStagedSensor(staged, "/World/C");
    const std::optional<Sample> sample = sensor->compute(std::chrono::milliseconds(500));
    REQUIRE(sample.has_value());
    CHECK(contactsShape(*sample) == std::vector<int64_t>{ 0, 3, 3 });
}

TEST_CASE("a product that selects a channel that the sensor does not report is refused")
{
    StagedSensors staged;
    Engine engine;
    try
    {
        makeStagedSensor(staged, "/World/E");
        FAIL("the channel was accepted");
    }
    catch (const StatusError& error)
    {
        CHECK(error.getStatus().code == StatusCode::eInvalidArgument);
        CHECK(std::string(error.what()).find("Object0Id") != std::string::npos);
    }
}

TEST_CASE("a product that lists a channel of Contacts twice is refused")
{
    StagedSensors staged;
    Engine engine;
    try
    {
        makeStagedSensor(staged, "/World/H");
        FAIL("the duplicate channel was accepted");
    }
    catch (const StatusError& error)
    {
        CHECK(error.getStatus().code == StatusCode::eInvalidArgument);
        CHECK(std::string(error.what()).find("twice") != std::string::npos);
    }
}

TEST_CASE("a product that cannot be read publishes no Contacts")
{
    Engine engine;
    // The context has no RenderProduct at the product's path.
    const auto context = isaacsim::context::physics::makePhysicsContext();
    const std::optional<Sample> sample = makeSensor(context, "/World/B")->compute(std::chrono::milliseconds(500));
    REQUIRE(sample.has_value());
    CHECK(sample->tensors.size() == 2);
    CHECK(contactsShape(*sample).empty());
}

TEST_CASE("a product with no RenderVars publishes no Contacts, and no warning")
{
    StagedSensors staged;
    Engine engine;
    const WarningLog warnings;
    static const Contact s_kModel;
    const auto sensor =
        s_kModel.create(staged.context, SensorSpec{ "/World/EmptyProduct", { "/World/B/ContactSensor" } });
    const std::optional<Sample> sample = sensor->compute(std::chrono::milliseconds(500));
    REQUIRE(sample.has_value());
    CHECK(sample->tensors.size() == 2);
    CHECK(contactsShape(*sample).empty());
    CHECK(warnings.count("contact sensor") == 0);
}

TEST_CASE("a product of several groups of RenderVars selects Contacts with its first group, with a warning")
{
    StagedSensors staged;
    Engine engine;
    const WarningLog warnings;
    static const Contact s_kModel;
    // The pattern selects the products of /World/B, which lists two channels, and of /World/C, which lists none, so
    // that its Contacts would have all three.
    const auto sensor = s_kModel.create(
        staged.context, SensorSpec{ "/World/[BC]/ContactSensor/RenderProduct", { "/World/B/ContactSensor" } });
    const std::optional<Sample> sample = sensor->compute(std::chrono::milliseconds(500));
    REQUIRE(sample.has_value());
    CHECK(contactsShape(*sample) == std::vector<int64_t>{ 2, 2, 3 });
    CHECK(warnings.count("[isaacsim.sensors.physics.sensor] /World/[BC]/ContactSensor/RenderProduct has 2 groups of "
                         "RenderVars; the contact sensor reads only the first") == 1);
}

TEST_CASE("contact records whose arrays do not match in length are refused")
{
    Engine engine;
    CHECK_THROWS_WITH_AS(makeRadiusSensor("/World/M", 1.0, { 0.0, 0.0, 0.0 }),
                         "the engine returned unexpected contact record shapes", std::runtime_error);
}

TEST_CASE("a body pose that does not place the sensor prim is refused")
{
    Engine engine;
    CHECK_THROWS_WITH_AS(makeRadiusSensor("/World/P", 1.0, { 0.0, 0.0, 0.0 }),
                         "the engine returned a body pose that does not place the sensor", std::runtime_error);
}

TEST_CASE("RenderVars that select different channels of Contacts are refused")
{
    StagedSensors staged;
    Engine engine;
    try
    {
        makeStagedSensor(staged, "/World/G");
        FAIL("the conflicting selections were accepted");
    }
    catch (const StatusError& error)
    {
        CHECK(error.getStatus().code == StatusCode::eInvalidArgument);
        CHECK(std::string(error.what()).find("different channels") != std::string::npos);
    }
}

TEST_CASE("a reset keeps no history, and the invalid sample is empty")
{
    Engine engine;
    const auto context = isaacsim::context::physics::makePhysicsContext();
    const auto sensor = makeSensor(context, "/World/B");
    CHECK_FALSE(sensor->needsEveryStep());
    CHECK(read(*sensor) == std::make_pair(5.0, true));
    sensor->reset();
    CHECK(read(*sensor) == std::make_pair(5.0, true));

    const Sample invalid = sensor->invalidSample();
    CHECK(invalid.tensors.size() == 2);
    CHECK(tensorOf(invalid, g_kContactForceMagnitudeName) == std::vector<double>{ 0.0 });
    CHECK(tensorOf(invalid, g_kContactInContactName) == std::vector<double>{ 0.0 });
}

TEST_CASE("an engine that does not report the body's contacts is refused when a sensor is created")
{
    Engine engine(std::vector<std::string>{});
    const auto context = isaacsim::context::physics::makePhysicsContext();
    CHECK_THROWS_WITH_AS(makeSensor(context, "/World/B"), doctest::Contains("PhysxContactReportAPI"), std::runtime_error);
}

TEST_CASE("a context with no engine running refuses a body rather than report no contact")
{
    const auto context = isaacsim::context::physics::makePhysicsContext();
    CHECK_THROWS(makeSensor(context, "/World/B"));
}

TEST_CASE("a spec that cannot name a sensor on a body is refused")
{
    Engine engine;
    const auto context = isaacsim::context::physics::makePhysicsContext();
    const Contact model;
    CHECK_THROWS_AS(model.create(context, SensorSpec{ "/Render/Product", {} }), StatusError);
    CHECK_THROWS_AS(model.create(context, SensorSpec{ "/Render/Product", { "/A", "/B" } }), StatusError);
    CHECK_THROWS_AS(model.create(context, SensorSpec{ "/Render/Product", { "/ContactSensor" } }), StatusError);
    CHECK_THROWS_AS(
        model.create(nullptr, SensorSpec{ "/Render/Product", { "/World/B/ContactSensor" } }), std::invalid_argument);
}

TEST_CASE("the contact model claims its schema, and defaultModels includes it")
{
    CHECK(Contact().schema() == g_kContactSchema);
    CHECK(Contact("CustomContactAPI").schema() == "CustomContactAPI");
    CHECK_THROWS_AS(Contact(""), std::invalid_argument);

    bool found = false;
    for (const auto& model : defaultModels())
    {
        found = found || dynamic_cast<const Contact*>(model.get()) != nullptr;
    }
    CHECK(found);
}
