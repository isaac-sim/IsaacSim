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
 * @brief Tests SensorParticipant running the physics provider, through the real ovsensors core: whole-step failures,
 * activation timing, several providers in one participant, how the participant discovers the products of its host,
 * and how products are routed to providers.
 *
 * The tests need no simulation, physics engine or GPU: a mock context serves the rigid bodies. A fault injector
 * (FaultInjection.cpp) wraps the IMU provider.
 */

#include "FaultInjection.hpp"

#include <doctest/doctest.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>
#include <isaacsim/common/ovstage/IOrdinalParticipant.hpp>
#include <isaacsim/sensors/integration/testing/ImuStage.hpp>
#include <isaacsim/sensors/integration/testing/MockSimulationData.hpp>
#include <isaacsim/sensors/integration/testing/WarmupSensor.hpp>
#include <isaacsim/sensors/interfaces/Sensor.hpp>
#include <isaacsim/sensors/models/RigidBodyState.hpp>
#include <isaacsim/sensors/models/imu/NoisyImuModel.hpp>
#include <isaacsim/sensors/outputs/details/OutputAttributes.hpp>
#include <isaacsim/sensors/participant/SensorParticipant.hpp>
#include <isaacsim/sensors/physics/sensor/PhysicsSensors.hpp>
#include <isaacsim/sensors/physics/sensor/imu/ImuSensor.hpp>
#include <isaacsim/sensors/physics/sensor/joint_state/JointStateSensor.hpp>
#include <isaacsim/simulation/Simulation.hpp>
#include <isaacsim/usd/ovstage/Usd.hpp>
#include <isaacsim/usd/ovstage/WorldState.hpp>
#include <ovstage/ovstage.h>
#include <ovx/path_dictionary/path_dictionary_utils.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace sensors
{
namespace participant
{
namespace
{

using namespace isaacsim::sensors::integration::testing;
namespace interfaces = isaacsim::common::interfaces;
namespace array = isaacsim::common::array;
namespace sensor = isaacsim::sensors::physics::sensor;
namespace models = isaacsim::sensors::models;
using isaacsim::common::ovstage::NativeActivation;
using isaacsim::common::ovstage::NativeInitialization;
using isaacsim::sensors::integration::testing::MockSimulationData;
using isaacsim::sensors::integration::testing::WarmupModel;
using outputs::details::g_kFrameIdAttribute;
using outputs::details::g_kFrameSchemaVersionAttribute;
using outputs::details::g_kFrameValidAttribute;
using outputs::details::g_kOutputSchemaVersion;

constexpr std::array<double, 3> g_kGravity{ 0.0, 0.0, -9.81 };

/** The IMU and joint state models, with the IMU under ``g_kGravity``. */
isaacsim::sensors::interfaces::SensorModels imuAndJointStateModels()
{
    return { std::make_shared<sensor::Imu>(models::vec3(g_kGravity[0], g_kGravity[1], g_kGravity[2])),
             std::make_shared<sensor::JointState>() };
}

constexpr int g_kBodySteps = 6;

/** The ``shape`` of a field that has no data. */
std::vector<double> missing()
{
    return { static_cast<double>(outputs::details::g_kMissingDimension) };
}

/** A product's selection: each RenderVar it selects, as (sourceName, prim path). */
using Selection = std::vector<std::pair<std::string, std::string>>;

/**
 * ``scene`` with each product of ``selections`` selecting only its listed RenderVars, each of which takes the listed
 * sourceName.
 */
std::string selecting(const std::map<std::string, Selection>& selections, std::string scene = g_kScene)
{
    // Where the definition of the prim at ``path``, a child of /Render or of a product, starts.
    const auto definition = [&scene](const std::string& path)
    {
        const size_t parent = path.rfind('/');
        const size_t start =
            parent > 0 ?
                scene.find("\"" + path.substr(path.rfind('/', parent - 1) + 1, parent - path.rfind('/', parent - 1) - 1) +
                           "\"") :
                0;
        return scene.find("\"" + path.substr(parent + 1) + "\"", start);
    };
    for (const auto& [product, selection] : selections)
    {
        std::string targets;
        for (const auto& [source, path] : selection)
        {
            targets += (targets.empty() ? "<" : ", <") + path + ">";
            const size_t value = scene.find("sourceName = \"", definition(path)) + 14;
            scene.replace(value, scene.find('"', value) - value, source);
        }
        const size_t at = scene.find("rel orderedVars = [", definition(product)) + 19;
        scene.replace(at, scene.find(']', at) - at, targets);
    }
    return scene;
}

/**
 * Initializes @p participant on @p stage, reactive when @p reactive is true, and runs its time-zero activation, which
 * fixes the time origin.
 */
void start(SensorParticipant& participant, Stage& stage, bool reactive = false)
{
    {
        auto initialized = participant.initializeNative(stage.initialization(reactive));
        REQUIRE_MESSAGE(initialized.hasValue(), initialized.getError().message);
    }
    const uint64_t floor = stage.initialFloor;
    REQUIRE(participant.executeNative(activation(floor, floor + 1, 0, 0)).hasValue());
}

/** Runs one activation of ``participant`` after its time-zero one, and returns the ordinal its frames are read at. */
uint64_t stepOnce(SensorParticipant& participant, Stage& stage)
{
    const uint64_t ordinal = stage.initialFloor + 2;
    stage.seal(ordinal);
    auto executed = participant.executeNative(activation(ordinal, ordinal + 1, g_kDtNs, g_kDtNs));
    REQUIRE_MESSAGE(executed.hasValue(), executed.getError().message);
    stage.seal(ordinal + 1);
    return ordinal + 1;
}

/**
 * The IMU scene, whose IMU on A samples at 25 Hz, every fourth step of physics at 100 Hz; the one on B has the schema
 * default and samples at every physics step.
 */
std::string sceneWithSlowImuA()
{
    std::string scene = g_kScene;
    const std::string camera = "def Camera \"Imu\"\n        {\n        }";
    const size_t imuOfA = scene.find(camera, scene.find("def Xform \"A\""));
    REQUIRE(imuOfA < scene.find("def Xform \"B\""));
    scene.replace(imuOfA, camera.size(),
                  "def Camera \"Imu\"\n        {\n            double2 omni:sensor:frameRate = (25, 1)\n        }");
    return scene;
}

/**
 * ``scene``, whose product /Render/``productName`` authors the attribute ``declaration`` (a line of USDA) in place of
 * the one of that name, if it has one; an empty declaration removes its provider token.
 */
std::string sceneWithProductAttribute(const std::string& declaration,
                                      const std::string& productName = "AImu",
                                      std::string scene = g_kScene)
{
    const std::string product = "    def RenderProduct \"" + productName + "\"\n    {\n";
    const size_t at = scene.find(product);
    REQUIRE(at != std::string::npos);
    const std::string declared =
        declaration.empty() ?
            std::string("isaac:sensor:provider ") :
            declaration.substr(declaration.find(' ') + 1, declaration.find(" =") - declaration.find(' '));
    const size_t existing = scene.find(declared, at);
    if (existing < scene.find("def RenderVar", at))
    {
        const size_t line = scene.rfind('\n', existing) + 1;
        scene.erase(line, scene.find('\n', existing) + 1 - line);
    }
    if (!declaration.empty())
    {
        scene.insert(at + product.size(), "        " + declaration + "\n");
    }
    return scene;
}

/**
 * Writes ``values`` to ``attribute`` of the RenderProduct ``product`` at the unsealed ``ordinal``, as an edit of the
 * stage between two activations.
 */
void author(Stage& stage,
            const std::string& product,
            const std::string& attribute,
            const interfaces::Values& values,
            uint64_t ordinal)
{
    auto written = stage.state->write(interfaces::Query(std::vector<std::string>{ product }), attribute, values, ordinal);
    REQUIRE_MESSAGE(written.hasValue(), written.getError().message);
}

/** One boolean, as ``isaac:sensor:enabled`` holds it. */
interfaces::Values boolValue(bool value)
{
    return interfaces::Values(array::Array(std::vector<uint8_t>{ static_cast<uint8_t>(value) }, array::Dtype::Bool()));
}

/** One host, as ``isaac:sensor:host`` holds it. */
interfaces::Values hostValue(uint32_t value)
{
    return interfaces::Values(array::Array(std::vector<uint32_t>{ value }));
}

/** One provider token, as ``isaac:sensor:provider`` holds it. */
interfaces::Values tokenValue(const std::string& value)
{
    return interfaces::Values(interfaces::Values::StringList{ value });
}

// The body turned +90 degrees about z: body x points along world +y and body y along world -x. Rows are the body axes
// in world coordinates, so a world vector maps to the body frame as g_kBodyAxes * vector.
constexpr double g_kBodyAxes[3][3] = { { 0.0, 1.0, 0.0 }, { -1.0, 0.0, 0.0 }, { 0.0, 0.0, 1.0 } };
constexpr double g_kPi = 3.14159265358979323846;
const std::array<double, 4> g_kBodyOrientation{ 0.0, 0.0, std::sin(g_kPi / 4), std::cos(g_kPi / 4) }; // x, y, z, w
// World-frame acceleration (m/s^2, as the engine reports it: gravity included) and angular velocity (deg/s, converted
// in bodyState) per step; every component differs, so a swap shows.
constexpr std::array<std::array<double, 3>, g_kBodySteps> g_kAccelerations{ {
    { 0.6, 0.2, -9.3 },
    { 1.8, -0.4, -9.9 },
    { 0.2, -0.6, -8.6 },
    { 2.4, 0.2, -10.4 },
    { 0.2, 0.2, -9.0 },
    { 0.4, 0.6, -9.7 },
} };
constexpr std::array<std::array<double, 3>, g_kBodySteps> g_kAngularDegrees{ {
    { 10.0, -20.0, 30.0 },
    { 15.0, -25.0, 35.0 },
    { 20.0, 5.0, -40.0 },
    { 45.0, 90.0, -180.0 },
    { 50.0, 95.0, -170.0 },
    { 55.0, 100.0, -160.0 },
} };

/** The body state physics would report at ``step``. */
models::RigidBodyState bodyState(int step)
{
    models::RigidBodyState state;
    state.orientation =
        models::quat(g_kBodyOrientation[0], g_kBodyOrientation[1], g_kBodyOrientation[2], g_kBodyOrientation[3]);
    state.linearAcceleration =
        models::vec3(g_kAccelerations[step][0], g_kAccelerations[step][1], g_kAccelerations[step][2]);
    state.angularVelocity =
        models::vec3(g_kAngularDegrees[step][0] * g_kPi / 180.0, g_kAngularDegrees[step][1] * g_kPi / 180.0,
                     g_kAngularDegrees[step][2] * g_kPi / 180.0);
    return state;
}

struct Sample
{
    std::array<double, 3> specificForce;
    std::array<double, 3> angularVelocity;
    std::array<double, 4> orientation; // (x, y, z, w)
};

struct Run
{
    std::vector<bool> valid; // whether the IMUs' frames hold a value, per activation, equal across the IMUs
    std::vector<std::vector<Sample>> samples; // per activation, per IMU
    std::optional<interfaces::Status> error; // what stopped the run, if anything
    int closes = 0; // close attempts it took
};

/**
 * The deadline of a participant whose steps are not slow on purpose, far above any routine step. Under a short one, a
 * loaded machine can leave too little of it after an activation adds or removes sensors, which then steps at the next
 * activation instead.
 */
const interfaces::Duration g_kDeadline = std::chrono::seconds(10);

/**
 * A sensor participant whose provider fails as ``faults`` says and reads bodies from ``world``, a mock engine
 * context that the provider declares its IMUs' bodies in when it is created. It activates at ``rate`` when attached at
 * a fixed rate. With ``warmup``, each IMU has history; without it, each IMU is the built-in one. It serves the
 * products of ``host``. The provider's flags are set as in ``traits``, so it can pose as a renderer's. Its resets fail
 * as
 * ``resetFaults`` says, and ``resetLog``, when set, receives the time of each.
 */
struct ProviderTraits
{
    bool observesPhysicsBodies = false; ///< SensorProvider::observesPhysicsBodies of the provider.
    bool writesStage = true; ///< SensorProvider::writesStage of the provider.
};

std::shared_ptr<SensorParticipant> makeParticipant(const std::map<uint64_t, Fault>& faults,
                                                   uint32_t maxFailedSteps,
                                                   std::shared_ptr<MockSimulationData> world,
                                                   interfaces::RationalRate rate = { 60, 1 },
                                                   bool warmup = true,
                                                   uint32_t host = 0,
                                                   std::optional<interfaces::Duration> deadline = g_kDeadline,
                                                   ProviderTraits traits = {},
                                                   std::map<uint64_t, ResetFault> resetFaults = {},
                                                   std::shared_ptr<std::vector<double>> resetLog = nullptr,
                                                   const std::function<void(SensorParticipant::Options&)>& configure = {},
                                                   std::shared_ptr<SlotFaults> cleanup = nullptr)
{
    for (const auto& imu : g_kImus)
    {
        world->addBody(imu, bodyState(0));
        world->setAppliedSchemas(imu, { sensor::g_kImuSchema });
    }
    // With ``warmup``, wrap the ideal IMU, which keeps no history, in one that returns no sample at its first step
    // after creation or reset: most scenarios below are about how the participant handles a sensor with history.
    isaacsim::sensors::interfaces::SensorModels models;
    for (const auto& model : imuAndJointStateModels())
    {
        models.push_back(warmup ? std::make_shared<WarmupModel>(model) : model);
    }
    auto physics = sensor::makePhysicsProvider(world, "test.participant", models);
    REQUIRE(physics.hasValue());
    const SensorParticipant::Provider inner = *physics.getValue().release();
    SensorParticipant::Provider provider{
        createFaultyProvider(inner.bundle, inner.destroy, faults, resetFaults, resetLog, cleanup), &destroyFaultyProvider
    };
    provider.observesPhysicsBodies = traits.observesPhysicsBodies;
    provider.writesStage = traits.writesStage;
    SensorParticipant::Providers providers;
    providers.emplace("physics", SensorParticipant::ProviderHandle(provider));
    SensorParticipant::Options options;
    options.maxFailedSteps = maxFailedSteps;
    options.deadline = deadline;
    options.host = host;
    if (configure)
    {
        configure(options);
    }
    auto created = SensorParticipant::create(world, rate, "imu_sensor", std::move(providers), options);
    REQUIRE_MESSAGE(created.hasValue(), created.getError().message);
    return created.getValue();
}

/** How a run() resets its providers, beyond the step faults. */
struct ResetSetup
{
    std::map<uint64_t, ResetFault> faults{}; ///< By reset call.
    std::shared_ptr<std::vector<double>> log{}; ///< Receives the time of each reset call, when set.
    interfaces::Duration deadline = g_kDeadline; ///< The participant's deadline.
    std::shared_ptr<SlotFaults> cleanup{}; ///< How its cleanup calls fail, when set.
    std::function<void(SensorParticipant::Options&)> configure{}; ///< Sets other limits, when set.
};

/**
 * Run ``steps`` activations against ``faults``. From step ``resumeAt`` on, the activations carry a new epoch. The
 * provider's resets behave as ``resets`` says.
 */
Run run(const std::map<uint64_t, Fault>& faults,
        uint32_t maxFailedSteps,
        size_t steps,
        size_t resumeAt = std::numeric_limits<size_t>::max(),
        const ResetSetup& resets = {})
{
    Stage stage;
    const uint64_t floor = stage.initialFloor;
    auto world = std::make_shared<MockSimulationData>();
    auto participant = makeParticipant(faults, maxFailedSteps, world, { 60, 1 }, true, 0, resets.deadline, {},
                                       resets.faults, resets.log, resets.configure, resets.cleanup);
    // The time-zero activation steps nothing.
    start(*participant, stage);

    Run result;
    // The next sensor:frame:frameId of each RenderVar: each activation below publishes or invalidates every one.
    std::map<std::string, uint64_t> nextFrameId;
    for (size_t step = 0; step < steps; ++step)
    {
        const uint64_t ordinal = floor + 2 + 2 * step; // physics publishes here; the participant writes one above
        for (auto& body : world->bodies)
        {
            body.second = bodyState(static_cast<int>(step % g_kBodySteps));
        }
        stage.seal(ordinal);
        const int64_t timeNs = static_cast<int64_t>(step + 1) * g_kDtNs;
        auto executed =
            participant->executeNative(activation(ordinal, ordinal + 1, timeNs, g_kDtNs, step >= resumeAt ? 1 : 0));
        if (!executed)
        {
            result.error = executed.getError();
            break;
        }
        stage.seal(ordinal + 1);

        std::vector<Sample> samples;
        bool first = true;
        bool valid = false;
        for (const auto& product : g_kProductPaths)
        {
            const FrameRead force = stage.frame(product, "SpecificForce", ordinal + 1);
            const FrameRead angular = stage.frame(product, "AngularVelocity", ordinal + 1);
            const FrameRead orientation = stage.frame(product, "Orientation", ordinal + 1);
            const bool flag = force.ok;
            if (first)
            {
                valid = flag;
            }
            first = false;
            CHECK_MESSAGE(flag == valid, "step " << step << ": the IMUs disagree on validity");
            CHECK(angular.ok == flag);
            CHECK(orientation.ok == flag);
            if (flag)
            {
                CHECK(force.time == timeNs);
            }
            for (const char* source : { "SpecificForce", "AngularVelocity", "Orientation" })
            {
                const std::string path = varOf(product, source);
                INFO("step " << step << ", " << path);
                const OutputRead current = stage.output(path, source, "", ordinal + 1);
                CHECK(current.frameId == nextFrameId[path]++);
                if (current.valid)
                {
                    REQUIRE(current.values);
                    CHECK(current.shape == std::vector<double>{ static_cast<double>(current.values->size()) });
                }
                else if (current.shape)
                {
                    // A field written before has no stale data while the frame is invalid.
                    CHECK(*current.shape == missing());
                    CHECK(current.values == std::vector<double>{});
                }
            }
            Sample sample{};
            if (flag)
            {
                std::copy(force.values.begin(), force.values.end(), sample.specificForce.begin());
                std::copy(angular.values.begin(), angular.values.end(), sample.angularVelocity.begin());
                std::copy(orientation.values.begin(), orientation.values.end(), sample.orientation.begin());
            }
            samples.push_back(sample);
        }
        result.valid.push_back(valid);
        result.samples.push_back(std::move(samples));
    }
    // A step still running blocks close; it reports so and succeeds on a later retry.
    for (;;)
    {
        ++result.closes;
        auto closed = participant->close();
        if (closed)
        {
            break;
        }
        CHECK_MESSAGE(closed.getError().message.find("retry close") != std::string::npos, closed.getError().message);
        REQUIRE(result.closes < 10);
    }
    participant.reset();
    return result;
}

/** Specific force and angular velocity in the body frame for a sample at ``step``: the step's acceleration less
 * gravity. */
void expected(int step, std::array<double, 3>& force, std::array<double, 3>& angular)
{
    const auto& now = g_kAccelerations[step % g_kBodySteps];
    std::array<double, 3> world{}, rate{};
    for (int axis = 0; axis < 3; ++axis)
    {
        world[axis] = now[axis] - g_kGravity[axis];
        rate[axis] = g_kAngularDegrees[step % g_kBodySteps][axis] * g_kPi / 180.0;
    }
    for (int row = 0; row < 3; ++row)
    {
        force[row] = g_kBodyAxes[row][0] * world[0] + g_kBodyAxes[row][1] * world[1] + g_kBodyAxes[row][2] * world[2];
        angular[row] = g_kBodyAxes[row][0] * rate[0] + g_kBodyAxes[row][1] * rate[1] + g_kBodyAxes[row][2] * rate[2];
    }
}

/** Every valid sample must carry the right values: a valid flag on a wrong value is the worst failure. */
void checkValues(const Run& result)
{
    for (size_t step = 0; step < result.valid.size(); ++step)
    {
        if (!result.valid[step])
        {
            continue;
        }
        std::array<double, 3> force{}, angular{};
        expected(static_cast<int>(step), force, angular);
        for (const Sample& sample : result.samples[step])
        {
            INFO("step " << step);
            for (int axis = 0; axis < 3; ++axis)
            {
                CHECK(sample.specificForce[axis] == doctest::Approx(force[axis]).epsilon(1e-4).scale(1.0));
                CHECK(sample.angularVelocity[axis] == doctest::Approx(angular[axis]).epsilon(1e-5).scale(1.0));
            }
            // The engine's (x, y, z, w) is published in the same order.
            for (int lane = 0; lane < 4; ++lane)
            {
                CHECK(sample.orientation[lane] == doctest::Approx(g_kBodyOrientation[lane]).epsilon(1e-9).scale(1.0));
            }
        }
    }
}

struct Scenario
{
    const char* name;
    std::map<uint64_t, Fault> faults; // by provider step call (1-based)
    std::vector<bool> valid; // whether the IMUs' frames hold a value, per activation, the same for both IMUs
};

// Each activation makes one step call unless it steps nothing (waiting for a timed-out step) or a reset makes it step
// twice. The run lasts as many activations as listed. The first sample, and the first after a reset, have no history.
const std::vector<Scenario>& scenarios()
{
    static const std::vector<Scenario> s_kAll{
        // No fault: every sample after the first is valid.
        { "none", {}, { false, true, true, true, true, true } },
        // The fetch of activation 3 fails after the provider did its work, so activation 4 is valid again.
        { "fetch_failed", { { 4, Fault::eFetchFailed } }, { false, true, true, false, true, true } },
        // ovsensors rejects activation 3's results as malformed; the provider did resolve it, so 4 is valid.
        { "malformed", { { 4, Fault::eMalformed } }, { false, true, true, false, true, true } },
        // Activation 3's fetch times out. Activation 4 retires it, but it was resolved from activation 4's stage data,
        // so the participant resets: activation 4 has no history and 5 is valid.
        { "fetch_timeout", { { 4, Fault::eFetchTimeout } }, { false, true, true, false, false, true } },
        // Activation 3's step stays unresolved for four fetches: activations 4-6 step nothing while it is pending,
        // activation 7 retires it and resets, and activation 8 is valid.
        { "fetch_stall", { { 4, Fault::eFetchStall } }, { false, true, true, false, false, false, false, false, true } },
        // The provider requires a reset at activation 3: ovsensors fails both sensors' groups for that step and
        // refuses the next step, so activation 4 resets and steps again, without history; 5 is valid.
        { "step_reset", { { 4, Fault::eStepReset } }, { false, true, true, false, false, true } },
        // A reset required behind a stalled step: activation 2 stalls until activation 6 retires it and resets; the
        // provider then requires a reset on that very step (call 4), so activation 7 resets again; 8 is valid.
        { "stall_then_reset",
          { { 3, Fault::eFetchStall }, { 4, Fault::eStepReset } },
          { false, true, false, false, false, false, false, false, true } },
    };
    return s_kAll;
}

} // namespace

TEST_CASE("failed, malformed, timed-out and stalled steps and a required reset invalidate every sensor and recover")
{
    for (const Scenario& scenario : scenarios())
    {
        INFO("scenario " << scenario.name);
        const Run result = run(scenario.faults, 10, scenario.valid.size());
        if (result.error)
        {
            FAIL_CHECK("the participant stopped: " << result.error->message);
        }
        CHECK(result.valid == scenario.valid);
        CHECK(result.closes == 1);
        checkValues(result);
    }
}

TEST_CASE("a step still stalled does not use up the failure or reset budgets")
{
    // A stalled step makes three activations wait, which must not count as failures or resets: budgets of 2 survive
    // them, and releasing the step counts one reset.
    ResetSetup setup;
    setup.configure = [](SensorParticipant::Options& options) { options.maxResets = 2; };
    const Run result = run({ { 4, Fault::eFetchStall } }, 2, 9, std::numeric_limits<size_t>::max(), setup);
    CHECK(!result.error);
    CHECK(result.valid == std::vector<bool>{ false, true, true, false, false, false, false, false, true });
    checkValues(result);
}

TEST_CASE("a release that a provider's cleanup fails is repeated with the same step, up to the cleanup limit")
{
    struct Case
    {
        const char* name;
        std::deque<ovsensors_api_status_t> releases;
        bool fails;
    };
    const std::vector<Case> cases{
        { "a retryable failure is repeated, and close succeeds",
          { OVSENSORS_API_INTERNAL, OVSENSORS_API_OP_FAILED },
          false },
        { "a release ovsensors no longer knows counts as done", { OVSENSORS_API_INVALID_HANDLE }, false },
        { "eleven failures in a row fail the run", std::deque<ovsensors_api_status_t>(11, OVSENSORS_API_INTERNAL), true },
        { "BUSY counts as a failure", std::deque<ovsensors_api_status_t>(11, OVSENSORS_API_BUSY), true },
    };
    for (const Case& scenario : cases)
    {
        CAPTURE(scenario.name);
        ResetSetup setup;
        setup.cleanup = std::make_shared<SlotFaults>(SlotFaults{ scenario.releases });
        const Run result = run({}, 10, 14, std::numeric_limits<size_t>::max(), setup);
        CHECK(result.error.has_value() == scenario.fails);
        CHECK(result.closes == 1);
        CHECK(setup.cleanup->release.empty());
    }
}

TEST_CASE("an unmap that a provider's cleanup fails is repeated, does not fail the run, and keeps a reset waiting")
{
    struct Case
    {
        const char* name;
        std::deque<ovsensors_api_status_t> unmaps;
        bool resets;
    };
    const std::vector<Case> cases{
        { "a retryable failure is repeated", { OVSENSORS_API_INTERNAL, OVSENSORS_API_BUSY }, false },
        { "RESET_REQUIRED also resets the providers", { OVSENSORS_API_RESET_REQUIRED }, true },
    };
    for (const Case& scenario : cases)
    {
        CAPTURE(scenario.name);
        ResetSetup setup;
        setup.log = std::make_shared<std::vector<double>>();
        setup.cleanup = std::make_shared<SlotFaults>(SlotFaults{ {}, scenario.unmaps });
        const Run result = run({}, 10, 14, std::numeric_limits<size_t>::max(), setup);
        CHECK_FALSE(result.error.has_value());
        CHECK(result.closes == 1);
        CHECK(setup.log->empty() != scenario.resets);
    }
}

TEST_CASE("close unmaps the kept mappings before it destroys the instance, up to the cleanup limit")
{
    Stage stage;
    auto cleanup = std::make_shared<SlotFaults>();
    auto participant = makeParticipant(
        {}, 10, std::make_shared<MockSimulationData>(), { 60, 1 }, false, 0, g_kDeadline, {}, {}, nullptr, {}, cleanup);
    start(*participant, stage);
    cleanup->unmap.assign(1000, OVSENSORS_API_INTERNAL);
    stage.seal(stage.initialFloor + 2);
    REQUIRE(participant->executeNative(activation(stage.initialFloor + 2, stage.initialFloor + 3, g_kDtNs, g_kDtNs))
                .hasValue());
    std::vector<std::string> messages;
    while (messages.size() < 12 && (messages.empty() || messages.back().find("times in a row") == std::string::npos))
    {
        auto refused = participant->close();
        REQUIRE_FALSE(refused.hasValue());
        messages.push_back(refused.getError().message);
    }
    CHECK(messages.front().find("output mappings or sensors are not released yet; retry close") != std::string::npos);
    CHECK(messages.back().find("unmap an output failed 11 times in a row (INTERNAL)") != std::string::npos);
    cleanup->unmap.clear();
    CHECK(participant->close().hasValue());
}

TEST_CASE("a wait longer than the wait limit fails the run")
{
    ResetSetup setup;
    setup.configure = [](SensorParticipant::Options& options) { options.waitLimit = interfaces::Duration::zero(); };
    const Run result = run({ { 4, Fault::eFetchStall } }, 10, 9, std::numeric_limits<size_t>::max(), setup);
    REQUIRE(result.error);
    CHECK(result.error->message.find("waited longer than 0 ms: waiting for a timed-out step to finish") !=
          std::string::npos);
}

TEST_CASE("an idle activation stops the wait clock, so a product enabled later is not failed at once")
{
    // A stalled step makes activations 2-4 wait; the products are disabled meanwhile, and once the step is released the
    // participant serves nothing. Enabled again after longer than the wait limit, they wait for a reset that times
    // out: a wait that starts then, not at activation 2.
    Stage stage;
    auto participant =
        makeParticipant({ { 1, Fault::eFetchStall } }, 10, std::make_shared<MockSimulationData>(), { 60, 1 }, false, 0,
                        g_kDeadline, {}, { { 1, ResetFault::eTimeout }, { 2, ResetFault::eTimeout } }, nullptr,
                        [](SensorParticipant::Options& options) { options.waitLimit = std::chrono::milliseconds(200); });
    start(*participant, stage);
    for (int step = 1; step <= 7; ++step)
    {
        CAPTURE(step);
        const uint64_t ordinal = stage.initialFloor + 2 * static_cast<uint64_t>(step);
        if (step == 3 || step == 6)
        {
            for (const std::string& product : g_kProductPaths)
            {
                author(stage, product, "isaac:sensor:enabled", boolValue(step == 6), ordinal);
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(step == 6 ? 300 : 0));
        }
        stage.seal(ordinal);
        auto executed = participant->executeNative(activation(ordinal, ordinal + 1, step * g_kDtNs, g_kDtNs));
        REQUIRE_MESSAGE(executed.hasValue(), executed.getError().message);
        stage.seal(ordinal + 1);
    }
    CHECK(participant->close().hasValue());
}

TEST_CASE("an activation whose added sensors leave too little of the deadline steps at the next one, over both")
{
    // Activation 2's step takes 1.2 s. At activation 3 BImu is enabled, whose first step has a 1 s deadline: less than
    // the measured step, so the activation writes nothing and the next one would step over both intervals. With the
    // epoch changed at activation 4, the providers reset to its start instead, and it steps over its own interval.
    for (const bool resumed : { false, true })
    {
        CAPTURE(resumed);
        Stage stage(sceneWithProductAttribute("bool isaac:sensor:enabled = false", "BImu").c_str());
        auto participant = makeParticipant({ { 2, Fault::eFetchSlow } }, 10, std::make_shared<MockSimulationData>(),
                                           { 60, 1 }, false, 0, std::chrono::milliseconds(1500), {}, {}, nullptr,
                                           [](SensorParticipant::Options& options)
                                           { options.firstStepDeadline = std::chrono::seconds(1); });
        start(*participant, stage);
        const uint64_t floor = stage.initialFloor;
        std::vector<bool> wrote;
        for (int step = 1; step <= 4; ++step)
        {
            const uint64_t ordinal = floor + 2 * static_cast<uint64_t>(step);
            if (step == 3)
            {
                author(stage, g_kProductPaths[1], "isaac:sensor:enabled", boolValue(true), ordinal);
            }
            stage.seal(ordinal);
            auto executed = participant->executeNative(
                activation(ordinal, ordinal + 1, step * g_kDtNs, g_kDtNs, resumed && step == 4 ? 1 : 0));
            REQUIRE_MESSAGE(executed.hasValue(), executed.getError().message);
            wrote.push_back(executed.getValue());
            stage.seal(ordinal + 1);
        }
        CHECK(wrote == std::vector<bool>{ true, true, false, true });
        for (const std::string& product : g_kProductPaths)
        {
            const FrameRead frame = stage.frame(product, "SpecificForce", floor + 9);
            CHECK(frame.ok);
            CHECK(frame.time == 4 * g_kDtNs);
        }
        CHECK(participant->close().hasValue());
    }
}

TEST_CASE("a sensor whose destroy fails is destroyed again, and its product is served again only after that")
{
    // AImu is disabled at activation 2 and enabled again at 3; its destroy fails until the end of activation 3, so the
    // product is created again only at activation 4. Close then waits for a sensor whose destroy fails.
    Stage stage;
    auto faults = std::make_shared<SlotFaults>();
    faults->destroySensor = { OVSENSORS_API_INTERNAL, OVSENSORS_API_OP_FAILED, OVSENSORS_API_INTERNAL };
    auto participant = makeParticipant(
        {}, 10, std::make_shared<MockSimulationData>(), { 60, 1 }, false, 0, g_kDeadline, {}, {}, nullptr, {}, faults);
    start(*participant, stage);
    std::vector<int64_t> times;
    for (int step = 1; step <= 4; ++step)
    {
        const uint64_t ordinal = stage.initialFloor + 2 * static_cast<uint64_t>(step);
        if (step == 2 || step == 3)
        {
            author(stage, g_kProductPaths[0], "isaac:sensor:enabled", boolValue(step == 3), ordinal);
        }
        stage.seal(ordinal);
        REQUIRE(participant->executeNative(activation(ordinal, ordinal + 1, step * g_kDtNs, g_kDtNs)).hasValue());
        stage.seal(ordinal + 1);
        times.push_back(stage.frame(g_kProductPaths[0], "SpecificForce", ordinal + 1).time);
    }
    CHECK(times == std::vector<int64_t>{ g_kDtNs, g_kDtNs, g_kDtNs, 4 * g_kDtNs });
    faults->destroySensor = { OVSENSORS_API_INTERNAL };
    auto refused = participant->close();
    REQUIRE_FALSE(refused.hasValue());
    CHECK(refused.getError().message.find("retry close") != std::string::npos);
    CHECK(participant->close().hasValue());
}

TEST_CASE("a cleanup call fails the run past its limit, counting its first failure")
{
    // AImu is disabled at activation 2: its destroy fails when it is removed, after the maps, and at activation 3's
    // start, the third failure in a row, past a limit of two.
    Stage stage;
    auto faults = std::make_shared<SlotFaults>();
    faults->destroySensor.assign(3, OVSENSORS_API_INTERNAL);
    auto participant = makeParticipant(
        {}, 10, std::make_shared<MockSimulationData>(), { 60, 1 }, false, 0, g_kDeadline, {}, {}, nullptr,
        [](SensorParticipant::Options& options) { options.maxCleanupRetries = 2; }, faults);
    start(*participant, stage);
    std::optional<interfaces::Status> error;
    int step = 1;
    for (; step <= 3 && !error; ++step)
    {
        const uint64_t ordinal = stage.initialFloor + 2 * static_cast<uint64_t>(step);
        if (step == 2)
        {
            author(stage, g_kProductPaths[0], "isaac:sensor:enabled", boolValue(false), ordinal);
        }
        stage.seal(ordinal);
        auto executed = participant->executeNative(activation(ordinal, ordinal + 1, step * g_kDtNs, g_kDtNs));
        error = executed ? std::nullopt : std::optional<interfaces::Status>(executed.getError());
        stage.seal(ordinal + 1);
    }
    REQUIRE(error);
    CHECK(step == 4);
    CHECK_MESSAGE(error->message.find("destroy sensor /Render/AImu failed 3 times in a row") != std::string::npos,
                  error->message);
    CHECK(faults->destroySensor.empty());
    CHECK(participant->close().hasValue());
}

TEST_CASE("with no cleanup retries, a failed destroy or unmap fails the run, and a sensor is destroyed once only")
{
    // AImu's destroy fails when it is disabled at activation 2: the run fails, and close destroys it once more, from
    // the kept sensors only, then BImu.
    Stage stage;
    auto faults = std::make_shared<SlotFaults>();
    faults->destroySensor = { OVSENSORS_API_INTERNAL };
    const auto noRetries = [](SensorParticipant::Options& options) { options.maxCleanupRetries = 0; };
    auto participant = makeParticipant({}, 10, std::make_shared<MockSimulationData>(), { 60, 1 }, false, 0, g_kDeadline,
                                       {}, {}, nullptr, noRetries, faults);
    start(*participant, stage);
    std::optional<interfaces::Status> error;
    for (int step = 1; step <= 2 && !error; ++step)
    {
        const uint64_t ordinal = stage.initialFloor + 2 * static_cast<uint64_t>(step);
        if (step == 2)
        {
            author(stage, g_kProductPaths[0], "isaac:sensor:enabled", boolValue(false), ordinal);
        }
        stage.seal(ordinal);
        auto executed = participant->executeNative(activation(ordinal, ordinal + 1, step * g_kDtNs, g_kDtNs));
        error = executed ? std::nullopt : std::optional<interfaces::Status>(executed.getError());
        stage.seal(ordinal + 1);
    }
    REQUIRE(error);
    CHECK_MESSAGE(error->message.find("destroy sensor /Render/AImu failed 1 times in a row") != std::string::npos,
                  error->message);
    CHECK(participant->close().hasValue());
    CHECK(faults->destroySensorCalls == 3);
    // An unmap's first failure counts the same way.
    ResetSetup setup;
    setup.cleanup = std::make_shared<SlotFaults>(SlotFaults{ {}, { OVSENSORS_API_INTERNAL } });
    setup.configure = noRetries;
    const Run result = run({}, 10, 3, std::numeric_limits<size_t>::max(), setup);
    REQUIRE(result.error);
    CHECK_MESSAGE(result.error->message.find("unmap an output failed 1 times in a row") != std::string::npos,
                  result.error->message);
}

TEST_CASE("a resumed participant resets, so no sample differentiates across the gap")
{
    // The epoch changes at activation 3: it restarts its history, and the next one is valid again.
    const Run result = run({}, 10, 6, 3);
    CHECK(!result.error);
    CHECK(result.valid == std::vector<bool>{ false, true, true, false, true, true });
    checkValues(result);
}

/** Runs one activation of an IMU participant on ``stage``; the result, and the stage after it. */
interfaces::Result<bool> activateOnce(Stage& stage,
                                      const std::function<void()>& whileOpen = {},
                                      std::optional<uint64_t> startOrdinal = std::nullopt)
{
    const uint64_t floor = startOrdinal.value_or(stage.initialFloor);
    auto world = std::make_shared<MockSimulationData>();
    auto participant = makeParticipant({}, 10, world);
    const NativeInitialization initialization = stage.initialization();
    {
        auto initialized = participant->initializeNative(initialization);
        REQUIRE_MESSAGE(initialized.hasValue(), initialized.getError().message);
    }
    REQUIRE(participant->executeNative(activation(floor, floor + 1, 0, 0)).hasValue());
    for (auto& body : world->bodies)
    {
        body.second = bodyState(0);
    }
    const uint64_t ordinal = floor + 2;
    stage.seal(ordinal);
    auto executed = participant->executeNative(activation(ordinal, ordinal + 1, g_kDtNs, g_kDtNs));
    // The first sample has no history, so a second activation publishes the first valid one.
    if (executed)
    {
        const uint64_t next = ordinal + 2;
        stage.seal(next);
        executed = participant->executeNative(activation(next, next + 1, 2 * g_kDtNs, g_kDtNs));
        stage.seal(next + 1);
        if (executed && whileOpen)
        {
            whileOpen();
        }
    }
    (void)participant->close();
    return executed;
}

TEST_CASE("an output that no RenderVar of the product selects is not written")
{
    // Only the specific force is selected, on both IMUs.
    Stage stage(selecting({ { g_kProductPaths[0], { { "SpecificForce", varOf(g_kProductPaths[0], "SpecificForce") } } },
                            { g_kProductPaths[1], { { "SpecificForce", varOf(g_kProductPaths[1], "SpecificForce") } } } })
                    .c_str());
    const uint64_t last = stage.initialFloor + 5;
    const std::string product = g_kProductPaths[0];
    auto executed = activateOnce(
        stage,
        [&]
        {
            const FrameRead force = stage.frame(product, "SpecificForce", last);
            CHECK(force.ok);
            CHECK(force.values != std::vector<double>{ 0.0, 0.0, 0.0 });
            // Nothing was published where nothing was selected.
            for (const char* source : { "AngularVelocity", "Orientation" })
            {
                CHECK_FALSE(readNumbers(*stage.state, varOf(product, source), g_kFrameValidAttribute, last).hasValue());
            }
        });
    REQUIRE_MESSAGE(executed.hasValue(), executed.getError().message);
}

TEST_CASE("a RenderVar publishes the output its source names, also one the product's other RenderVars leave out")
{
    // The RenderVar at A's SpecificForce path names CoordinateAcceleration, an output of every IMU sample.
    const std::string var = varOf(g_kProductPaths[0], "SpecificForce");
    Stage stage(selecting({ { g_kProductPaths[0], { { "CoordinateAcceleration", var } } } }).c_str());
    const uint64_t last = stage.initialFloor + 5;
    auto executed = activateOnce(stage,
                                 [&]
                                 {
                                     // The warm-up activation invalidated it, then the second published it.
                                     const OutputRead current = stage.output(var, "CoordinateAcceleration", "", last);
                                     CHECK(current.valid);
                                     CHECK(current.frameId == 1);
                                     REQUIRE(current.values);
                                     CHECK(current.values->size() == 3);
                                     CHECK(current.shape == std::vector<double>{ 3 });
                                     // Only the output its source names is written.
                                     CHECK_FALSE(stage.output(var, "SpecificForce", "", last).values);
                                 });
    REQUIRE_MESSAGE(executed.hasValue(), executed.getError().message);
}

TEST_CASE("a new participant continues the frame identities that an earlier one published")
{
    Stage stage;
    const std::string var = varOf(g_kProductPaths[0], "SpecificForce");
    REQUIRE(activateOnce(stage).hasValue());
    CHECK(stage.read(var, g_kFrameIdAttribute, stage.initialFloor + 5) == std::vector<double>{ 1 });
    const uint64_t firstOrdinal = stage.initialFloor + 6;
    auto executed = activateOnce(
        stage,
        [&]
        {
            CHECK(stage.read(var, g_kFrameValidAttribute, firstOrdinal + 5) == std::vector<double>{ 1 });
            CHECK(stage.read(var, g_kFrameIdAttribute, firstOrdinal + 5) == std::vector<double>{ 3 });
        },
        firstOrdinal);
    REQUIRE_MESSAGE(executed.hasValue(), executed.getError().message);
}

TEST_CASE("a frame identity overwritten after the input ordinal defers its product, which resumes from it later")
{
    Stage stage;
    const std::string var = varOf(g_kProductPaths[0], "SpecificForce");
    const interfaces::Query query(std::vector<std::string>{ var });
    const auto writeFrameId = [&](uint64_t ordinal, uint64_t id)
    {
        auto written = stage.state->write(
            query, g_kFrameIdAttribute, interfaces::Values(array::Array(std::vector<uint64_t>{ id })), ordinal);
        REQUIRE_MESSAGE(written.hasValue(), written.getError().message);
        stage.seal(ordinal);
    };
    writeFrameId(stage.initialFloor + 1, 7);
    const auto initialization = stage.initialization();
    writeFrameId(initialization.inputOrdinal + 1, 8);

    // The read at the input ordinal cannot see past the later write, so the product is not served yet; the
    // participant initializes, and the next activation serves it, continuing from the newer identity.
    auto participant = makeParticipant({}, 10, std::make_shared<MockSimulationData>());
    auto initialized = participant->initializeNative(initialization);
    REQUIRE_MESSAGE(initialized.hasValue(), initialized.getError().message);
    stage.seal(initialization.inputOrdinal + 2);
    REQUIRE(
        participant->executeNative(activation(initialization.inputOrdinal + 2, initialization.inputOrdinal + 3, 0, 0))
            .hasValue());
    stage.seal(initialization.inputOrdinal + 3);
    const uint64_t ordinal = initialization.inputOrdinal + 4;
    stage.seal(ordinal);
    auto executed = participant->executeNative(activation(ordinal, ordinal + 1, g_kDtNs, g_kDtNs));
    REQUIRE_MESSAGE(executed.hasValue(), executed.getError().message);
    stage.seal(ordinal + 1);
    CHECK(stage.read(var, g_kFrameIdAttribute, ordinal + 1) == std::vector<double>{ 9 });
    CHECK(participant->close().hasValue());
}

TEST_CASE("a new participant marks the output arrays that an earlier one left missing, also of another AOV")
{
    const std::string var = varOf(g_kProductPaths[0], "SpecificForce");
    // The earlier run publishes the angular velocity on the RenderVar.
    Stage stage(selecting({ { g_kProductPaths[0], { { "AngularVelocity", var } } } }).c_str());
    REQUIRE(activateOnce(stage).hasValue());
    const uint64_t firstOrdinal = stage.initialFloor + 6;
    CHECK_FALSE(stage.state->listAttributes(var, "sensor:output:AngularVelocity:", firstOrdinal - 1).getValue().empty());
    // The later run publishes the specific force there: no field of the earlier AOV reads as current.
    author(stage, var, "sourceName", interfaces::Values(interfaces::Values::StringList{ "SpecificForce" }), firstOrdinal);
    stage.seal(firstOrdinal);
    auto executed = activateOnce(
        stage,
        [&]
        {
            const OutputRead earlier = stage.output(var, "AngularVelocity", "", firstOrdinal + 5);
            CHECK(earlier.shape == missing());
            CHECK(earlier.values == std::vector<double>{});
            const OutputRead current = stage.output(var, "SpecificForce", "", firstOrdinal + 5);
            CHECK(current.valid);
            CHECK(current.frameId == 3);
            CHECK(current.shape == std::vector<double>{ 3 });
        },
        firstOrdinal);
    REQUIRE_MESSAGE(executed.hasValue(), executed.getError().message);
}

TEST_CASE("a restarted participant publishes its first sample and invalidates the earlier frame of a held sensor")
{
    // The IMU on A samples at 25 Hz, every fourth step of physics at 100 Hz; the one on B samples at every step. Both
    // are built-in IMUs, which are valid at their first sample.
    const std::string scene = sceneWithSlowImuA();
    Stage stage(scene.c_str());
    const std::string a = varOf(g_kProductPaths[0], "SpecificForce");
    const std::string b = varOf(g_kProductPaths[1], "SpecificForce");
    const int64_t physicsDtNs = 10'000'000;
    auto world = std::make_shared<MockSimulationData>();
    // One run of ``steps`` physics steps from ``floor``; returns the ordinal after its last activation.
    const auto runFrom = [&](uint64_t floor, int64_t steps)
    {
        auto participant = makeParticipant({}, 10, world, { 60, 1 }, false);
        const NativeInitialization initialization = stage.initialization(true);
        REQUIRE(participant->initializeNative(initialization).hasValue());
        REQUIRE(participant->executeNative(activation(floor, floor + 1, 0, 0)).hasValue());
        uint64_t ordinal = floor + 1;
        for (int64_t step = 1; step <= steps; ++step)
        {
            for (auto& body : world->bodies)
            {
                body.second = bodyState(static_cast<int>(step % g_kBodySteps));
            }
            ordinal = floor + 2 * static_cast<uint64_t>(step);
            stage.seal(ordinal);
            NativeActivation triggered = activation(ordinal, ordinal + 1, step * physicsDtNs, physicsDtNs);
            triggered.triggered = true;
            auto executed = participant->executeNative(triggered);
            REQUIRE_MESSAGE(executed.hasValue(), executed.getError().message);
            stage.seal(++ordinal);
        }
        REQUIRE(participant->close().hasValue());
        return ordinal;
    };
    // The earlier run publishes both IMUs at its fourth step.
    const uint64_t earlier = runFrom(stage.initialFloor, 4);
    REQUIRE(stage.output(a, "SpecificForce", "", earlier).valid);
    REQUIRE(stage.output(b, "SpecificForce", "", earlier).valid);
    const uint64_t frameIdOfB = stage.output(b, "SpecificForce", "", earlier).frameId;

    // The later run's first step: B's first sample is valid and stored over the earlier attributes, and A, which
    // holds, no longer shows the earlier run's frame.
    const uint64_t later = runFrom(earlier, 1);
    const OutputRead first = stage.output(b, "SpecificForce", "", later);
    CHECK(first.valid);
    CHECK(first.frameId == frameIdOfB + 1);
    CHECK(first.shape == std::vector<double>{ 3 });
    const OutputRead held = stage.output(a, "SpecificForce", "", later);
    CHECK_FALSE(held.valid);
    CHECK(held.shape == missing());
}

TEST_CASE("a RenderVar whose source names no output of its sensor publishes invalid frames, and the others publish")
{
    const std::string pressure = varOf(g_kProductPaths[0], "SpecificForce");
    Stage stage(selecting({ { g_kProductPaths[0],
                              { { "Pressure", pressure },
                                { "AngularVelocity", varOf(g_kProductPaths[0], "AngularVelocity") } } } })
                    .c_str());
    const uint64_t last = stage.initialFloor + 5;
    auto executed = activateOnce(stage,
                                 [&]
                                 {
                                     const OutputRead missingOutput = stage.output(pressure, "Pressure", "", last);
                                     CHECK_FALSE(missingOutput.valid);
                                     CHECK(missingOutput.frameId == 1);
                                     CHECK(stage.frame(g_kProductPaths[0], "AngularVelocity", last).ok);
                                     CHECK(stage.frame(g_kProductPaths[1], "SpecificForce", last).ok);
                                 });
    REQUIRE_MESSAGE(executed.hasValue(), executed.getError().message);
}

TEST_CASE("a reactive participant runs at its producers' times, off its own cadence")
{
    Stage stage;
    const uint64_t floor = stage.initialFloor;
    auto world = std::make_shared<MockSimulationData>();
    auto participant = makeParticipant({}, 10, world);
    CHECK(participant->supportsReactiveActivation());
    start(*participant, stage, true);
    // Physics at 240 Hz triggers the 60 Hz participant at each of its steps.
    const int64_t physicsDtNs = 4'166'666;
    for (int64_t step = 1; step <= 3; ++step)
    {
        for (auto& body : world->bodies)
        {
            body.second = bodyState(static_cast<int>(step));
        }
        const uint64_t ordinal = floor + 2 * static_cast<uint64_t>(step);
        stage.seal(ordinal);
        NativeActivation triggered = activation(ordinal, ordinal + 1, step * physicsDtNs, physicsDtNs);
        triggered.triggered = true;
        auto executed = participant->executeNative(triggered);
        REQUIRE_MESSAGE(executed.hasValue(), executed.getError().message);
        stage.seal(ordinal + 1);
        // The first frame is invalid: the IMU has no history yet.
        const FrameRead force = stage.frame(g_kProductPaths[0], "SpecificForce", ordinal + 1);
        CHECK(force.ok == (step > 1));
        if (force.ok)
        {
            CHECK(force.time == step * physicsDtNs);
        }
    }
    REQUIRE(participant->close().hasValue());
}

/**
 * The frame the participant last published or invalidated on ``product``'s SpecificForce at or before ``ordinal``, or
 * nothing if it has written none.
 */
std::optional<FrameRead> lastFrame(Stage& stage, const std::string& product, uint64_t ordinal)
{
    auto read = readNumbers(*stage.state, varOf(product, "SpecificForce"), g_kFrameIdAttribute, ordinal);
    if (!read)
    {
        CHECK_MESSAGE(interfaces::details::isAbsent(read.getError()), read.getError().message);
        return std::nullopt;
    }
    return stage.frame(product, "SpecificForce", ordinal);
}

TEST_CASE("an activation that does not publish steps but writes nothing, and one the cadence refuses fails")
{
    Stage stage;
    auto participant = makeParticipant({}, 10, std::make_shared<MockSimulationData>(), { 60, 1 }, false);
    start(*participant, stage);
    const uint64_t floor = stage.initialFloor;
    NativeActivation between = activation(floor + 2, floor + 3, g_kDtNs, g_kDtNs);
    between.publishesOutput = false;
    stage.seal(floor + 2);
    auto skipped = participant->executeNative(between);
    REQUIRE_MESSAGE(skipped.hasValue(), skipped.getError().message);
    CHECK_FALSE(skipped.getValue());
    stage.seal(floor + 3);
    CHECK_FALSE(lastFrame(stage, g_kProductPaths[0], floor + 3).has_value());
    stage.seal(floor + 4);
    auto published = participant->executeNative(activation(floor + 4, floor + 5, 2 * g_kDtNs, g_kDtNs));
    REQUIRE_MESSAGE(published.hasValue(), published.getError().message);
    CHECK(published.getValue());
    stage.seal(floor + 5);
    CHECK(stage.frame(g_kProductPaths[0], "SpecificForce", floor + 5).time == 2 * g_kDtNs);
    // The fixed-rate schedule refuses a time that does not increase.
    stage.seal(floor + 6);
    auto refused = participant->executeNative(activation(floor + 6, floor + 7, 2 * g_kDtNs, g_kDtNs));
    REQUIRE_FALSE(refused.hasValue());
    CHECK(refused.getError().message.find("Activation times must start at zero and increase") != std::string::npos);
    CHECK(participant->close().hasValue());
}

/** Whether ``a`` and ``b`` are the same publication, or both nothing. */
bool samePublication(const std::optional<FrameRead>& a, const std::optional<FrameRead>& b)
{
    return a.has_value() == b.has_value() && (!a || (a->frameId == b->frameId && a->ok == b->ok && a->time == b->time));
}

TEST_CASE("a reactive participant samples an IMU slower than physics only when it is due, from that step's state")
{
    // An IMU with history is computed at every step and published when due; the built-in IMU is computed only when due,
    // which TestPhysicsProvider's "an IMU's body is read only when a sample is due" checks.
    bool warmup = true;
    SUBCASE("an IMU with history")
    {
        warmup = true;
    }
    SUBCASE("the built-in IMU")
    {
        warmup = false;
    }
    // The IMU on A samples at 25 Hz; the one on B has the schema default and samples at every physics step.
    const std::string scene = sceneWithSlowImuA();
    Stage stage(scene.c_str());
    const uint64_t floor = stage.initialFloor;
    auto world = std::make_shared<MockSimulationData>();
    auto participant = makeParticipant({}, 10, world, { 60, 1 }, warmup);
    start(*participant, stage, true);
    // Physics at 100 Hz triggers the participant at each step; A is due every fourth step.
    const int64_t physicsDtNs = 10'000'000;
    std::optional<FrameRead> lastA;
    for (int64_t step = 1; step <= 8; ++step)
    {
        for (auto& body : world->bodies)
        {
            body.second = bodyState(static_cast<int>(step % g_kBodySteps));
        }
        const uint64_t ordinal = floor + 2 * static_cast<uint64_t>(step);
        stage.seal(ordinal);
        NativeActivation triggered = activation(ordinal, ordinal + 1, step * physicsDtNs, physicsDtNs);
        triggered.triggered = true;
        auto executed = participant->executeNative(triggered);
        REQUIRE_MESSAGE(executed.hasValue(), executed.getError().message);
        stage.seal(ordinal + 1);
        CAPTURE(step);
        const auto b = lastFrame(stage, g_kProductPaths[1], ordinal + 1);
        REQUIRE(b);
        // B publishes at every step.
        CHECK(b->frameId == static_cast<uint64_t>(step - 1));
        if (b->ok)
        {
            CHECK(b->time == step * physicsDtNs);
        }
        if (step % 4 == 0)
        {
            // A publishes at its due steps, from that step's state, which both bodies hold.
            const FrameRead a = stage.frame(g_kProductPaths[0], "SpecificForce", ordinal + 1);
            const FrameRead forceB = stage.frame(g_kProductPaths[1], "SpecificForce", ordinal + 1);
            REQUIRE(a.ok);
            REQUIRE(forceB.ok);
            CHECK(a.values == forceB.values);
            CHECK(a.time == step * physicsDtNs);
            CHECK(a.frameId == (lastA ? lastA->frameId + 1 : 0));
            lastA = a;
        }
        // Between its due steps, A has nothing written: its last frame stays.
        CHECK(samePublication(lastFrame(stage, g_kProductPaths[0], ordinal + 1), lastA));
    }
    REQUIRE(participant->close().hasValue());
}

TEST_CASE("after a reset, a sensor that holds invalidates its current frame until it samples again")
{
    // The sensors are reset to the start of step 5, by an epoch change or by an activation with no elapsed time.
    bool epochChange = true;
    SUBCASE("an epoch change")
    {
        epochChange = true;
    }
    SUBCASE("an activation with no elapsed time after time zero")
    {
        epochChange = false;
    }
    // The IMU on A samples at 25 Hz, every fourth step of physics at 100 Hz; the one on B samples at every step.
    const std::string scene = sceneWithSlowImuA();
    Stage stage(scene.c_str());
    const uint64_t floor = stage.initialFloor;
    auto world = std::make_shared<MockSimulationData>();
    auto participant = makeParticipant({}, 10, world, { 60, 1 }, false);
    start(*participant, stage, true);
    const int64_t physicsDtNs = 10'000'000;
    const std::string a = varOf(g_kProductPaths[0], "SpecificForce");
    for (int64_t step = 1; step <= 8; ++step)
    {
        for (auto& body : world->bodies)
        {
            body.second = bodyState(static_cast<int>(step % g_kBodySteps));
        }
        const uint64_t ordinal = floor + 2 * static_cast<uint64_t>(step);
        if (step == 5 && !epochChange)
        {
            // Sets the sensors' clock to the start of step 5 and writes nothing, so A's frame of step 4 stays until
            // A's next step.
            auto origin = participant->executeNative(activation(ordinal - 2, ordinal - 1, 4 * physicsDtNs, 0));
            REQUIRE_MESSAGE(origin.hasValue(), origin.getError().message);
            CHECK_FALSE(origin.getValue());
            CHECK(stage.output(a, "SpecificForce", "", ordinal - 1).valid);
        }
        stage.seal(ordinal);
        // With epochChange, the epoch changes at step 5, so the participant resets its sensors to the start of that
        // step.
        NativeActivation triggered =
            activation(ordinal, ordinal + 1, step * physicsDtNs, physicsDtNs, epochChange && step >= 5 ? 1 : 0);
        triggered.triggered = true;
        auto executed = participant->executeNative(triggered);
        REQUIRE_MESSAGE(executed.hasValue(), executed.getError().message);
        stage.seal(ordinal + 1);
        CAPTURE(step);
        if (step < 4)
        {
            continue;
        }
        const OutputRead current = stage.output(a, "SpecificForce", "", ordinal + 1);
        if (step == 4)
        {
            // A samples once before the reset.
            REQUIRE(current.valid);
        }
        else if (step < 8)
        {
            // A holds after the reset: its pre-reset frame is no longer current.
            CHECK_FALSE(current.valid);
            CHECK(current.shape == missing());
            // B samples at every step, so the reset leaves it valid.
            CHECK(stage.output(varOf(g_kProductPaths[1], "SpecificForce"), "SpecificForce", "", ordinal + 1).valid);
        }
        else
        {
            // A samples again four steps after the reset.
            CHECK(current.valid);
            CHECK(current.endTime == step * physicsDtNs);
        }
    }
    REQUIRE(participant->close().hasValue());
}

TEST_CASE("a fixed-rate participant faster than physics repeats the latest physics state until physics steps")
{
    Stage stage;
    const uint64_t floor = stage.initialFloor;
    auto world = std::make_shared<MockSimulationData>();
    auto participant = makeParticipant({}, 10, world, { 240, 1 });
    start(*participant, stage);
    // 60 Hz physics, which the test plays by changing the bodies' state, steps before every fourth activation.
    std::vector<std::vector<double>> forces;
    interfaces::Timestamp previous = 0;
    for (int64_t step = 1; step <= 12; ++step)
    {
        if (step % 4 == 1)
        {
            for (auto& body : world->bodies)
            {
                body.second = bodyState(static_cast<int>(1 + step / 4));
            }
        }
        const auto next = participant->getNextActivationTime();
        REQUIRE_MESSAGE(next.hasValue(), next.getError().message);
        const interfaces::Timestamp time = next.getValue();
        const uint64_t ordinal = floor + 2 * static_cast<uint64_t>(step);
        stage.seal(ordinal);
        auto executed = participant->executeNative(activation(ordinal, ordinal + 1, time, time - previous));
        REQUIRE_MESSAGE(executed.hasValue(), executed.getError().message);
        stage.seal(ordinal + 1);
        previous = time;
        const FrameRead force = stage.frame(g_kProductPaths[0], "SpecificForce", ordinal + 1);
        CAPTURE(step);
        // The cadence rounds each exact multiple of the period to the nearest nanosecond.
        CHECK(time == (2 * step * 1'000'000'000 + 240) / 480);
        // The first frame is invalid: the test IMU has no history yet.
        if (step == 1)
        {
            CHECK_FALSE(force.ok);
        }
        else
        {
            REQUIRE(force.ok);
            // Each sample carries the participant's own time, not the time of the physics state it read.
            CHECK(force.time == time);
        }
        forces.push_back(force.values);
    }
    // Compare each valid sample with the one before it.
    for (size_t index = 2; index < forces.size(); ++index)
    {
        CAPTURE(index);
        if (index % 4 == 0)
        {
            CHECK(forces[index] != forces[index - 1]); // physics stepped: a new state
        }
        else
        {
            CHECK(forces[index] == forces[index - 1]); // a repeat of the latest physics state
        }
    }
    REQUIRE(participant->close().hasValue());
}

TEST_CASE("a simulation keeps running when the participant drops a step slower than its activation timeout")
{
    // The host fails the run when an activation takes longer than its activation timeout (1.5 s). The participant's
    // deadline defaults to three quarters of a timeout of at most 10 s, so it drops the 1.2 s step itself, publishes
    // its sensors as invalid, and the next activations publish valid samples again. The quarter left is for the writes.
    Stage stage;
    auto world = std::make_shared<MockSimulationData>();
    std::shared_ptr<SensorParticipant> participant =
        makeParticipant({ { 3, Fault::eFetchSlow } }, 10, world, { 60, 1 }, false, 0, std::nullopt);
    isaacsim::simulation::Simulation simulation(stage.id(), std::chrono::seconds(60), std::chrono::milliseconds(1500));
    REQUIRE(simulation.create().hasValue());
    REQUIRE(simulation.attachParticipant("imus", participant, 1).hasValue());
    for (int step = 1; step <= 6; ++step)
    {
        CAPTURE(step);
        auto stepped = simulation.step(std::chrono::nanoseconds(g_kDtNs));
        REQUIRE_MESSAGE(stepped.hasValue(), stepped.getError().message);
        auto floor = stage.state->getWriteFloor();
        REQUIRE(floor.hasValue());
        const auto frame = lastFrame(stage, g_kProductPaths[0], floor.getValue());
        REQUIRE(frame);
        CHECK(frame->ok == (step != 3)); // the third step is the slow one
    }
    REQUIRE(simulation.close().hasValue());
}

TEST_CASE("the deadlines follow the host's activation timeout unless the participant sets them")
{
    using std::chrono::milliseconds;
    using std::chrono::seconds;
    const std::optional<interfaces::Duration> none;
    struct Case
    {
        const char* name;
        std::optional<interfaces::Duration> deadline;
        std::optional<interfaces::Duration> firstStepDeadline;
        interfaces::Duration activationTimeout; ///< Zero in a joined process.
        uint64_t slowStep; ///< The step that takes 1.2 s: 1, a sensor's first, or 2.
        bool valid;
    };
    const std::vector<Case> cases{
        { "the default deadline is three quarters of a short host timeout", none, none, seconds(2), 2, true },
        { "the default deadline leaves a quarter of it", none, none, milliseconds(1500), 2, false },
        { "an explicit deadline applies", milliseconds(50), none, seconds(2), 2, false },
        { "a first step has three quarters of the host timeout", milliseconds(50), none, seconds(2), 1, true },
        { "an explicit first-step deadline applies", none, milliseconds(50), seconds(2), 1, false },
        { "a joined process's first step has the deadline", milliseconds(50), none, {}, 1, false },
        // A deadline that stands for none saturates rather than overflowing into a deadline in the past.
        { "a joined process takes any deadline", interfaces::Duration::max(), none, {}, 2, true },
    };
    for (const Case& scenario : cases)
    {
        CAPTURE(scenario.name);
        Stage stage;
        const uint64_t floor = stage.initialFloor;
        auto world = std::make_shared<MockSimulationData>();
        auto participant = makeParticipant({ { scenario.slowStep, Fault::eFetchSlow } }, 10, world, { 60, 1 }, false, 0,
                                           scenario.deadline, {}, {}, nullptr,
                                           [&](SensorParticipant::Options& options)
                                           { options.firstStepDeadline = scenario.firstStepDeadline; });
        NativeInitialization initialization = stage.initialization();
        initialization.activationTimeout = scenario.activationTimeout;
        REQUIRE(participant->initializeNative(initialization).hasValue());
        REQUIRE(participant->executeNative(activation(floor, floor + 1, 0, 0)).hasValue());
        for (uint64_t step = 1; step <= scenario.slowStep; ++step)
        {
            const uint64_t ordinal = floor + 2 * step;
            stage.seal(ordinal);
            auto executed = participant->executeNative(
                activation(ordinal, ordinal + 1, static_cast<int64_t>(step) * g_kDtNs, g_kDtNs));
            REQUIRE_MESSAGE(executed.hasValue(), executed.getError().message);
            stage.seal(ordinal + 1);
        }
        CHECK(stage.frame(g_kProductPaths[0], "SpecificForce", floor + 2 * scenario.slowStep + 1).ok == scenario.valid);
    }
    for (const bool first : { false, true })
    {
        CAPTURE(first);
        Stage stage;
        auto participant = makeParticipant({}, 10, std::make_shared<MockSimulationData>(), { 60, 1 }, true, 0,
                                           first ? none : seconds(2), {}, {}, nullptr,
                                           [&](SensorParticipant::Options& options)
                                           { options.firstStepDeadline = first ? seconds(2) : none; });
        NativeInitialization initialization = stage.initialization();
        initialization.activationTimeout = seconds(2);
        auto refused = participant->initializeNative(initialization);
        REQUIRE_FALSE(refused.hasValue());
        CHECK(refused.getError().code == interfaces::StatusCode::eInvalidArgument);
    }
}

TEST_CASE("a participant whose provider observes the physics bodies reads where they are from other processes")
{
    // Both IMU parents are physics bodies. A camera shows them, so in another process a participant with a renderer's
    // provider needs their transforms from the host; IMUs alone read the engine, not the stage.
    auto schemas = imuSchemas();
    for (const char* body : { "/World/A", "/World/B" })
    {
        schemas.emplace_back(body, "PhysicsRigidBodyAPI");
    }
    for (const bool rendered : { false, true })
    {
        CAPTURE(rendered);
        Stage stage(g_kScene, schemas);
        auto world = std::make_shared<MockSimulationData>();
        auto participant = makeParticipant({}, 10, world, { 60, 1 }, true, 0, g_kDeadline, { rendered });
        NativeInitialization initialization = stage.initialization();
        initialization.inputOrdinal = stage.initialFloor;
        REQUIRE(participant->initializeNative(initialization).hasValue());
        const auto inputs = participant->getNativeInputs();
        if (!rendered)
        {
            CHECK(inputs.empty());
            continue;
        }
        REQUIRE(inputs.size() == 2);
        const std::vector<std::string> bodies{ "/World/A", "/World/B" };
        CHECK(inputs[0].paths == bodies);
        CHECK(inputs[0].attribute == "omni:xform");
        CHECK(inputs[1].paths == bodies);
        CHECK(inputs[1].attribute == "omni:resetXformStack");
    }
}

TEST_CASE("two participants on one stage serve their own hosts' sensors from the same engine")
{
    // Each participant has its own ovsensors instance and provider over the same engine context, as two sensor
    // participants of one simulation do: physics and the first at 60 Hz, the second after them at 120 Hz. Activations
    // run in (time, position) order, each at the time its cadence requests. B's product names host 1, which only the
    // second serves; A's has the default host 0.
    const std::string scene = sceneWithProductAttribute("uint isaac:sensor:host = 1", "BImu");
    Stage stage(scene.c_str());
    const uint64_t floor = stage.initialFloor;
    auto world = std::make_shared<MockSimulationData>();
    auto first = makeParticipant({}, 10, world, { 60, 1 }, true, 0);
    auto second = makeParticipant({}, 10, world, { 120, 1 }, true, 1);
    const NativeInitialization initialization = stage.initialization();
    REQUIRE(first->initializeNative(initialization).hasValue());
    REQUIRE(second->initializeNative(initialization).hasValue());
    REQUIRE(first->executeNative(activation(floor, floor + 1, 0, 0)).hasValue());
    REQUIRE(second->executeNative(activation(floor + 1, floor + 2, 0, 0)).hasValue());
    stage.seal(floor + 2);

    uint64_t ordinal = floor + 2;
    interfaces::Timestamp firstPrevious = 0;
    interfaces::Timestamp secondPrevious = 0;
    std::optional<FrameRead> lastFirst;
    std::optional<FrameRead> lastSecond;
    int physicsSteps = 0;
    int secondSteps = 0;
    for (int iterations = 0; physicsSteps < 4; ++iterations)
    {
        REQUIRE(iterations < 32); // fail rather than hang if a cadence stops advancing
        const auto nextFirst = first->getNextActivationTime();
        const auto nextSecond = second->getNextActivationTime();
        REQUIRE(nextFirst.hasValue());
        REQUIRE(nextSecond.hasValue());
        if (nextFirst.getValue() <= nextSecond.getValue())
        {
            // Physics steps, then the first participant runs at the same time.
            const interfaces::Timestamp time = nextFirst.getValue();
            CAPTURE(time);
            ++physicsSteps;
            for (auto& body : world->bodies)
            {
                body.second = bodyState(physicsSteps);
            }
            stage.seal(++ordinal);
            auto executed = first->executeNative(activation(ordinal, ordinal + 1, time, time - firstPrevious));
            REQUIRE_MESSAGE(executed.hasValue(), executed.getError().message);
            firstPrevious = time;
            stage.seal(++ordinal);
            lastFirst = lastFrame(stage, g_kProductPaths[0], ordinal);
            REQUIRE(lastFirst);
            CHECK(lastFirst->frameId == static_cast<uint64_t>(physicsSteps - 1));
            // the test IMU has no history at its first step
            CHECK(lastFirst->ok == (physicsSteps > 1));
            if (lastFirst->ok)
            {
                CHECK(lastFirst->time == time);
            }
            CHECK(samePublication(lastFrame(stage, g_kProductPaths[1], ordinal), lastSecond)); // the first leaves B
                                                                                               // alone
        }
        else
        {
            const interfaces::Timestamp time = nextSecond.getValue();
            CAPTURE(time);
            auto executed = second->executeNative(activation(ordinal, ordinal + 1, time, time - secondPrevious));
            REQUIRE_MESSAGE(executed.hasValue(), executed.getError().message);
            secondPrevious = time;
            stage.seal(++ordinal);
            lastSecond = lastFrame(stage, g_kProductPaths[1], ordinal);
            REQUIRE(lastSecond);
            CHECK(lastSecond->frameId == static_cast<uint64_t>(secondSteps++));
            if (lastSecond->ok)
            {
                CHECK(lastSecond->time == time);
            }
            CHECK(samePublication(lastFrame(stage, g_kProductPaths[0], ordinal), lastFirst)); // the second leaves A
                                                                                              // alone
            if (time == firstPrevious && physicsSteps > 1)
            {
                // At a physics time both participants have read the same engine state.
                const FrameRead a = stage.frame(g_kProductPaths[0], "SpecificForce", ordinal);
                const FrameRead b = stage.frame(g_kProductPaths[1], "SpecificForce", ordinal);
                REQUIRE(a.ok);
                REQUIRE(b.ok);
                CHECK(a.values == b.values);
            }
        }
    }
    // The second ran at 120 Hz: its 7th activation is the last before the 4th physics step.
    CHECK(secondPrevious == 7 * 1'000'000'000LL / 120);
    REQUIRE(first->close().hasValue());
    REQUIRE(second->close().hasValue());
}

TEST_CASE(
    "a created participant reads the RenderVars of each product from the stage, and one that selects none is "
    "not served")
{
    std::string scene = g_kScene;
    const size_t ordered = scene.find("        rel orderedVars", scene.find("\"AImu\""));
    scene.erase(ordered, scene.find('\n', ordered) + 1 - ordered);
    Stage stage(scene.c_str());
    auto world = std::make_shared<MockSimulationData>();
    for (const auto& imu : g_kImus)
    {
        world->addBody(imu, bodyState(0));
        world->setAppliedSchemas(imu, { sensor::g_kImuSchema });
    }
    auto physics = sensor::makePhysicsProvider(world, "test.created", imuAndJointStateModels());
    REQUIRE(physics.hasValue());
    SensorParticipant::Providers providers;
    providers.emplace("physics", std::move(physics.getValue()));
    auto created = SensorParticipant::create(world, interfaces::RationalRate{ 60, 1 }, "created", std::move(providers));
    REQUIRE(created.hasValue());
    SensorParticipant& participant = *created.getValue();
    start(participant, stage);
    const uint64_t ordinal = stepOnce(participant, stage);
    CHECK(stage.frame(g_kProductPaths[1], "SpecificForce", ordinal).ok);
    CHECK_FALSE(
        readNumbers(*stage.state, varOf(g_kProductPaths[0], "SpecificForce"), g_kFrameValidAttribute, ordinal).hasValue());
    CHECK(participant.close().hasValue());
}

TEST_CASE("a product that selects a RenderVar another product selects, or one twice, is not served")
{
    const std::string shared = varOf(g_kProductPaths[0], "SpecificForce");
    struct Case
    {
        std::map<std::string, Selection> selections;
        std::string served; ///< The product that publishes.
        std::string unwritten; ///< A RenderVar that only the product that is not served selects.
    };
    const std::vector<Case> cases{
        // The second product selects the first one's RenderVar; the first, discovered first, keeps it.
        { { { g_kProductPaths[1],
              { { "SpecificForce", shared }, { "AngularVelocity", varOf(g_kProductPaths[1], "AngularVelocity") } } } },
          g_kProductPaths[0],
          varOf(g_kProductPaths[1], "AngularVelocity") },
        // One product selects its RenderVar twice, as only a write of orderedVars can.
        { {}, g_kProductPaths[1], shared },
    };
    for (const Case& current : cases)
    {
        CAPTURE(current.unwritten);
        Stage stage(selecting(current.selections).c_str());
        if (current.selections.empty())
        {
            author(stage, g_kProductPaths[0], "orderedVars",
                   interfaces::Values(interfaces::Values::NestedStringList{ { shared, shared } }), ++stage.initialFloor);
            stage.seal(stage.initialFloor);
        }
        auto world = std::make_shared<MockSimulationData>();
        auto participant = makeParticipant({}, 10, world, { 60, 1 }, false);
        start(*participant, stage);
        const uint64_t ordinal = stepOnce(*participant, stage);
        CHECK(stage.frame(current.served, "SpecificForce", ordinal).ok);
        CHECK_FALSE(readNumbers(*stage.state, current.unwritten, g_kFrameValidAttribute, ordinal).hasValue());
        CHECK(participant->close().hasValue());
    }
}

TEST_CASE("an activation whose writes the stage refuses takes no frame identity, and the next one publishes in full")
{
    Stage stage;
    const uint64_t floor = stage.initialFloor;
    auto world = std::make_shared<MockSimulationData>();
    // Built-in IMUs, which are valid at their first sample.
    auto participant = makeParticipant({}, 10, world, { 60, 1 }, false);
    start(*participant, stage);
    for (auto& body : world->bodies)
    {
        body.second = bodyState(1);
    }
    // The output ordinal is sealed already, so the stage refuses every write of the first activation.
    stage.seal(floor + 3);
    auto refused = participant->executeNative(activation(floor + 2, floor + 3, g_kDtNs, g_kDtNs));
    REQUIRE_FALSE(refused.hasValue());
    CHECK(refused.getError().code == interfaces::StatusCode::eWriteConflict);

    // The next activation publishes as if it were the first: frame identity zero, and every attribute, including the
    // schema version and the shapes that the refused activation had prepared, with this activation's values.
    stage.seal(floor + 4);
    auto executed = participant->executeNative(activation(floor + 4, floor + 5, 2 * g_kDtNs, g_kDtNs));
    REQUIRE_MESSAGE(executed.hasValue(), executed.getError().message);
    stage.seal(floor + 5);
    std::array<double, 3> force{}, angular{};
    expected(1, force, angular);
    const std::map<std::string, std::vector<double>> values{
        { "SpecificForce", { force.begin(), force.end() } },
        { "AngularVelocity", { angular.begin(), angular.end() } },
        { "Orientation", { g_kBodyOrientation.begin(), g_kBodyOrientation.end() } },
    };
    for (const std::string& product : g_kProductPaths)
    {
        for (const auto& [source, want] : values)
        {
            const std::string path = varOf(product, source);
            INFO(path);
            const OutputRead current = stage.output(path, source, "", floor + 5);
            CHECK(current.valid);
            CHECK(current.frameId == 0);
            REQUIRE(current.values);
            CHECK(current.shape == std::vector<double>{ static_cast<double>(want.size()) });
            for (size_t index = 0; index < want.size(); ++index)
            {
                CHECK((*current.values)[index] == doctest::Approx(want[index]).epsilon(1e-4).scale(1.0));
            }
            CHECK(stage.read(path, g_kFrameSchemaVersionAttribute, floor + 5) ==
                  std::vector<double>{ static_cast<double>(g_kOutputSchemaVersion) });
        }
    }
    REQUIRE(participant->close().hasValue());
}

TEST_CASE("close refuses while a step is still running and succeeds on retry")
{
    const Run result = run({ { 6, Fault::eFetchStall } }, 10, 6);
    CHECK(!result.error);
    REQUIRE(!result.valid.empty());
    CHECK(result.valid.back() == false);
    checkValues(result);
    CHECK(result.closes > 1);
}

TEST_CASE("a provider that fails consecutive steps beyond the budget stops the participant with its error")
{
    // With a budget of 2, the third consecutive failed step stops the participant with the provider's error.
    const Run result = run({ { 3, Fault::eFetchFailed }, { 4, Fault::eFetchFailed }, { 5, Fault::eFetchFailed } }, 2, 6);
    CHECK(result.valid == std::vector<bool>{ false, true, false, false });
    REQUIRE(result.error);
    CHECK(result.error->message.find("3 consecutive steps failed") != std::string::npos);
    CHECK(result.error->message.find("injected: the step failed") != std::string::npos);
}

namespace
{

// ovsensors calls a provider's reset twice for a new reset attempt, a poll and then with the call's budget, and once
// for each retry of a pending one. The reset faults below are numbered by those calls.

/** The time of the end of activation ``n`` of a run(), in seconds; activation 1 ends at one step. */
double endOf(int n)
{
    return static_cast<double>(n * g_kDtNs) * 1e-9;
}

} // namespace

TEST_CASE("a reset that times out stays pending, finishes at its own time, then resets to the activation's start")
{
    // Activation 4's step requires a reset. Activation 5 starts it, at its start (the end of 4), and it times out
    // twice: activations 5 and 6 wait, uncounted. Activation 7 finishes it at the same time, as ovsensors requires of
    // a pending reset, then resets again to its own start and steps, without history; 8 is valid.
    auto log = std::make_shared<std::vector<double>>();
    const Run result =
        run({ { 4, Fault::eStepReset } }, 1, 8, std::numeric_limits<size_t>::max(),
            { { { 1, ResetFault::eTimeout }, { 2, ResetFault::eTimeout }, { 3, ResetFault::eTimeout } }, log });
    if (result.error)
    {
        FAIL_CHECK("the participant stopped: " << result.error->message);
    }
    CHECK(result.valid == std::vector<bool>{ false, true, true, false, false, false, false, true });
    // Activation 5's attempt (two calls), 6's retry, 7's retry that finishes it, then 7's own attempt, whose poll
    // finishes it.
    CHECK(*log == std::vector<double>{ endOf(4), endOf(4), endOf(4), endOf(4), endOf(6) });
    CHECK(result.closes == 1);
    checkValues(result);
}

TEST_CASE("close finishes a pending reset, and asks to be called again while it still runs")
{
    // Activation 5's reset times out; the first close retries it at the same time, which times out once more, and the
    // second finishes it.
    auto log = std::make_shared<std::vector<double>>();
    const Run result =
        run({ { 4, Fault::eStepReset } }, 10, 5, std::numeric_limits<size_t>::max(),
            { { { 1, ResetFault::eTimeout }, { 2, ResetFault::eTimeout }, { 3, ResetFault::eTimeout } }, log });
    CHECK_MESSAGE(!result.error, (result.error ? result.error->message : std::string()));
    CHECK(result.closes == 2);
    CHECK(*log == std::vector<double>{ endOf(4), endOf(4), endOf(4), endOf(4) });
}

TEST_CASE("a pending reset that fails terminally while closing is logged, and teardown continues")
{
    // Activation 5's reset times out, and close's retry of it fails terminally.
    auto log = std::make_shared<std::vector<double>>();
    const Run result =
        run({ { 4, Fault::eStepReset } }, 10, 5, std::numeric_limits<size_t>::max(),
            { { { 1, ResetFault::eTimeout }, { 2, ResetFault::eTimeout }, { 3, ResetFault::eFailed } }, log });
    CHECK_MESSAGE(!result.error, (result.error ? result.error->message : std::string()));
    CHECK(result.closes == 1);
    CHECK(*log == std::vector<double>{ endOf(4), endOf(4), endOf(4) });
}

TEST_CASE("a reset that fails terminally is needed again, and counts")
{
    // The resets of activations 5 and 6 fail: both publish invalid frames, activation 7 resets and steps without
    // history, and 8 is valid. Each failed reset needs another, so a limit of one fails the run at activation 6.
    for (const uint32_t maxResets : { 10u, 1u })
    {
        CAPTURE(maxResets);
        ResetSetup setup{ { { 1, ResetFault::eFailed }, { 2, ResetFault::eFailed } } };
        setup.configure = [&](SensorParticipant::Options& options) { options.maxResets = maxResets; };
        const Run result = run({ { 4, Fault::eStepReset } }, 10, 8, std::numeric_limits<size_t>::max(), setup);
        CHECK(result.error.has_value() == (maxResets == 1));
        CHECK(result.valid == (maxResets == 1 ? std::vector<bool>{ false, true, true, false, false } :
                                                std::vector<bool>{ false, true, true, false, false, false, false, true }));
    }
}

TEST_CASE("a create that asks for a reset gets one, even with no sensor to step, and its product is served after it")
{
    Stage stage;
    auto faults = std::make_shared<SlotFaults>();
    faults->create.assign(100, OVSENSORS_API_RESET_REQUIRED);
    auto log = std::make_shared<std::vector<double>>();
    auto participant = makeParticipant(
        {}, 10, std::make_shared<MockSimulationData>(), { 60, 1 }, false, 0, g_kDeadline, {}, {}, log, {}, faults);
    start(*participant, stage);
    std::vector<bool> wrote;
    for (int step = 1; step <= 2; ++step)
    {
        const uint64_t ordinal = stage.initialFloor + 2 * static_cast<uint64_t>(step);
        stage.seal(ordinal);
        auto executed = participant->executeNative(activation(ordinal, ordinal + 1, step * g_kDtNs, g_kDtNs));
        REQUIRE_MESSAGE(executed.hasValue(), executed.getError().message);
        wrote.push_back(executed.getValue());
        stage.seal(ordinal + 1);
    }
    CHECK(wrote == std::vector<bool>{ false, true });
    CHECK(*log == std::vector<double>{ endOf(1) });
    CHECK(stage.frame(g_kProductPaths[0], "SpecificForce", stage.initialFloor + 5).ok);
    CHECK(participant->close().hasValue());
}

TEST_CASE("a product whose RenderVars cannot be resumed is tried again, and fails the run past the resume limit")
{
    // A frame identity written after each read ordinal keeps the participant from resuming AImu's RenderVars: at
    // initialization and at each activation. With a limit of two, the second activation fails.
    Stage stage;
    const interfaces::Query query(std::vector<std::string>{ varOf(g_kProductPaths[0], "SpecificForce") });
    const auto overtake = [&](uint64_t ordinal)
    {
        REQUIRE(stage.state
                    ->write(query, g_kFrameIdAttribute, interfaces::Values(array::Array(std::vector<uint64_t>{ 7 })),
                            ordinal + 1)
                    .hasValue());
        stage.seal(ordinal + 1);
    };
    const NativeInitialization initialization = stage.initialization();
    overtake(initialization.inputOrdinal);
    auto participant =
        makeParticipant({}, 10, std::make_shared<MockSimulationData>(), { 60, 1 }, true, 0, g_kDeadline, {}, {},
                        nullptr, [](SensorParticipant::Options& options) { options.maxResumeRetries = 2; });
    REQUIRE(participant->initializeNative(initialization).hasValue());
    stage.seal(initialization.inputOrdinal + 2);
    REQUIRE(
        participant->executeNative(activation(initialization.inputOrdinal + 2, initialization.inputOrdinal + 3, 0, 0))
            .hasValue());
    stage.seal(initialization.inputOrdinal + 3);
    std::optional<interfaces::Status> error;
    int step = 1;
    for (uint64_t ordinal = initialization.inputOrdinal + 4; step <= 4; ++step, ordinal += 3)
    {
        stage.seal(ordinal);
        overtake(ordinal);
        auto executed = participant->executeNative(activation(ordinal, ordinal + 2, step * g_kDtNs, g_kDtNs));
        if (!executed)
        {
            error = executed.getError();
            break;
        }
        stage.seal(ordinal + 2);
    }
    REQUIRE(error);
    CHECK(step == 2);
    CHECK_MESSAGE(error->message.find("could not be resumed 3 times in a row") != std::string::npos, error->message);
    CHECK(participant->close().hasValue());
}

TEST_CASE("a step that times out after a reset makes the next reset an activation of its own")
{
    // Each reset takes 0.6 s and each step from call 5 on takes 1.2 s: each fits the 1.5 s budget, but not together.
    // Activation 5 resets after activation 4's step required it, and its step times out (a counted failure).
    // Activation 6 retires that step and resets alone, to its own end, stepping nothing (uncounted); activation 7 steps
    // with the whole budget, without history, and 8 is valid. Resetting and stepping in one activation again would
    // time out at every activation and exceed a budget of one failed step.
    std::map<uint64_t, Fault> faults{ { 4, Fault::eStepReset } };
    for (uint64_t call = 5; call <= 8; ++call)
    {
        faults[call] = Fault::eFetchSlow;
    }
    std::map<uint64_t, ResetFault> resets;
    for (uint64_t call = 1; call <= 4; ++call)
    {
        resets[call] = ResetFault::eSlow;
    }
    auto log = std::make_shared<std::vector<double>>();
    const Run result =
        run(faults, 1, 8, std::numeric_limits<size_t>::max(), { resets, log, std::chrono::milliseconds(1500) });
    if (result.error)
    {
        FAIL_CHECK("the participant stopped: " << result.error->message);
    }
    CHECK(result.valid == std::vector<bool>{ false, true, true, false, false, false, false, true });
    // Each attempt's poll times out, and its second call takes the 0.6 s.
    CHECK(*log == std::vector<double>{ endOf(4), endOf(4), endOf(6), endOf(6) });
    checkValues(result);
}

TEST_CASE("a reset of its own that times out still steps nothing when it finishes")
{
    // As above, activation 5 resets, steps and times out, so activation 6 resets alone, to its end; that reset times
    // out. Activation 7 finishes it, at its own start, slowly, and then resets to its own end instead of stepping
    // with what is left of the budget, which would time out again. Activation 8 steps with the whole budget, without
    // history, and 9 is valid.
    std::map<uint64_t, Fault> faults{ { 4, Fault::eStepReset } };
    for (uint64_t call = 5; call <= 9; ++call)
    {
        faults[call] = Fault::eFetchSlow;
    }
    const std::map<uint64_t, ResetFault> resets{ { 1, ResetFault::eSlow },
                                                 { 2, ResetFault::eSlow },
                                                 { 3, ResetFault::eTimeout },
                                                 { 4, ResetFault::eTimeout },
                                                 { 5, ResetFault::eSlow } };
    auto log = std::make_shared<std::vector<double>>();
    const Run result =
        run(faults, 1, 9, std::numeric_limits<size_t>::max(), { resets, log, std::chrono::milliseconds(1500) });
    if (result.error)
    {
        FAIL_CHECK("the participant stopped: " << result.error->message);
    }
    CHECK(result.valid == std::vector<bool>{ false, true, true, false, false, false, false, false, true });
    // The last attempt, to the end of activation 7, finishes at its poll, so ovsensors calls the provider once.
    CHECK(*log == std::vector<double>{ endOf(4), endOf(4), endOf(6), endOf(6), endOf(6), endOf(7) });
    checkValues(result);
}

TEST_CASE("a time-zero reset that times out is finished by the next step, at its own time")
{
    Stage stage;
    const uint64_t floor = stage.initialFloor;
    auto world = std::make_shared<MockSimulationData>();
    auto log = std::make_shared<std::vector<double>>();
    auto participant = makeParticipant({}, 10, world, { 60, 1 }, true, 0, g_kDeadline, {},
                                       { { 1, ResetFault::eTimeout }, { 2, ResetFault::eTimeout } }, log);
    start(*participant, stage, true); // reactive: an activation may repeat the time of the one before
    // Step once, then rejoin at that step's end with an activation of no elapsed time: its reset times out.
    uint64_t ordinal = floor + 2;
    stage.seal(ordinal);
    REQUIRE(participant->executeNative(activation(ordinal, ordinal + 1, g_kDtNs, g_kDtNs)).hasValue());
    stage.seal(ordinal + 1);
    ordinal += 2;
    stage.seal(ordinal);
    auto origin = participant->executeNative(activation(ordinal, ordinal + 1, g_kDtNs, 0));
    REQUIRE_MESSAGE(origin.hasValue(), origin.getError().message);
    stage.seal(ordinal + 1);
    // The next step starts where the pending reset was going: it finishes that reset, then steps.
    for (int step = 2; step <= 3; ++step)
    {
        ordinal += 2;
        stage.seal(ordinal);
        auto executed = participant->executeNative(activation(ordinal, ordinal + 1, step * g_kDtNs, g_kDtNs));
        REQUIRE_MESSAGE(executed.hasValue(), executed.getError().message);
        stage.seal(ordinal + 1);
        // Right after the reset the IMUs have no history; a step later they are valid.
        CHECK(stage.frame(g_kProductPaths[0], "SpecificForce", ordinal + 1).ok == (step == 3));
    }
    // The time-zero activation's attempt (two calls), then the retry that finishes it.
    CHECK(*log == std::vector<double>{ endOf(1), endOf(1), endOf(1) });
    REQUIRE(participant->close().hasValue());
}

namespace
{

constexpr char g_kCounterSchema[] = "TestCounterAPI";

/** Length of the counter's value. It is more than the four scalars of a vector, as the DOFs of an arm are. */
constexpr size_t g_kCounterWidth = 7;

/** A sensor of a second kind, to run beside the IMU: its "value" output is the number of steps it has taken. */
class CounterSensor final : public isaacsim::sensors::interfaces::Sensor
{
public:
    /** Throws on the @p failAt-th call to compute() counted across every sensor sharing @p calls; 0 never fails. */
    explicit CounterSensor(std::shared_ptr<int> calls = nullptr, int failAt = 0)
        : m_calls(std::move(calls)), m_failAt(failAt)
    {
    }

    std::optional<isaacsim::sensors::interfaces::Sample> compute(interfaces::Duration) override
    {
        if (m_calls && ++*m_calls == m_failAt)
        {
            throw std::runtime_error("the counter fails this step");
        }
        return _sampleOf(static_cast<double>(++m_count));
    }

    void reset() noexcept override
    {
        m_count = 0;
    }

    isaacsim::sensors::interfaces::Sample invalidSample() const override
    {
        return _sampleOf(0.0);
    }

private:
    static isaacsim::sensors::interfaces::Sample _sampleOf(double value)
    {
        return isaacsim::sensors::interfaces::Sample{ { isaacsim::sensors::interfaces::SampleTensor{
            "value", array::Array(std::vector<double>(g_kCounterWidth, value)) } } };
    }

    int m_count = 0;
    std::shared_ptr<int> m_calls;
    int m_failAt = 0;
};

class CounterModel final : public isaacsim::sensors::interfaces::SensorModel
{
public:
    explicit CounterModel(std::shared_ptr<int> calls = nullptr, int failAt = 0)
        : m_calls(std::move(calls)), m_failAt(failAt)
    {
    }

    const std::string& schema() const override
    {
        return m_schema;
    }

    std::unique_ptr<isaacsim::sensors::interfaces::Sensor> create(
        const std::shared_ptr<interfaces::IContext>&, const isaacsim::sensors::interfaces::SensorSpec&) const override
    {
        return std::make_unique<CounterSensor>(m_calls, m_failAt);
    }

private:
    std::string m_schema = g_kCounterSchema;
    std::shared_ptr<int> m_calls;
    int m_failAt = 0;
};

const char* const g_kMixedScene = R"usda(#usda 1.0
def Xform "World"
{
    def Xform "A"
    {
        def Camera "Imu" (
            prepend apiSchemas = ["IsaacImuSensorAPI"]
        )
        {
        }
    }

    def Xform "C"
    {
        def Camera "Counter" (
            prepend apiSchemas = ["TestCounterAPI"]
        )
        {
        }
    }
}

def Scope "Render"
{
    def RenderProduct "AImu"
    {
        rel camera = </World/A/Imu>
        token isaac:sensor:provider = "imu"
        rel orderedVars = [</Render/AImu/SpecificForce>, </Render/AImu/AngularVelocity>, </Render/AImu/Orientation>]
        def RenderVar "SpecificForce"
        {
            string sourceName = "SpecificForce"
        }
        def RenderVar "AngularVelocity"
        {
            string sourceName = "AngularVelocity"
        }
        def RenderVar "Orientation"
        {
            string sourceName = "Orientation"
        }
    }

    def RenderProduct "CCounter"
    {
        rel camera = </World/C/Counter>
        token isaac:sensor:provider = "second"
        rel orderedVars = [</Render/CCounter/value>]
        def RenderVar "value"
        {
            string sourceName = "value"
        }
    }
}
)usda";

struct MixedOptions
{
    /** The second provider's models; empty for a counter. */
    isaacsim::sensors::interfaces::SensorModels second;
    std::map<uint64_t, Fault> counterFaults; ///< Faults injected into the counter provider, by step call.
    uint32_t maxFailedSteps = 10; ///< SensorParticipantOptions::maxFailedSteps.
    uint32_t maxResets = 10; ///< SensorParticipantOptions::maxResets.
};

/** A participant over an IMU provider and a counter provider, one ovsensors instance, serving the mixed scene. */
std::shared_ptr<SensorParticipant> makeMixedParticipant(MixedOptions options = {})
{
    auto world = std::make_shared<MockSimulationData>();
    world->addBody("/World/A/Imu", bodyState(0));
    world->setAppliedSchemas("/World/A/Imu", { sensor::g_kImuSchema });
    auto secondWorld = std::make_shared<MockSimulationData>();
    secondWorld->setAppliedSchemas("/World/C/Counter", { g_kCounterSchema });
    // Made without a context or a name, the IMU provider reads through the participant's context, named by its token;
    // the second provider keeps the context it was made with.
    auto imu = sensor::makePhysicsProvider(nullptr, "", imuAndJointStateModels());
    // A second provider with its own context, claiming a different schema.
    auto counter = sensor::makePhysicsProvider(
        secondWorld, "test.counter",
        options.second.empty() ? isaacsim::sensors::interfaces::SensorModels{ std::make_shared<CounterModel>() } :
                                 options.second);
    REQUIRE(imu.hasValue());
    REQUIRE(counter.hasValue());
    SensorParticipant::Providers providers;
    providers.emplace("imu", std::move(imu.getValue()));
    providers.emplace("second", std::move(counter.getValue()));
    if (!options.counterFaults.empty())
    {
        const SensorParticipant::Provider plain = *providers["second"].release();
        providers["second"] = SensorParticipant::ProviderHandle(SensorParticipant::Provider{
            createFaultyProvider(plain.bundle, plain.destroy, options.counterFaults), &destroyFaultyProvider });
    }
    SensorParticipant::Options participantOptions;
    participantOptions.maxFailedSteps = options.maxFailedSteps;
    participantOptions.maxResets = options.maxResets;
    auto created = SensorParticipant::create(
        world, interfaces::RationalRate{ 60, 1 }, "mixed", std::move(providers), participantOptions);
    REQUIRE_MESSAGE(created.hasValue(), created.getError().message);
    return created.getValue();
}

} // namespace

TEST_CASE("one participant runs providers of different kinds and publishes each sensor's own output")
{
    Stage stage(g_kMixedScene, { { "/World/A/Imu", "IsaacImuSensorAPI" }, { "/World/C/Counter", g_kCounterSchema } });
    const uint64_t floor = stage.initialFloor;
    auto participant = makeMixedParticipant();
    start(*participant, stage);
    for (int step = 0; step < 3; ++step)
    {
        const uint64_t ordinal = floor + 2 + 2 * step;
        stage.seal(ordinal);
        const int64_t timeNs = static_cast<int64_t>(step + 1) * g_kDtNs;
        auto executed = participant->executeNative(activation(ordinal, ordinal + 1, timeNs, g_kDtNs));
        REQUIRE_MESSAGE(executed.hasValue(), executed.getError().message);
        stage.seal(ordinal + 1);

        // Each sensor's output lands on the RenderVars its own product selects.
        const FrameRead imu = stage.frame("/Render/AImu", "SpecificForce", ordinal + 1);
        CHECK(imu.ok);
        CHECK(imu.time == timeNs);
        const FrameRead counter = stage.frame("/Render/CCounter", "value", ordinal + 1);
        CHECK(counter.ok);
        CHECK(counter.time == timeNs);
        CHECK(counter.values.size() == g_kCounterWidth);
        for (const double value : counter.values)
        {
            CHECK(value == doctest::Approx(step + 1));
        }
    }
    CHECK(participant->close().hasValue());
}

TEST_CASE("a sensor that fails a step is published as invalid while the other providers' sensors stay valid")
{
    Stage stage(g_kMixedScene, { { "/World/A/Imu", "IsaacImuSensorAPI" }, { "/World/C/Counter", g_kCounterSchema } });
    const uint64_t floor = stage.initialFloor;
    // The counter fails its second step only.
    auto calls = std::make_shared<int>(0);
    MixedOptions options;
    options.second = { std::make_shared<CounterModel>(calls, 2) };
    auto participant = makeMixedParticipant(options);
    start(*participant, stage);
    const std::array<bool, 3> counterValid{ true, false, true };
    for (int step = 0; step < 3; ++step)
    {
        const uint64_t ordinal = floor + 2 + 2 * step;
        stage.seal(ordinal);
        const int64_t timeNs = static_cast<int64_t>(step + 1) * g_kDtNs;
        auto executed = participant->executeNative(activation(ordinal, ordinal + 1, timeNs, g_kDtNs));
        // A sensor's failure does not fail the participant.
        REQUIRE_MESSAGE(executed.hasValue(), executed.getError().message);
        stage.seal(ordinal + 1);
        CHECK(stage.frame("/Render/AImu", "SpecificForce", ordinal + 1).ok);
        const FrameRead counter = stage.frame("/Render/CCounter", "value", ordinal + 1);
        CHECK(counter.ok == counterValid[step]);
    }
    CHECK(participant->close().hasValue());
}

TEST_CASE("an output that cannot be mapped invalidates only its sensor's frame, and the run continues")
{
    // Mapping the counter's outputs fails at its second step, as a renderer that lists an output without data does.
    // The IMU, of another provider, publishes every step; the counter recovers at its third.
    Stage stage(g_kMixedScene, { { "/World/A/Imu", "IsaacImuSensorAPI" }, { "/World/C/Counter", g_kCounterSchema } });
    const uint64_t floor = stage.initialFloor;
    MixedOptions options;
    options.counterFaults = { { 2, Fault::eMapFailed } };
    auto participant = makeMixedParticipant(options);
    start(*participant, stage);
    const std::array<bool, 3> counterValid{ true, false, true };
    for (int step = 0; step < 3; ++step)
    {
        const uint64_t ordinal = floor + 2 + 2 * step;
        stage.seal(ordinal);
        const int64_t timeNs = static_cast<int64_t>(step + 1) * g_kDtNs;
        auto executed = participant->executeNative(activation(ordinal, ordinal + 1, timeNs, g_kDtNs));
        REQUIRE_MESSAGE(executed.hasValue(), executed.getError().message);
        stage.seal(ordinal + 1);
        CHECK(stage.frame("/Render/AImu", "SpecificForce", ordinal + 1).ok);
        CHECK(stage.frame("/Render/CCounter", "value", ordinal + 1).ok == counterValid[step]);
    }
    CHECK(participant->close().hasValue());
}

TEST_CASE("an output whose map fails with an internal error fails the activation")
{
    Stage stage(g_kMixedScene, { { "/World/A/Imu", "IsaacImuSensorAPI" }, { "/World/C/Counter", g_kCounterSchema } });
    const uint64_t floor = stage.initialFloor;
    MixedOptions options;
    options.counterFaults = { { 2, Fault::eMapInternal } };
    auto participant = makeMixedParticipant(options);
    start(*participant, stage);
    for (int step = 0; step < 2; ++step)
    {
        const uint64_t ordinal = floor + 2 + 2 * step;
        stage.seal(ordinal);
        const int64_t timeNs = static_cast<int64_t>(step + 1) * g_kDtNs;
        auto executed = participant->executeNative(activation(ordinal, ordinal + 1, timeNs, g_kDtNs));
        if (step == 0)
        {
            REQUIRE_MESSAGE(executed.hasValue(), executed.getError().message);
            stage.seal(ordinal + 1);
            continue;
        }
        REQUIRE_FALSE(executed.hasValue());
        CHECK_MESSAGE(executed.getError().message.find("(INTERNAL)") != std::string::npos, executed.getError().message);
    }
    CHECK(participant->close().hasValue());
}

TEST_CASE("an output whose map requires a reset is invalid, and the providers reset before the next step")
{
    Stage stage(g_kMixedScene, { { "/World/A/Imu", "IsaacImuSensorAPI" }, { "/World/C/Counter", g_kCounterSchema } });
    const uint64_t floor = stage.initialFloor;
    MixedOptions options;
    options.counterFaults = { { 2, Fault::eMapResetRequired } };
    auto participant = makeMixedParticipant(options);
    start(*participant, stage);
    std::vector<bool> imuValid;
    std::vector<double> counts; // the counter's value, or -1 for an invalid frame
    for (int step = 0; step < 4; ++step)
    {
        const uint64_t ordinal = floor + 2 + 2 * step;
        stage.seal(ordinal);
        const int64_t timeNs = static_cast<int64_t>(step + 1) * g_kDtNs;
        auto executed = participant->executeNative(activation(ordinal, ordinal + 1, timeNs, g_kDtNs));
        REQUIRE_MESSAGE(executed.hasValue(), executed.getError().message);
        stage.seal(ordinal + 1);
        imuValid.push_back(stage.frame("/Render/AImu", "SpecificForce", ordinal + 1).ok);
        const FrameRead counter = stage.frame("/Render/CCounter", "value", ordinal + 1);
        counts.push_back(counter.ok && !counter.values.empty() ? counter.values.front() : -1.0);
    }
    // The counter's output is invalid at its second step, and the IMU of that step still publishes. The counter counts
    // its steps since its last reset, so the reset before the third step restarts it at one.
    CHECK(counts == std::vector<double>{ 1.0, -1.0, 1.0, 2.0 });
    CHECK(imuValid == std::vector<bool>{ true, true, true, true });
    CHECK(participant->close().hasValue());
}

TEST_CASE("an output whose map answers INVALID_ARGUMENT fails the activation")
{
    Stage stage(g_kMixedScene, { { "/World/A/Imu", "IsaacImuSensorAPI" }, { "/World/C/Counter", g_kCounterSchema } });
    const uint64_t floor = stage.initialFloor;
    MixedOptions options;
    options.counterFaults = { { 2, Fault::eMapInvalidArgument } };
    auto participant = makeMixedParticipant(options);
    start(*participant, stage);
    for (int step = 0; step < 2; ++step)
    {
        const uint64_t ordinal = floor + 2 + 2 * step;
        stage.seal(ordinal);
        auto executed = participant->executeNative(activation(ordinal, ordinal + 1, (step + 1) * g_kDtNs, g_kDtNs));
        if (step == 0)
        {
            REQUIRE_MESSAGE(executed.hasValue(), executed.getError().message);
            stage.seal(ordinal + 1);
            continue;
        }
        REQUIRE_FALSE(executed.hasValue());
        CHECK_MESSAGE(
            executed.getError().message.find("(INVALID_ARGUMENT)") != std::string::npos, executed.getError().message);
    }
    CHECK(participant->close().hasValue());
}

TEST_CASE("an output whose producer failed or has not finished, or that needs a CUDA wait, is invalid in that frame")
{
    // The counter's outputs map at its second step, but cannot be read: the IMU, of another provider, publishes every
    // step, and the counter recovers at its third.
    for (const Fault fault : { Fault::eMapProducerFailed, Fault::eMapPending, Fault::eMapCudaWait })
    {
        CAPTURE(static_cast<int>(fault));
        Stage stage(g_kMixedScene, { { "/World/A/Imu", "IsaacImuSensorAPI" }, { "/World/C/Counter", g_kCounterSchema } });
        const uint64_t floor = stage.initialFloor;
        MixedOptions options;
        options.counterFaults = { { 2, fault } };
        auto participant = makeMixedParticipant(options);
        start(*participant, stage);
        std::vector<double> counts; // the counter's value, or -1 for an invalid frame
        for (int step = 0; step < 3; ++step)
        {
            const uint64_t ordinal = floor + 2 + 2 * step;
            stage.seal(ordinal);
            const int64_t timeNs = static_cast<int64_t>(step + 1) * g_kDtNs;
            auto executed = participant->executeNative(activation(ordinal, ordinal + 1, timeNs, g_kDtNs));
            REQUIRE_MESSAGE(executed.hasValue(), executed.getError().message);
            stage.seal(ordinal + 1);
            CAPTURE(step);
            // The IMU publishes this step's frame, not a stale one.
            const FrameRead imu = stage.frame("/Render/AImu", "SpecificForce", ordinal + 1);
            CHECK(imu.ok);
            CHECK(imu.time == timeNs);
            // The counter's frame is invalid exactly at its second step, and otherwise this step's full frame.
            const FrameRead counter = stage.frame("/Render/CCounter", "value", ordinal + 1);
            CHECK(counter.ok == (step != 1));
            if (counter.ok)
            {
                CHECK(counter.time == timeNs);
                CHECK(counter.values.size() == g_kCounterWidth);
            }
            counts.push_back(counter.ok && !counter.values.empty() ? counter.values.front() : -1.0);
        }
        // No reset follows, so the counter keeps counting its steps.
        CHECK(counts == std::vector<double>{ 1.0, -1.0, 3.0 });
        CHECK(participant->close().hasValue());
    }
}

TEST_CASE("an output that maps two tensors of its own name fails the activation")
{
    Stage stage(g_kMixedScene, { { "/World/A/Imu", "IsaacImuSensorAPI" }, { "/World/C/Counter", g_kCounterSchema } });
    const uint64_t floor = stage.initialFloor;
    MixedOptions options;
    options.counterFaults = { { 2, Fault::eMapTwoTensors } };
    auto participant = makeMixedParticipant(options);
    start(*participant, stage);
    for (int step = 0; step < 2; ++step)
    {
        const uint64_t ordinal = floor + 2 + 2 * step;
        stage.seal(ordinal);
        auto executed = participant->executeNative(activation(ordinal, ordinal + 1, (step + 1) * g_kDtNs, g_kDtNs));
        if (step == 0)
        {
            REQUIRE_MESSAGE(executed.hasValue(), executed.getError().message);
            stage.seal(ordinal + 1);
            continue;
        }
        REQUIRE_FALSE(executed.hasValue());
        CHECK_MESSAGE(executed.getError().message.find("two tensors named value") != std::string::npos,
                      executed.getError().message);
    }
    CHECK(participant->close().hasValue());
}

TEST_CASE("resets that providers ask for fail the run past the window's limit, also between successful steps")
{
    // From its second step, the counter's maps ask for a reset at every step, or at every other one, which the
    // consecutive failure count would never catch. With a limit of two, the third activation needing one fails.
    struct Case
    {
        const char* name;
        uint64_t every;
        int failedAt;
    };
    for (const Case& scenario : { Case{ "every step", 1, 4 }, Case{ "every other step", 2, 6 } })
    {
        CAPTURE(scenario.name);
        Stage stage(g_kMixedScene, { { "/World/A/Imu", "IsaacImuSensorAPI" }, { "/World/C/Counter", g_kCounterSchema } });
        MixedOptions options;
        for (uint64_t call = 2; call <= 12; call += scenario.every)
        {
            options.counterFaults[call] = Fault::eMapResetRequired;
        }
        options.maxResets = 2;
        auto participant = makeMixedParticipant(options);
        start(*participant, stage);
        std::optional<interfaces::Status> error;
        int step = 1;
        for (; step <= 8; ++step)
        {
            const uint64_t ordinal = stage.initialFloor + 2 * static_cast<uint64_t>(step);
            stage.seal(ordinal);
            auto executed = participant->executeNative(activation(ordinal, ordinal + 1, step * g_kDtNs, g_kDtNs));
            if (!executed)
            {
                error = executed.getError();
                break;
            }
            stage.seal(ordinal + 1);
        }
        REQUIRE(error);
        CHECK(step == scenario.failedAt);
        CHECK_MESSAGE(error->message.find("3 of the last") != std::string::npos, error->message);
        CHECK(participant->close().hasValue());
    }
}

namespace
{

/** The IMU scene, whose product /Render/AImu authors ``token`` as its isaac:sensor:provider, or none. */
std::string routedScene(const std::optional<std::string>& token)
{
    return sceneWithProductAttribute(token ? "token isaac:sensor:provider = \"" + *token + "\"" : "");
}

/** The sensor models of each physics provider of a participant, by token. */
using Models = std::map<std::string, isaacsim::sensors::interfaces::SensorModels>;

/** The ideal IMU model, under world ``gravity``. */
isaacsim::sensors::interfaces::SensorModels idealImu(const std::array<double, 3>& gravity = g_kGravity)
{
    return { std::make_shared<sensor::Imu>(models::vec3(gravity[0], gravity[1], gravity[2])) };
}

/**
 * A mock engine context that holds both IMU bodies, whose prims it reports apply ``primSchema``, recorded in
 * ``worlds``.
 */
std::shared_ptr<MockSimulationData> makeWorld(std::vector<std::weak_ptr<MockSimulationData>>& worlds,
                                              const std::string& primSchema = sensor::g_kImuSchema)
{
    auto world = std::make_shared<MockSimulationData>();
    for (const std::string& imu : g_kImus)
    {
        world->addBody(imu, bodyState(0));
        world->setAppliedSchemas(imu, { primSchema });
    }
    worlds.push_back(world);
    return world;
}

/**
 * A participant with one physics provider of ``models`` for each token, each named "test.<token>" and reading its own
 * mock engine context (see makeWorld()), which it records in ``worlds``. The providers of ``writingTokens`` pose as
 * ones that write the stage (SensorProvider::writesStage).
 */
std::shared_ptr<SensorParticipant> makeRoutedParticipant(Models models,
                                                         std::shared_ptr<std::vector<std::weak_ptr<MockSimulationData>>> worlds,
                                                         const std::string& primSchema = sensor::g_kImuSchema,
                                                         const std::set<std::string>& writingTokens = {})
{
    SensorParticipant::Providers providers;
    for (const auto& [token, sensorModels] : models)
    {
        auto provider = sensor::makePhysicsProvider(makeWorld(*worlds, primSchema), "test." + token, sensorModels);
        REQUIRE(provider.hasValue());
        if (writingTokens.count(token) != 0)
        {
            auto released = provider.getValue().release();
            released->writesStage = true;
            provider.getValue() = SensorParticipant::ProviderHandle(*released);
        }
        providers.emplace(token, std::move(provider.getValue()));
    }
    auto created = SensorParticipant::create(
        std::make_shared<MockSimulationData>(), interfaces::RationalRate{ 60, 1 }, "routed", std::move(providers));
    REQUIRE_MESSAGE(created.hasValue(), created.getError().message);
    return created.getValue();
}

/** Checks that ``force`` is the ideal IMU's SpecificForce at step 0 under g_kGravity, or, with ``noisy``, is not. */
void checkSpecificForce(const FrameRead& force, bool noisy = false)
{
    REQUIRE(force.ok);
    REQUIRE(force.values.size() == 3);
    std::array<double, 3> expectedForce{}, expectedAngular{};
    expected(0, expectedForce, expectedAngular);
    double deviation = 0.0;
    for (size_t axis = 0; axis < 3; ++axis)
    {
        deviation = std::max(deviation, std::abs(force.values[axis] - expectedForce[axis]));
    }
    if (noisy)
    {
        CHECK(deviation > 1e-3);
    }
    else
    {
        CHECK(deviation < 1e-3);
    }
}

/** Whether every context in ``worlds`` is released. */
bool released(const std::vector<std::weak_ptr<MockSimulationData>>& worlds)
{
    return std::all_of(worlds.begin(), worlds.end(), [](const auto& world) { return world.expired(); });
}

} // namespace

TEST_CASE("a participant reports writing only through its WorldState when no provider writes the stage")
{
    using isaacsim::common::ovstage::NativeOutputWrites;
    // One provider that leaves the stage to the participant, one that writes it, and both kinds together.
    for (const bool writes : { false, true })
    {
        CAPTURE(writes);
        Stage stage;
        auto world = std::make_shared<MockSimulationData>();
        ProviderTraits traits;
        traits.writesStage = writes;
        auto participant = makeParticipant({}, 10, world, { 60, 1 }, true, 0, g_kDeadline, traits);
        // Before initialization, the participant does not know its providers, so it reports the safest answer.
        CHECK(participant->lastOutputWrites() == NativeOutputWrites::eStructure);
        const uint64_t floor = stage.initialFloor;
        REQUIRE(participant->initializeNative(stage.initialization()).hasValue());
        REQUIRE(participant->executeNative(activation(floor, floor + 1, 0, 0)).hasValue());
        const uint64_t ordinal = floor + 2;
        stage.seal(ordinal);
        REQUIRE(participant->executeNative(activation(ordinal, ordinal + 1, g_kDtNs, g_kDtNs)).hasValue());
        CHECK(participant->lastOutputWrites() ==
              (writes ? NativeOutputWrites::eStructure : NativeOutputWrites::eWorldStateOnly));
        CHECK(participant->close().hasValue());
    }
    for (const bool mixed : { false, true })
    {
        CAPTURE(mixed);
        const std::string scene = routedScene(std::string("first"));
        Stage stage(scene.c_str());
        auto worlds = std::make_shared<std::vector<std::weak_ptr<MockSimulationData>>>();
        // The physics provider leaves the stage to the participant; one that writes it makes the participant report
        // structure, whichever provider serves the products.
        auto participant =
            makeRoutedParticipant({ { "first", idealImu() }, { "second", idealImu() } }, worlds, sensor::g_kImuSchema,
                                  mixed ? std::set<std::string>{ "second" } : std::set<std::string>{});
        start(*participant, stage);
        static_cast<void>(stepOnce(*participant, stage));
        CHECK(participant->lastOutputWrites() ==
              (mixed ? NativeOutputWrites::eStructure : NativeOutputWrites::eWorldStateOnly));
        CHECK(participant->close().hasValue());
        CHECK(released(*worlds));
    }
}

TEST_CASE("a provider token reads back from the stage as a one-element string list, which the participant routes by")
{
    const std::string scene = routedScene(std::string("second"));
    Stage stage(scene.c_str());
    auto value = stage.state->read(
        interfaces::Query(std::vector<std::string>{ g_kProductPaths[0] }), "isaac:sensor:provider", stage.initialFloor);
    REQUIRE_MESSAGE(value.hasValue(), value.getError().message);
    const auto& storage = value.getValue().getStorage();
    const auto* tokens = std::get_if<interfaces::Values::StringList>(&storage);
    REQUIRE(tokens != nullptr);
    CHECK(*tokens == interfaces::Values::StringList{ "second" });
}

TEST_CASE("a provider token overwritten after the input ordinal leaves its product as it is, and the others run")
{
    const std::string scene = routedScene(std::string("first"));
    Stage stage(scene.c_str());
    const auto initialization = stage.initialization();
    const uint64_t newer = initialization.inputOrdinal + 1;
    const auto write =
        stage.state->write(interfaces::Query(std::vector<std::string>{ g_kProductPaths[0] }), "isaac:sensor:provider",
                           interfaces::Values(interfaces::Values::StringList{ "second" }), newer);
    REQUIRE_MESSAGE(write.hasValue(), write.getError().message);
    stage.seal(newer);

    // The stage keeps the latest token only, so the read at the input ordinal fails instead of silently returning
    // "second". The product cannot be routed, and is left unserved instead of failing the participant.
    auto worlds = std::make_shared<std::vector<std::weak_ptr<MockSimulationData>>>();
    auto participant = makeRoutedParticipant({ { "first", idealImu() }, { "second", idealImu() } }, worlds);
    auto initialized = participant->initializeNative(initialization);
    REQUIRE_MESSAGE(initialized.hasValue(), initialized.getError().message);
    CHECK(participant->close().hasValue());
    CHECK(released(*worlds));
}

TEST_CASE("a product without a token, or whose token names no provider, is not served until its token names one")
{
    // /Render/BImu names "physics", which neither provider is, so it stays unserved throughout.
    for (const std::optional<std::string>& token :
         { std::optional<std::string>{}, std::optional<std::string>{ "" }, std::optional<std::string>{ "missing" } })
    {
        CAPTURE(token.value_or("(none)"));
        Stage stage(routedScene(token).c_str());
        auto worlds = std::make_shared<std::vector<std::weak_ptr<MockSimulationData>>>();
        auto participant =
            makeRoutedParticipant({ { "first", idealImu({ 0.0, 0.0, 0.0 }) }, { "second", idealImu() } }, worlds);
        start(*participant, stage);
        const uint64_t floor = stage.initialFloor;
        stage.seal(floor + 2);
        auto idle = participant->executeNative(activation(floor + 2, floor + 3, g_kDtNs, g_kDtNs));
        REQUIRE_MESSAGE(idle.hasValue(), idle.getError().message);
        CHECK_FALSE(idle.getValue()); // no sensor, so nothing written
        stage.seal(floor + 3);
        for (const std::string& product : g_kProductPaths)
        {
            CHECK_FALSE(
                readNumbers(*stage.state, varOf(product, "SpecificForce"), g_kFrameValidAttribute, floor + 3).hasValue());
        }

        // Once its token names "second", the next activation serves it.
        author(stage, g_kProductPaths[0], "isaac:sensor:provider", tokenValue("second"), floor + 4);
        stage.seal(floor + 4);
        auto served = participant->executeNative(activation(floor + 4, floor + 5, 2 * g_kDtNs, g_kDtNs));
        REQUIRE_MESSAGE(served.hasValue(), served.getError().message);
        CHECK(served.getValue());
        stage.seal(floor + 5);
        checkSpecificForce(stage.frame(g_kProductPaths[0], "SpecificForce", floor + 5));
        CHECK_FALSE(
            readNumbers(*stage.state, varOf(g_kProductPaths[1], "SpecificForce"), g_kFrameValidAttribute, floor + 5)
                .hasValue());
        CHECK(participant->close().hasValue());
        REQUIRE(worlds->size() == 2);
        CHECK(released(*worlds));
    }
}

TEST_CASE("a product routed by its token is served by that provider, also when another claims its schema too")
{
    const std::string scene = routedScene(std::string("second"));
    Stage stage(scene.c_str());
    auto worlds = std::make_shared<std::vector<std::weak_ptr<MockSimulationData>>>();
    // Both claim the IMU schema; only "second" subtracts g_kGravity, so the values show which one serves the product.
    auto participant =
        makeRoutedParticipant({ { "first", idealImu({ 0.0, 0.0, 0.0 }) }, { "second", idealImu() } }, worlds);
    start(*participant, stage);
    checkSpecificForce(stage.frame(g_kProductPaths[0], "SpecificForce", stepOnce(*participant, stage)));
    CHECK(participant->close().hasValue());
    REQUIRE(worlds->size() == 2);
    CHECK(released(*worlds));
}

TEST_CASE("a product whose sensor is not enabled is not served")
{
    std::string scene = g_kScene;
    const std::string product = "def RenderProduct \"AImu\"";
    const size_t found = scene.find(product);
    REQUIRE(found != std::string::npos);
    const size_t open = scene.find('{', found);
    REQUIRE(open != std::string::npos);
    scene.insert(open + 1, "\n            bool isaac:sensor:enabled = false\n");
    Stage stage(scene.c_str());
    auto world = std::make_shared<MockSimulationData>();
    auto participant = makeParticipant({}, 10, world, { 60, 1 }, false);
    auto initialized = participant->initializeNative(stage.initialization());
    REQUIRE_MESSAGE(initialized.hasValue(), initialized.getError().message);
    const uint64_t floor = stage.initialFloor;
    REQUIRE(participant->executeNative(activation(floor, floor + 1, 0, 0)).hasValue());
    const uint64_t ordinal = floor + 2;
    stage.seal(ordinal);
    REQUIRE(participant->executeNative(activation(ordinal, ordinal + 1, 16'666'667, 16'666'667)).hasValue());
    stage.seal(ordinal + 1);
    // The enabled IMU publishes; the disabled one's RenderVar holds no frame.
    CHECK(stage.frame("/Render/BImu", "SpecificForce", ordinal + 1).ok);
    CHECK_FALSE(
        readNumbers(*stage.state, varOf("/Render/AImu", "SpecificForce"), g_kFrameValidAttribute, ordinal + 1).hasValue());
    CHECK(participant->close().hasValue());
}

TEST_CASE("a participant serves only the products of its host")
{
    // /Render/BImu names host 1; /Render/AImu has the default host 0.
    const std::string scene = sceneWithProductAttribute("uint isaac:sensor:host = 1", "BImu");
    for (const uint32_t served : { 0U, 1U, 2U })
    {
        CAPTURE(served);
        Stage stage(scene.c_str());
        auto world = std::make_shared<MockSimulationData>();
        auto participant = makeParticipant({}, 10, world, { 60, 1 }, false, served);
        start(*participant, stage);
        const uint64_t ordinal = stepOnce(*participant, stage);
        for (size_t index = 0; index < g_kProductPaths.size(); ++index)
        {
            CAPTURE(g_kProductPaths[index]);
            const bool written = readNumbers(*stage.state, varOf(g_kProductPaths[index], "SpecificForce"),
                                             g_kFrameValidAttribute, ordinal)
                                     .hasValue();
            CHECK(written == (index == served));
        }
        CHECK(participant->close().hasValue());
    }
}

TEST_CASE("a product gains or loses its sensor at the next activation when it is disabled, moved or removed")
{
    // Each IMU's first sample after its sensor is created has no history, so a new sensor shows as an invalid frame.
    Stage stage;
    const uint64_t floor = stage.initialFloor;
    auto world = std::make_shared<MockSimulationData>();
    // A provider that a token routes a product to checks that the product's prims apply a schema it claims.
    for (const std::string& imu : g_kImus)
    {
        world->setAppliedSchemas(imu, { sensor::g_kImuSchema });
    }
    auto participant = makeParticipant({}, 10, world, { 60, 1 }, true);
    start(*participant, stage);
    const std::string& a = g_kProductPaths[0];
    const std::string& b = g_kProductPaths[1];
    // The edit before each activation, and the frame each product's specific force then holds: its identity, and
    // whether it is valid.
    struct Step
    {
        std::function<void(uint64_t)> edit;
        uint64_t frameOfA;
        bool validA;
        uint64_t frameOfB;
        bool validB;
    };
    const std::vector<Step> steps{
        { {}, 0, false, 0, false },
        { {}, 1, true, 1, true },
        // Disabled: A's sensor is destroyed, and its RenderVars keep their last frame.
        { [&](uint64_t at) { author(stage, a, "isaac:sensor:enabled", boolValue(false), at); }, 1, true, 2, true },
        // Enabled again: a new sensor, whose frame identities continue.
        { [&](uint64_t at) { author(stage, a, "isaac:sensor:enabled", boolValue(true), at); }, 2, false, 3, true },
        { {}, 3, true, 4, true },
        // Moved to another host, then back.
        { [&](uint64_t at) { author(stage, a, "isaac:sensor:host", hostValue(1), at); }, 3, true, 5, true },
        { [&](uint64_t at) { author(stage, a, "isaac:sensor:host", hostValue(0), at); }, 4, false, 6, true },
        // A removed from the stage.
        { [&](uint64_t at) { REQUIRE(stage.state->removePrims({ a }, at).hasValue()); }, 4, false, 7, true },
    };
    for (size_t index = 0; index < steps.size(); ++index)
    {
        CAPTURE(index);
        const uint64_t ordinal = floor + 2 + 2 * index;
        if (steps[index].edit)
        {
            steps[index].edit(ordinal);
        }
        stage.seal(ordinal);
        const int64_t timeNs = static_cast<int64_t>(index + 1) * g_kDtNs;
        auto executed = participant->executeNative(activation(ordinal, ordinal + 1, timeNs, g_kDtNs));
        REQUIRE_MESSAGE(executed.hasValue(), executed.getError().message);
        stage.seal(ordinal + 1);
        const OutputRead forceOfA = stage.output(varOf(a, "SpecificForce"), "SpecificForce", "", ordinal + 1);
        const OutputRead forceOfB = stage.output(varOf(b, "SpecificForce"), "SpecificForce", "", ordinal + 1);
        CHECK(forceOfA.frameId == steps[index].frameOfA);
        CHECK(forceOfA.valid == steps[index].validA);
        CHECK(forceOfB.frameId == steps[index].frameOfB);
        CHECK(forceOfB.valid == steps[index].validB);
    }
    CHECK(participant->close().hasValue());
}

TEST_CASE("a product cloned, removed or retyped between activations is followed under seals of WorldState writes")
{
    // A simulation seals the ordinals it publishes for WorldState writes only, which the stage counts as no change of
    // presence. A clone and a removal change presence; a write of a prim type does not, and the change read finds it.
    Stage stage;
    auto participant = makeParticipant({}, 10, std::make_shared<MockSimulationData>(), { 60, 1 }, false);
    start(*participant, stage);
    const std::string& a = g_kProductPaths[0];
    const std::string& b = g_kProductPaths[1];
    const std::string c = "/Render/CImu";
    const auto seal = [&](uint64_t at)
    { REQUIRE(stage.state->advanceWriteFloor(at, isaacsim::usd::ovstage::SealedWrites::eWorldStateOnly).hasValue()); };
    // Writes the prim type of ``prim`` as WorldState stores it, a dictionary token.
    const auto retype = [&](const std::string& prim, const std::string& type, uint64_t at)
    {
        auto* instance = static_cast<ovstage_instance_t*>(isaacsim::usd::ovstage::getStagePtr(stage.id()));
        const ovx_string_t text{ type.data(), type.size() };
        ovx_token_t token{};
        REQUIRE(path_dictionary_create_tokens_from_strings(ovstage_get_path_dictionary(instance), &text, 1, &token).status ==
                OVX_API_SUCCESS);
        author(stage, prim, "usd-prim-type", interfaces::Values(array::Array(std::vector<uint64_t>{ token.raw_id })), at);
    };
    // The edit before each activation, and which products' sensors publish in it. A product whose sensor is destroyed
    // keeps its last frame; C, a clone of A, selects its own RenderVars.
    struct Step
    {
        std::function<void(uint64_t)> edit;
        std::map<std::string, bool> publishes;
    };
    const std::vector<Step> steps{
        { {}, { { a, true }, { b, true }, { c, false } } },
        { [&](uint64_t at) { REQUIRE(stage.state->clone(a, { c }, at).hasValue()); },
          { { a, true }, { b, true }, { c, true } } },
        // B's RenderVars stay: only the product is removed.
        { [&](uint64_t at) { REQUIRE(stage.state->removePrims({ b }, at).hasValue()); },
          { { a, true }, { b, false }, { c, true } } },
        { [&](uint64_t at) { retype(a, "Xform", at); }, { { a, false }, { b, false }, { c, true } } },
        { [&](uint64_t at) { retype(a, "RenderProduct", at); }, { { a, true }, { b, false }, { c, true } } },
        { {}, { { a, true }, { b, false }, { c, true } } },
    };
    std::map<std::string, std::optional<FrameRead>> last;
    uint64_t ordinal = stage.initialFloor + 2;
    for (size_t index = 0; index < steps.size(); ++index)
    {
        CAPTURE(index);
        if (steps[index].edit)
        {
            steps[index].edit(ordinal);
        }
        seal(ordinal);
        const int64_t timeNs = static_cast<int64_t>(index + 1) * g_kDtNs;
        auto executed = participant->executeNative(activation(ordinal, ordinal + 1, timeNs, g_kDtNs));
        REQUIRE_MESSAGE(executed.hasValue(), executed.getError().message);
        seal(ordinal + 1);
        for (const auto& [product, publishes] : steps[index].publishes)
        {
            CAPTURE(product);
            const auto frame = lastFrame(stage, product, ordinal + 1);
            CHECK(publishes == (frame && frame->ok && !samePublication(frame, last[product])));
            last[product] = frame;
        }
        ordinal += 2;
    }
    CHECK(participant->close().hasValue());
}

TEST_CASE("a participant on a stage with no products initializes and steps without writing")
{
    const char* const scene = R"usda(#usda 1.0
def Xform "World"
{
}
)usda";
    Stage stage(scene, {});
    auto world = std::make_shared<MockSimulationData>();
    auto participant = makeParticipant({}, 10, world);
    start(*participant, stage);
    const uint64_t floor = stage.initialFloor;
    for (uint64_t step = 1; step <= 2; ++step)
    {
        const uint64_t ordinal = floor + 2 * step;
        stage.seal(ordinal);
        auto executed =
            participant->executeNative(activation(ordinal, ordinal + 1, static_cast<int64_t>(step) * g_kDtNs, g_kDtNs));
        REQUIRE_MESSAGE(executed.hasValue(), executed.getError().message);
        CHECK_FALSE(executed.getValue());
        stage.seal(ordinal + 1);
    }
    CHECK(participant->close().hasValue());
}

TEST_CASE("a joint state product that its provider refuses is not served, and the participant runs")
{
    // /Render/AImu's prim applies the joint state schema, and its token routes it to a provider of IMUs only, which
    // refuses it; /Render/BImu's prim applies no schema, so no provider claims it.
    const std::string scene = routedScene(std::string("imu"));
    Stage stage(scene.c_str(), { { g_kImus[0], sensor::g_kJointStateSchema } });
    auto worlds = std::make_shared<std::vector<std::weak_ptr<MockSimulationData>>>();
    auto participant = makeRoutedParticipant({ { "imu", idealImu() } }, worlds, sensor::g_kJointStateSchema);
    start(*participant, stage);
    const uint64_t floor = stage.initialFloor;
    stage.seal(floor + 2);
    auto executed = participant->executeNative(activation(floor + 2, floor + 3, g_kDtNs, g_kDtNs));
    REQUIRE_MESSAGE(executed.hasValue(), executed.getError().message);
    CHECK_FALSE(executed.getValue());
    stage.seal(floor + 3);
    CHECK_FALSE(readNumbers(*stage.state, varOf(g_kProductPaths[0], "SpecificForce"), g_kFrameValidAttribute, floor + 3)
                    .hasValue());
    CHECK(participant->close().hasValue());
    REQUIRE(worlds->size() == 1);
    CHECK(released(*worlds));
}

TEST_CASE("a refused product is tried again when its routing attributes are written, even back to the same values")
{
    // A write to the other product's routing attributes makes the participant read every product's: as one read, or,
    // when that product's host is not one integer, one read per product.
    for (const bool malformed : { false, true })
    {
        CAPTURE(malformed);
        // /Render/AImu's prim applies the joint state schema, which its IMU provider refuses.
        const std::string scene = routedScene(std::string("imu"));
        Stage stage(scene.c_str(), { { g_kImus[0], sensor::g_kJointStateSchema } });
        auto worlds = std::make_shared<std::vector<std::weak_ptr<MockSimulationData>>>();
        auto participant = makeRoutedParticipant({ { "imu", idealImu() } }, worlds, sensor::g_kJointStateSchema);
        start(*participant, stage);
        const uint64_t floor = stage.initialFloor;
        stage.seal(floor + 2);
        auto refused = participant->executeNative(activation(floor + 2, floor + 3, g_kDtNs, g_kDtNs));
        REQUIRE_MESSAGE(refused.hasValue(), refused.getError().message);
        stage.seal(floor + 3);
        const auto servesA = [&](uint64_t ordinal)
        {
            return readNumbers(*stage.state, varOf(g_kProductPaths[0], "SpecificForce"), g_kFrameValidAttribute, ordinal)
                .hasValue();
        };
        CHECK_FALSE(servesA(floor + 3));

        // Its prim applies the IMU schema now, but without a write to its routing attributes it is not tried again.
        REQUIRE(worlds->size() == 1);
        auto world = worlds->front().lock();
        REQUIRE(world.get() != nullptr);
        world->setAppliedSchemas(g_kImus[0], { sensor::g_kImuSchema });
        world.reset();
        if (malformed)
        {
            author(stage, g_kProductPaths[1], "isaac:sensor:host", tokenValue("3"), floor + 4);
        }
        else
        {
            author(stage, g_kProductPaths[1], "isaac:sensor:enabled", boolValue(true), floor + 4);
        }
        stage.seal(floor + 4);
        auto unwritten = participant->executeNative(activation(floor + 4, floor + 5, 2 * g_kDtNs, g_kDtNs));
        REQUIRE_MESSAGE(unwritten.hasValue(), unwritten.getError().message);
        stage.seal(floor + 5);
        CHECK_FALSE(servesA(floor + 5));

        // Writing the value it holds tries it again.
        author(stage, g_kProductPaths[0], "isaac:sensor:enabled", boolValue(true), floor + 6);
        stage.seal(floor + 6);
        auto served = participant->executeNative(activation(floor + 6, floor + 7, 3 * g_kDtNs, g_kDtNs));
        REQUIRE_MESSAGE(served.hasValue(), served.getError().message);
        CHECK(served.getValue());
        stage.seal(floor + 7);
        CHECK(servesA(floor + 7));
        CHECK(participant->close().hasValue());
        CHECK(released(*worlds));
    }
}

TEST_CASE("a refused product is tried again when a routing attribute is removed as products are added")
{
    // /Render/AImu authors the default of isaac:sensor:enabled, and its prim applies the joint state schema, which its
    // IMU provider refuses.
    const std::string scene = sceneWithProductAttribute("bool isaac:sensor:enabled = true");
    Stage stage(scene.c_str(), { { g_kImus[0], sensor::g_kJointStateSchema } });
    auto worlds = std::make_shared<std::vector<std::weak_ptr<MockSimulationData>>>();
    auto participant = makeRoutedParticipant({ { "physics", idealImu() } }, worlds, sensor::g_kJointStateSchema);
    start(*participant, stage);
    worlds->front().lock()->setAppliedSchemas(g_kImus[0], { sensor::g_kImuSchema });
    // Removing the attribute leaves its value as it was; a clone adds a product in the same activation.
    REQUIRE(isaacsim::usd::ovstage::removePrimAttribute(stage.id(), g_kProductPaths[0], "isaac:sensor:enabled"));
    const uint64_t ordinal = stage.state->getWriteFloor().getValue() + 1;
    REQUIRE(stage.state->clone(g_kProductPaths[1], { "/Render/CImu" }, ordinal).hasValue());
    stage.seal(ordinal);
    auto served = participant->executeNative(activation(ordinal, ordinal + 1, g_kDtNs, g_kDtNs));
    REQUIRE_MESSAGE(served.hasValue(), served.getError().message);
    stage.seal(ordinal + 1);
    checkSpecificForce(stage.frame(g_kProductPaths[0], "SpecificForce", ordinal + 1));
    CHECK(participant->close().hasValue());
}

TEST_CASE("a sensor whose prim another writer changed after the input ordinal still watches its configuration")
{
    // AImu is enabled at activation 1, and another participant moves its IMU after that activation's input ordinal, so
    // its attributes cannot be listed at that ordinal. Its frame rate, written again at activation 3, recreates it.
    std::string scene = sceneWithProductAttribute("bool isaac:sensor:enabled = false", "AImu");
    const std::string imu = "def Camera \"Imu\"\n        {\n";
    scene.insert(scene.find(imu) + imu.size(), "            double2 omni:sensor:frameRate = (60, 1)\n");
    Stage stage(scene.c_str());
    auto participant = makeParticipant({}, 10, std::make_shared<MockSimulationData>());
    start(*participant, stage);
    uint64_t ordinal = stage.initialFloor + 2;
    std::vector<bool> valid;
    for (int step = 1; step <= 4; ++step)
    {
        if (step == 1)
        {
            author(stage, g_kProductPaths[0], "isaac:sensor:enabled", boolValue(true), ordinal);
        }
        const auto write = [&](const char* attribute, uint64_t at)
        {
            auto value = stage.state->read(interfaces::Query(std::vector<std::string>{ g_kImus[0] }), attribute, at - 1);
            REQUIRE(value.hasValue());
            author(stage, g_kImus[0], attribute, value.getValue(), at);
        };
        if (step == 3)
        {
            write("omni:sensor:frameRate", ordinal);
        }
        stage.seal(ordinal);
        const uint64_t output = step == 1 ? ordinal + 2 : ordinal + 1;
        if (step == 1)
        {
            write("omni:xform", ordinal + 1);
            stage.seal(ordinal + 1);
        }
        auto executed = participant->executeNative(activation(ordinal, output, step * g_kDtNs, g_kDtNs));
        REQUIRE_MESSAGE(executed.hasValue(), executed.getError().message);
        stage.seal(output);
        valid.push_back(stage.frame(g_kProductPaths[0], "SpecificForce", output).ok);
        ordinal = output + 1;
    }
    // A new sensor's first sample has no history: at its creation, and at its recreation.
    CHECK(valid == std::vector<bool>{ false, true, false, true });
    CHECK(participant->close().hasValue());
}

TEST_CASE("a served product's sensor is recreated when its configuration is written, and not when its prim moves")
{
    struct Case
    {
        std::string prim; ///< The prim of /Render/AImu's sensor whose attribute is written again.
        std::string attribute;
        bool recreated;
        bool authoredLater = false; ///< The attribute is first authored after the sensor is created, at step 2.
    };
    const std::vector<Case> cases{ { varOf(g_kProductPaths[0], "AngularVelocity"), "sourceName", true },
                                   { g_kProductPaths[0], "orderedVars", true },
                                   { g_kImus[0], "omni:sensor:frameRate", true },
                                   { g_kImus[0], "omni:xform", false },
                                   { g_kProductPaths[0], "omni:rtx:test:setting", false },
                                   { g_kImus[0], "test:authoredLater", false, true } };
    // The IMU on A authors its frame rate, the rate at which the participant runs, and its product a renderer setting.
    std::string scene = g_kScene;
    const std::string imu = "def Camera \"Imu\"\n        {\n";
    scene.insert(scene.find(imu) + imu.size(), "            double2 omni:sensor:frameRate = (60, 1)\n");
    const std::string product = "    def RenderProduct \"AImu\"\n    {\n";
    scene.insert(scene.find(product) + product.size(), "        float omni:rtx:test:setting = 1\n");
    for (const Case& current : cases)
    {
        CAPTURE(current.attribute);
        Stage stage(scene.c_str());
        auto participant = makeParticipant({}, 10, std::make_shared<MockSimulationData>());
        start(*participant, stage);
        const uint64_t floor = stage.initialFloor;
        for (uint64_t step = 1; step <= 3; ++step)
        {
            const uint64_t ordinal = floor + 2 * step;
            if (step == 2 && current.authoredLater)
            {
                author(stage, current.prim, current.attribute,
                       interfaces::Values(array::Array(std::vector<float>{ 1.0F })), ordinal);
            }
            if (step == 3)
            {
                // The value it holds, written again.
                auto value = stage.state->read(
                    interfaces::Query(std::vector<std::string>{ current.prim }), current.attribute, ordinal - 1);
                REQUIRE_MESSAGE(value.hasValue(), value.getError().message);
                author(stage, current.prim, current.attribute, value.getValue(), ordinal);
            }
            stage.seal(ordinal);
            auto executed = participant->executeNative(
                activation(ordinal, ordinal + 1, static_cast<int64_t>(step) * g_kDtNs, g_kDtNs));
            REQUIRE_MESSAGE(executed.hasValue(), executed.getError().message);
            stage.seal(ordinal + 1);
        }
        // A new sensor's first sample has no history.
        CHECK(stage.frame(g_kProductPaths[0], "SpecificForce", floor + 7).ok == !current.recreated);
        CHECK(stage.frame(g_kProductPaths[1], "SpecificForce", floor + 7).ok);
        CHECK(participant->close().hasValue());
    }
}

TEST_CASE("a product whose provider attribute does not hold one token is not served, and initialization succeeds")
{
    for (const char* declaration :
         { "token[] isaac:sensor:provider = [\"first\"]", "token[] isaac:sensor:provider = [\"first\", \"second\"]",
           "token[] isaac:sensor:provider = []", "int isaac:sensor:provider = 3" })
    {
        CAPTURE(declaration);
        const std::string scene = sceneWithProductAttribute(declaration);
        Stage stage(scene.c_str());
        auto worlds = std::make_shared<std::vector<std::weak_ptr<MockSimulationData>>>();
        auto participant = makeRoutedParticipant({ { "first", idealImu() }, { "second", idealImu() } }, worlds);
        // Attached reactively, it may start at any time.
        const NativeInitialization initialization = stage.initialization(true);
        auto initialized = participant->initializeNative(initialization);
        REQUIRE_MESSAGE(initialized.hasValue(), initialized.getError().message);
        // /Render/AImu is logged and left unserved; nothing it selects is written.
        stage.seal(stage.initialFloor + 2);
        auto stepped =
            participant->executeNative(activation(stage.initialFloor + 2, stage.initialFloor + 3, g_kDtNs, g_kDtNs));
        REQUIRE_MESSAGE(stepped.hasValue(), stepped.getError().message);
        stage.seal(stage.initialFloor + 3);
        CHECK_FALSE(readNumbers(*stage.state, varOf(g_kProductPaths[0], "SpecificForce"), g_kFrameValidAttribute,
                                stage.initialFloor + 3)
                        .hasValue());
        CHECK(participant->close().hasValue());
        REQUIRE(worlds->size() == 2);
        CHECK(released(*worlds));
    }
}

TEST_CASE("a served product whose enabled or host attribute does not hold one valid value stays served")
{
    // A routing attribute that cannot be read leaves its product as it is. Each value would, if it were read as a
    // number, unserve /Render/AImu: a disabled flag, or a host other than the participant's host 0.
    const std::vector<std::pair<const char*, interfaces::Values>> malformed{
        { "isaac:sensor:enabled", hostValue(0) },
        { "isaac:sensor:host", boolValue(true) },
        { "isaac:sensor:host", interfaces::Values(array::Array(std::vector<int32_t>{ -1 })) },
        { "isaac:sensor:host", interfaces::Values(array::Array(std::vector<double>{ 1.0 })) },
    };
    for (size_t index = 0; index < malformed.size(); ++index)
    {
        const auto& [attribute, value] = malformed[index];
        CAPTURE(index);
        Stage stage;
        auto world = std::make_shared<MockSimulationData>();
        auto participant = makeParticipant({}, 10, world, { 60, 1 }, false);
        start(*participant, stage);
        const uint64_t first = stepOnce(*participant, stage);
        std::vector<uint64_t> frameIds;
        for (const std::string& product : g_kProductPaths)
        {
            const FrameRead frame = stage.frame(product, "SpecificForce", first);
            REQUIRE(frame.ok);
            frameIds.push_back(frame.frameId);
        }
        author(stage, g_kProductPaths[0], attribute, value, first + 1);
        stage.seal(first + 1);
        auto executed = participant->executeNative(activation(first + 1, first + 2, 2 * g_kDtNs, g_kDtNs));
        REQUIRE_MESSAGE(executed.hasValue(), executed.getError().message);
        stage.seal(first + 2);
        // Both products still publish: /Render/BImu, read on its own, and /Render/AImu, whose sensor is kept.
        for (size_t product = 0; product < g_kProductPaths.size(); ++product)
        {
            CAPTURE(g_kProductPaths[product]);
            const FrameRead frame = stage.frame(g_kProductPaths[product], "SpecificForce", first + 2);
            CHECK(frame.ok);
            CHECK(frame.frameId == frameIds[product] + 1);
        }
        CHECK(participant->close().hasValue());
    }
}

TEST_CASE("a product that selects a RenderVar whose sourceName cannot be read is not served, and the others are")
{
    // /Render/AImu selects a RenderVar that does not exist beside SpecificForce. A RenderVar whose sourceName is not
    // a string reads as an empty name instead, which publishes invalid frames.
    std::string scene = g_kScene;
    const std::string selection = "rel orderedVars = [</Render/AImu/SpecificForce>, ";
    const size_t at = scene.find(selection);
    REQUIRE(at != std::string::npos);
    const size_t end = scene.find(']', at);
    scene.replace(at, end + 1 - at, "rel orderedVars = [</Render/AImu/SpecificForce>, </Render/AImu/Missing>]");
    Stage stage(scene.c_str());
    auto world = std::make_shared<MockSimulationData>();
    auto participant = makeParticipant({}, 10, world, { 60, 1 }, false);
    start(*participant, stage);
    const uint64_t ordinal = stepOnce(*participant, stage);
    CHECK(stage.frame(g_kProductPaths[1], "SpecificForce", ordinal).ok);
    // /Render/AImu's SpecificForce, whose sourceName can be read, is not written either.
    CHECK_FALSE(
        readNumbers(*stage.state, varOf(g_kProductPaths[0], "SpecificForce"), g_kFrameValidAttribute, ordinal).hasValue());
    CHECK(participant->close().hasValue());
}

TEST_CASE("an initialized participant refuses another initialization and keeps running")
{
    Stage stage;
    auto world = std::make_shared<MockSimulationData>();
    auto participant = makeParticipant({}, 10, world, { 60, 1 }, false);
    start(*participant, stage);
    auto again = participant->initializeNative(stage.initialization());
    REQUIRE_FALSE(again.hasValue());
    CHECK(again.getError().code == interfaces::StatusCode::ePreconditionFailed);
    CHECK(again.getError().message.find("already initialized") != std::string::npos);
    const uint64_t ordinal = stepOnce(*participant, stage);
    CHECK(stage.frame(g_kProductPaths[0], "SpecificForce", ordinal).ok);
    CHECK(participant->close().hasValue());
}

TEST_CASE("one participant routes IMUs by token to an ideal and a noisy provider, beside a counter")
{
    // /Render/AImu and /Render/BImu name the ideal and the noisy IMU provider, which both claim the IMU schema.
    std::string scene = sceneWithProductAttribute("token isaac:sensor:provider = \"ideal\"", "AImu");
    scene = sceneWithProductAttribute("token isaac:sensor:provider = \"noisy\"", "BImu", scene);
    const std::string world = "def Xform \"World\"\n{\n";
    scene.insert(scene.find(world) + world.size(),
                 "    def Xform \"C\"\n    {\n        def Camera \"Counter\"\n        {\n"
                 "        }\n    }\n\n");
    const std::string render = "def Scope \"Render\"\n{\n";
    scene.insert(scene.find(render) + render.size(),
                 "    def RenderProduct \"CCounter\"\n    {\n        rel camera = </World/C/Counter>\n"
                 "        token isaac:sensor:provider = \"counter\"\n        rel orderedVars = [</Render/CCounter/value>]\n"
                 "        def RenderVar \"value\"\n        {\n            string sourceName = \"value\"\n        }\n"
                 "    }\n\n");
    auto schemas = imuSchemas();
    schemas.emplace_back("/World/C/Counter", g_kCounterSchema);
    Stage stage(scene.c_str(), schemas);

    auto worlds = std::make_shared<std::vector<std::weak_ptr<MockSimulationData>>>();
    const auto gravity = models::vec3(g_kGravity[0], g_kGravity[1], g_kGravity[2]);
    models::ImuNoise noise;
    noise.linearAccelerationStddev = 1.0;
    noise.angularVelocityStddev = 1.0;
    noise.seed = 3;
    auto created = makeRoutedParticipant({ { "ideal", { std::make_shared<sensor::Imu>(gravity) } },
                                           { "noisy", { std::make_shared<sensor::NoisyImu>(noise, gravity) } },
                                           { "counter", { std::make_shared<CounterModel>() } } },
                                         worlds);
    for (const auto& world : *worlds)
    {
        world.lock()->setAppliedSchemas("/World/C/Counter", { g_kCounterSchema });
    }
    SensorParticipant& participant = *created;
    start(participant, stage);
    const uint64_t ordinal = stepOnce(participant, stage);
    checkSpecificForce(stage.frame("/Render/AImu", "SpecificForce", ordinal));
    checkSpecificForce(stage.frame("/Render/BImu", "SpecificForce", ordinal), true);
    const FrameRead counter = stage.frame("/Render/CCounter", "value", ordinal);
    REQUIRE(counter.ok);
    REQUIRE(counter.values.size() == g_kCounterWidth);
    CHECK(counter.values.front() == doctest::Approx(1.0));
    // Given the noisy provider's token, AImu's sensor is destroyed, and the noisy provider creates a new one.
    author(stage, "/Render/AImu", "isaac:sensor:provider", tokenValue("noisy"), ordinal + 1);
    stage.seal(ordinal + 1);
    auto moved = participant.executeNative(activation(ordinal + 1, ordinal + 2, 2 * g_kDtNs, g_kDtNs));
    REQUIRE_MESSAGE(moved.hasValue(), moved.getError().message);
    stage.seal(ordinal + 2);
    checkSpecificForce(stage.frame("/Render/AImu", "SpecificForce", ordinal + 2), true);
    CHECK(participant.close().hasValue());
    REQUIRE(worlds->size() == 3);
    CHECK(released(*worlds));
}

namespace
{

/** The number of providers that the leaking participant's destroy function destroyed. */
int g_faultyDestroyed = 0;

} // namespace

TEST_CASE("a participant that cannot release its ovsensors instance leaks its providers rather than destroying them")
{
    Stage stage;
    const uint64_t floor = stage.initialFloor;
    auto world = std::make_shared<MockSimulationData>();
    for (const auto& imu : g_kImus)
    {
        world->addBody(imu, bodyState(0));
        world->setAppliedSchemas(imu, { sensor::g_kImuSchema });
    }
    auto physics = sensor::makePhysicsProvider(world, "test.leaked", imuAndJointStateModels());
    REQUIRE(physics.hasValue());
    const SensorParticipant::Provider inner = *physics.getValue().release();
    SensorParticipant::Providers providers;
    // The first step stays unresolved, so no cleanup can release the instance.
    providers.emplace("physics", SensorParticipant::ProviderHandle(SensorParticipant::Provider{
                                     createFaultyProvider(inner.bundle, inner.destroy, { { 1, Fault::eFetchStall } }),
                                     [](ovsensors_provider_t bundle)
                                     {
                                         ++g_faultyDestroyed;
                                         destroyFaultyProvider(bundle);
                                     } }));
    SensorParticipant::Options options;
    options.deadline = std::chrono::milliseconds(10);
    options.destructorWindow = std::chrono::milliseconds(0); // the destructor tries to clean up once
    auto participant =
        SensorParticipant::create(world, interfaces::RationalRate{ 60, 1 }, "leaked", std::move(providers), options)
            .getValue();
    start(*participant, stage);
    stage.seal(floor + 2);
    (void)participant->executeNative(activation(floor + 2, floor + 3, g_kDtNs, g_kDtNs)); // its step stalls
    CHECK_FALSE(participant->close().hasValue());
    g_faultyDestroyed = 0;
    participant.reset();
    // The leaked instance still runs the provider and reads the stage, so the destructor destroys neither the provider
    // nor the world state that holds the stage open.
    CHECK(g_faultyDestroyed == 0);
    CHECK_FALSE(isaacsim::usd::ovstage::closeStage(stage.id()));
}

TEST_CASE("a sensor created after activations with no sensor publishes at simulation time")
{
    // No product is routed until /Render/BImu names "second", so the first activations step no sensor. The sensor
    // created afterwards must still sample at the activation's time, not at the providers' time from before.
    Stage stage;
    auto worlds = std::make_shared<std::vector<std::weak_ptr<MockSimulationData>>>();
    auto participant =
        makeRoutedParticipant({ { "first", idealImu({ 0.0, 0.0, 0.0 }) }, { "second", idealImu() } }, worlds);
    start(*participant, stage);
    const uint64_t floor = stage.initialFloor;
    for (int64_t step = 1; step <= 3; ++step)
    {
        const uint64_t ordinal = floor + 2 * static_cast<uint64_t>(step);
        stage.seal(ordinal);
        auto idle = participant->executeNative(activation(ordinal, ordinal + 1, step * g_kDtNs, g_kDtNs));
        REQUIRE_MESSAGE(idle.hasValue(), idle.getError().message);
        CHECK_FALSE(idle.getValue());
        stage.seal(ordinal + 1);
    }
    const uint64_t ordinal = floor + 8;
    author(stage, g_kProductPaths[1], "isaac:sensor:provider", tokenValue("second"), ordinal);
    stage.seal(ordinal);
    auto served = participant->executeNative(activation(ordinal, ordinal + 1, 4 * g_kDtNs, g_kDtNs));
    REQUIRE_MESSAGE(served.hasValue(), served.getError().message);
    stage.seal(ordinal + 1);
    const auto frame = lastFrame(stage, g_kProductPaths[1], ordinal + 1);
    REQUIRE(frame);
    CHECK(frame->ok);
    CHECK(frame->time == 4 * g_kDtNs);
    CHECK(participant->close().hasValue());
    REQUIRE(worlds->size() == 2);
    CHECK(released(*worlds));
}

TEST_CASE("a reset that times out while no sensor exists finishes, and the products are served afterwards")
{
    // Both products start disabled, and the time-zero reset times out twice. The participant then has no sensor to
    // step that pending reset to its end, so it must finish it itself before it follows the products again.
    std::string scene = sceneWithProductAttribute("bool isaac:sensor:enabled = false", "AImu");
    const std::string b = "    def RenderProduct \"BImu\"\n    {\n";
    scene.insert(scene.find(b) + b.size(), "        bool isaac:sensor:enabled = false\n");
    Stage stage(scene.c_str());
    const uint64_t floor = stage.initialFloor;
    auto world = std::make_shared<MockSimulationData>();
    auto log = std::make_shared<std::vector<double>>();
    auto participant = makeParticipant({}, 10, world, { 60, 1 }, false, 0, g_kDeadline, {},
                                       { { 1, ResetFault::eTimeout }, { 2, ResetFault::eTimeout } }, log);
    start(*participant, stage);
    uint64_t ordinal = floor + 2;
    stage.seal(ordinal);
    auto origin = participant->executeNative(activation(ordinal, ordinal + 1, g_kDtNs, 0));
    REQUIRE_MESSAGE(origin.hasValue(), origin.getError().message);
    stage.seal(ordinal + 1);
    ordinal += 2;
    for (const std::string& product : g_kProductPaths)
    {
        author(stage, product, "isaac:sensor:enabled", boolValue(true), ordinal);
    }
    int written = 0;
    for (int step = 2; step <= 8; ++step)
    {
        stage.seal(ordinal);
        auto executed = participant->executeNative(activation(ordinal, ordinal + 1, step * g_kDtNs, g_kDtNs));
        REQUIRE_MESSAGE(executed.hasValue(), executed.getError().message);
        stage.seal(ordinal + 1);
        written += executed.getValue() ? 1 : 0;
        ordinal += 2;
    }
    CHECK(log->size() >= 3); // the pending reset was retried until it finished
    CHECK(written > 0);
    CHECK(participant->close().hasValue());
}

} // namespace participant
} // namespace sensors
} // namespace isaacsim
