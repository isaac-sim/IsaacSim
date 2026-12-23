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

#include "StageTableAccess.hpp"

#include <dlpack/dlpack.h>
#include <doctest/doctest.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Device.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/exceptions/details/CallScope.hpp>
#include <isaacsim/common/interfaces/AttributeTable.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/IParticipant.hpp>
#include <isaacsim/common/interfaces/IStage.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>
#include <isaacsim/common/interfaces/details/IRunBoundData.hpp>
#include <isaacsim/common/interfaces/details/SimulationRunning.hpp>
#include <isaacsim/common/ovstage/IOrdinalParticipant.hpp>
#include <isaacsim/context/local/LocalContext.hpp>
#include <isaacsim/context/local/details/SchemaFallbacks.hpp>
#include <isaacsim/context/usd/Backend.hpp>
#include <isaacsim/context/usd/UsdContext.hpp>
#include <isaacsim/physics/manager/EntityView.hpp>
#include <isaacsim/physics/manager/PhysicsManager.hpp>
#include <isaacsim/physics/manager/PhysicsParticipant.hpp>
#include <isaacsim/physics/registration/EngineExecution.hpp>
#include <isaacsim/physics/registration/IEntityView.hpp>
#include <isaacsim/physics/registration/Physics.hpp>
#include <isaacsim/physics/registration/TensorRegistry.hpp>
#include <isaacsim/physics/registration/TensorSpecification.hpp>
#include <isaacsim/physics/registration/simulator/Simulator.hpp>
#include <isaacsim/simulation/Simulation.hpp>
#include <isaacsim/usd/openusd/Schemas.hpp>
#include <isaacsim/usd/ovstage/ActivationScope.hpp>
#include <isaacsim/usd/ovstage/BlockingWait.hpp>
#include <isaacsim/usd/ovstage/RunAccess.hpp>
#include <isaacsim/usd/ovstage/RunCommands.hpp>
#include <isaacsim/usd/ovstage/Usd.hpp>
#include <isaacsim/usd/ovstage/WorldState.hpp>
#include <ovstage/ovstage.h>
#include <ovx/path_dictionary/path_dictionary.h>

#include <IsaacSimTest.hpp>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <future>
#include <map>
#include <memory>
#include <optional>
#include <ostream> // IWYU pragma: keep
#include <random>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <tuple>
#include <type_traits>
#include <unordered_set>
#include <utility>
#include <variant>
#include <vector>

using namespace isaacsim::context::local;

namespace
{

namespace array = isaacsim::common::array;
namespace usd = isaacsim::context::usd;
namespace manager = isaacsim::physics::manager;
namespace registration = isaacsim::physics::registration;

using interfaces::Paths;
using interfaces::StatusCode;
using interfaces::Values;

const std::string g_kEngine = "simulation-context-test";
const Paths g_kWorld = std::vector<std::string>{ "/World" };
const Paths g_kLight = std::vector<std::string>{ "/World/Light" };

std::vector<float> g_writtenTransforms;

/** @brief Runs inside the mock engine's read of "hooked", which no catalog lists, if set. */
std::function<void()> g_onHookedRead;

/**
 * @brief The buffer the mock engine reads "hooked" into, if set: it returns this one array for every read, as an engine
 * returns the buffer it reuses for each read, and changes it in place.
 */
std::optional<array::Array> g_hookedBuffer;

/** @brief How many times the mock engine read "hooked". */
std::atomic<int> g_hookedReads{ 0 };

/** @brief Runs inside the mock engine's write of "transforms", which a batch makes while it excludes other calls, if
 * set. */
std::function<void()> g_onTransformsWrite;

/** @brief Runs inside the mock engine's failing write of "velocities", if set. */
std::function<void()> g_onVelocitiesWrite;

/** @brief Whether the mock engine's views identify one row fewer than their entities by prim path (UnmappedRows). */
bool g_unmappedRows = false;

/** @brief The stage the mock engine reports attached; 0 for none. */
std::atomic<int64_t> g_attachedStage{ 0 };

registration::TensorSpecification makeSpecification(int64_t count)
{
    registration::TensorSpecification specification;
    specification.dtype = array::Dtype::Float32();
    specification.shapeHint = { count, 3 };
    specification.supports = true;
    return specification;
}

array::Array makeRows(int64_t count, float value)
{
    return array::Array(std::vector<float>(static_cast<size_t>(count * 3), value))
        .reshape(array::Shape(std::vector<int64_t>{ count, 3 }));
}

/**
 * @brief Mock "rigid-body" view: readable and writable "transforms", read-only "speeds" and a failing "broken" read.
 */
class MockBodyView : public manager::EntityView
{
public:
    explicit MockBodyView(std::vector<std::string> paths) : EntityView(std::move(paths))
    {
        const int64_t count = static_cast<int64_t>(getPrimPathPatterns().size());
        setEntityCount(count);
        registerImplementation(
            "transforms",
            manager::GetImplementationFunction([count](const auto&, const auto&) { return makeRows(count, 1.f); }),
            makeSpecification(count));
        registerImplementation("transforms",
                               manager::SetImplementationFunction(
                                   [](const array::Array& data, const auto&)
                                   {
                                       g_writtenTransforms = data.flatten().get<std::vector<float>>();
                                       if (g_onTransformsWrite)
                                       {
                                           std::exchange(g_onTransformsWrite, nullptr)();
                                       }
                                   }),
                               makeSpecification(count));
        registerImplementation(
            "speeds",
            manager::GetImplementationFunction([count](const auto&, const auto&) { return makeRows(count, 2.f); }),
            makeSpecification(count));
        auto velocitySpecification = makeSpecification(count);
        velocitySpecification.shapeHint = { count, 6 };
        registerImplementation("velocities",
                               manager::GetImplementationFunction([](const auto&, const auto&) -> array::Array
                                                                  { throw std::runtime_error("velocity read failed"); }),
                               velocitySpecification);
        registerImplementation("velocities",
                               manager::SetImplementationFunction(
                                   [](const auto&, const auto&)
                                   {
                                       if (g_onVelocitiesWrite)
                                       {
                                           std::exchange(g_onVelocitiesWrite, nullptr)();
                                       }
                                       throw std::runtime_error("velocity write failed");
                                   }),
                               velocitySpecification);
        registerImplementation("broken",
                               manager::GetImplementationFunction([](const auto&, const auto&) -> array::Array
                                                                  { throw std::runtime_error("engine failure"); }),
                               makeSpecification(count));
        registerImplementation("hooked",
                               manager::GetImplementationFunction(
                                   [count](const auto&, const auto&)
                                   {
                                       ++g_hookedReads;
                                       if (g_onHookedRead)
                                       {
                                           std::exchange(g_onHookedRead, nullptr)();
                                       }
                                       return g_hookedBuffer ? *g_hookedBuffer : makeRows(count, 1.f);
                                   }),
                               makeSpecification(count));
    }

    std::vector<std::string> getResolvedPrimPaths() const override
    {
        auto paths = EntityView::getResolvedPrimPaths();
        if (g_unmappedRows && !paths.empty())
        {
            paths.pop_back();
        }
        return paths;
    }
};

/** @brief Makes the mock engine's views unable to identify their rows by prim path for the duration of a scope. */
struct UnmappedRows
{
    UnmappedRows()
    {
        g_unmappedRows = true;
    }

    ~UnmappedRows()
    {
        g_unmappedRows = false;
    }

    UnmappedRows(const UnmappedRows&) = delete;
    UnmappedRows& operator=(const UnmappedRows&) = delete;
};

/** @brief Execution of the mock engine, which attaches to any stage and never steps. */
class MockExecution final : public registration::EngineExecution
{
public:
    interfaces::Result<void> initialize(const isaacsim::common::ovstage::NativeInitialization& /*init*/) override
    {
        return {};
    }

    interfaces::Result<bool> execute(const isaacsim::common::ovstage::NativeActivation& /*activation*/) override
    {
        return false;
    }

    interfaces::Result<void> close() override
    {
        return {};
    }
};

/**
 * @brief Registers the mock engine as the active engine, with its entity factory, for the duration of a test.
 */
struct MockEngine
{
    MockEngine()
    {
        g_writtenTransforms.clear();
        registration::SimulationBackend simulation;
        simulation.simulationFunctions.initialize = [](void*, const char*) { return true; };
        simulation.simulationFunctions.close = [] { return true; };
        simulation.simulationFunctions.hasAttachedStage = [] { return false; };
        simulation.simulationFunctions.getAttachedStage = []() -> int64_t { return g_attachedStage; };
        // A physics participant of the engine attaches to a stage only to record it (AttachedPhysics).
        simulation.executionFactory = []() -> interfaces::Result<std::shared_ptr<registration::EngineExecution>>
        { return std::shared_ptr<registration::EngineExecution>(std::make_shared<MockExecution>()); };
        simulationId = registration::registerSimulation(simulation, g_kEngine);
        REQUIRE_UNARY(manager::PhysicsManager::getInstance().switchPhysicsEngine(g_kEngine));
        // The catalog lists the view's names, so they are engine data while a run is in progress.
        registration::TensorRegistry::getInstance().registerEntity(
            g_kEngine, "rigid-body",
            [](const std::vector<std::string>& paths, const std::optional<registration::EntityOptions>&)
            { return std::make_shared<MockBodyView>(paths); },
            std::unordered_set<std::string>{ "transforms", "speeds", "velocities", "broken" });
        registerResolver();
    }

    /** @brief Registers the engine's entity-type resolver: every selection but one of "/NoPhysics" is a rigid body. */
    static void registerResolver()
    {
        registration::TensorRegistry::getInstance().registerEntityTypeResolver(
            g_kEngine,
            [](const std::vector<std::string>& paths)
            {
                return std::find(paths.begin(), paths.end(), "/NoPhysics") == paths.end() ?
                           std::vector<std::string>{ "rigid-body" } :
                           std::vector<std::string>{};
            });
    }

    ~MockEngine()
    {
        g_attachedStage = 0;
        g_hookedBuffer.reset();
        registration::TensorRegistry::getInstance().unregisterEntityTypeResolver(g_kEngine);
        registration::TensorRegistry::getInstance().unregisterEntity(g_kEngine, "rigid-body");
        registration::unregisterSimulation(simulationId);
    }

    registration::SimulationId simulationId;
};

/**
 * @brief Registers, for the duration of a test, an entity factory of the mock engine without a catalog, which may
 * expose any name, as the only entity type of every selection: physics then serves "hooked" while the published state
 * classifies it as a stage attribute.
 */
struct Uncataloged
{
    Uncataloged()
    {
        auto& registry = registration::TensorRegistry::getInstance();
        registry.registerEntity(
            g_kEngine, "custom",
            [](const std::vector<std::string>& paths, const std::optional<registration::EntityOptions>&)
            { return std::make_shared<MockBodyView>(paths); });
        registry.unregisterEntityTypeResolver(g_kEngine);
        registry.registerEntityTypeResolver(
            g_kEngine, [](const std::vector<std::string>&) { return std::vector<std::string>{ "custom" }; });
    }

    ~Uncataloged()
    {
        auto& registry = registration::TensorRegistry::getInstance();
        registry.unregisterEntityTypeResolver(g_kEngine);
        registry.unregisterEntity(g_kEngine, "custom");
        MockEngine::registerResolver();
    }

    Uncataloged(const Uncataloged&) = delete;
    Uncataloged& operator=(const Uncataloged&) = delete;
};

template <class Value>
StatusCode getStatusCode(const interfaces::Result<Value>& result)
{
    REQUIRE_FALSE(result.hasValue());
    return result.getError().code;
}

std::vector<std::string> readStrings(const interfaces::IData& context, const Paths& paths, const std::string& attribute)
{
    auto values = context.read(paths, attribute);
    REQUIRE_UNARY(values.hasValue());
    return std::get<Values::StringList>(values.getValue().getStorage());
}

/**
 * @brief Makes a context with an authored "/World" Xform and, if requested, finalizes it.
 */
std::shared_ptr<LocalContext> makeAuthoredContext(bool finalized)
{
    auto context = makeLocalContext();
    REQUIRE_UNARY(context->create().hasValue());
    REQUIRE_UNARY(context->definePrim(g_kWorld, "Xform").hasValue());
    if (finalized)
    {
        REQUIRE_UNARY(context->finalize().hasValue());
    }
    return context;
}

/**
 * @brief Makes a stage of @p backend with a "/World" Xform, owned by the returned UsdContext.
 */
std::shared_ptr<usd::UsdContext> makeOwnedStage(usd::Backend backend)
{
    auto owner = usd::makeUsdContext(backend);
    REQUIRE_UNARY(owner->create().hasValue());
    REQUIRE_UNARY(owner->definePrim(g_kWorld, "Xform").hasValue());
    return owner;
}

/**
 * @brief Makes a local context that borrows the stage of @p owner.
 */
std::shared_ptr<LocalContext> borrow(const usd::UsdContext& owner)
{
    auto context = makeLocalContext(owner.getStageId(), owner.getBackend());
    REQUIRE_UNARY(context.hasValue());
    return context.getValue();
}

/** @brief The numbers of a read, flattened. */
std::vector<double> numbersOf(const interfaces::Result<Values>& values)
{
    REQUIRE_MESSAGE(values.hasValue(), (values ? std::string() : values.getError().message));
    return std::get<array::Array>(values.getValue().getStorage())
        .toDtype(array::Dtype::Float64())
        .flatten()
        .get<std::vector<double>>();
}

/**
 * @brief One attribute of what a simulation published to a stage, read from World State as stored, under the lease of
 * the stage's run access, so a context's planning, derivation or fallback plays no part.
 */
interfaces::Result<Values> readStored(int64_t stageId, const interfaces::Query& paths, std::string_view attribute)
{
    const auto access = isaacsim::usd::ovstage::lookupRunAccess(stageId).access;
    REQUIRE(access != nullptr);
    const auto lease = access->acquire();
    REQUIRE_MESSAGE(lease.hasValue(), (lease ? std::string() : lease.getError().message));
    return isaacsim::usd::ovstage::readPublished(stageId, paths, attribute, std::nullopt);
}

/** @brief The shape of a numeric read. */
std::vector<int64_t> shapeOf(const interfaces::Result<Values>& values)
{
    REQUIRE_MESSAGE(values.hasValue(), (values ? std::string() : values.getError().message));
    return std::get<array::Array>(values.getValue().getStorage()).shape().shape();
}

/** @brief The status code of a failed call. */
template <class Value>
StatusCode codeOf(const interfaces::Result<Value>& result)
{
    REQUIRE_FALSE(result.hasValue());
    return result.getError().code;
}

/**
 * @brief Run access that counts the leases and counted calls a context takes, and the ones a thread takes while it
 * already holds one, reports a run in progress as told, and records the input it takes.
 */
struct CountingRunAccess final : isaacsim::usd::ovstage::IRunAccess,
                                 interfaces::details::IRunBoundData,
                                 std::enable_shared_from_this<CountingRunAccess>
{
    /** @brief This access, until retired is set, as a simulation's is until its close() begins. */
    std::shared_ptr<const void> servedRun() const override
    {
        return retired ? nullptr : std::shared_ptr<const isaacsim::usd::ovstage::IRunAccess>(shared_from_this());
    }

    /** @brief No stage: contexts do not ask a run access for one. */
    int64_t servedStageId() const override
    {
        return -1;
    }

    interfaces::Result<void> writeInput(const interfaces::Query& /*paths*/,
                                        std::string_view attribute,
                                        const Values& values,
                                        std::optional<interfaces::Timestamp> time) override
    {
        ++inputs;
        writes.emplace_back(attribute);
        writeTimes.push_back(time);
        inputValues.push_back(values);
        if (onInput)
        {
            onInput();
        }
        return {};
    }

    interfaces::Result<void> writeInputBatch(const std::vector<interfaces::AttributeWrite>& batch,
                                             std::optional<interfaces::Timestamp> time) override
    {
        if (batchRefusal)
        {
            if (batchRefusalRepeats == 0)
            {
                return interfaces::Unexpected(*std::exchange(batchRefusal, std::nullopt));
            }
            --batchRefusalRepeats;
            return interfaces::Unexpected(*batchRefusal);
        }
        ++batches;
        for (const auto& column : batch)
        {
            writes.push_back(column.attribute);
            writeTimes.push_back(time);
            typeNames.push_back(column.values.getTypeName());
            columns.push_back(column);
        }
        return {};
    }

    /** @brief The run's journal, once a test sets it, as a simulation serves it from its first start. */
    std::shared_ptr<isaacsim::usd::ovstage::details::RunCommands> runCommands() const override
    {
        return journal;
    }

    std::shared_ptr<isaacsim::usd::ovstage::details::RunCommands> journal;

    interfaces::Result<isaacsim::usd::ovstage::RunLease> acquire() override
    {
        ++leases;
        if (acquireRefusal)
        {
            if (onRefusal)
            {
                onRefusal();
            }
            return interfaces::Unexpected(*acquireRefusal);
        }
        if (onGrant)
        {
            onGrant();
        }
        return hold();
    }

    interfaces::Result<isaacsim::usd::ovstage::RunLease> enterActivation() override
    {
        ++counted;
        if (refusesCounting)
        {
            return interfaces::Unexpected(
                interfaces::Status{ StatusCode::ePreconditionFailed, "The simulation is closing", {} });
        }
        if (onGrant)
        {
            onGrant();
        }
        return hold();
    }

    /** @brief A lease that tracks this thread's outstanding leases. */
    isaacsim::usd::ovstage::RunLease hold()
    {
        nested += s_outstanding > 0 ? 1 : 0;
        ++s_outstanding;
        return isaacsim::usd::ovstage::RunLease(
            std::shared_ptr<void>(nullptr, [](void* /*held*/) { --s_outstanding; }), running);
    }

    /** @brief Whether leases report a run in progress. */
    bool running = false;
    size_t leases = 0;
    size_t counted = 0;
    size_t inputs = 0;
    size_t batches = 0;
    /** @brief Attributes taken as input, one per write or batch column, with their times and type names. */
    std::vector<std::string> writes;
    std::vector<std::optional<interfaces::Timestamp>> writeTimes;
    std::vector<std::optional<std::string>> typeNames;
    /** @brief The batch columns taken as input. */
    std::vector<interfaces::AttributeWrite> columns;
    /** @brief The values of each single write taken as input. */
    std::vector<Values> inputValues;
    /** @brief Refuses the next batch with this status, before anything is queued. */
    std::optional<interfaces::Status> batchRefusal;
    /** @brief How many more batches after the next one batchRefusal refuses. */
    size_t batchRefusalRepeats = 0;
    /** @brief Runs inside each writeInput(), on the thread of the context call that hands it the write. */
    std::function<void()> onInput;
    /** @brief Leases or counted calls taken while the same thread held another. */
    size_t nested = 0;
    bool refusesCounting = false;
    /** @brief Whether servedRun() reports the run retired. */
    std::atomic<bool> retired{ false };
    std::optional<interfaces::Status> acquireRefusal;
    std::function<void()> onRefusal;
    /** @brief Runs inside each acquire() and enterActivation() that grants its lease, before it returns. */
    std::function<void()> onGrant;
    static thread_local size_t s_outstanding;
};

thread_local size_t CountingRunAccess::s_outstanding = 0;

/** @brief A finalized context whose OVStage stage has a simulation registered, as a run access that counts calls. */
struct SimulatedContext
{
    explicit SimulatedContext(
        isaacsim::usd::ovstage::RunPublication publication = isaacsim::usd::ovstage::RunPublication::eStage)
        : context(makeLocalContext())
    {
        REQUIRE_UNARY(context->create().hasValue());
        REQUIRE_UNARY(context->definePrim(g_kWorld, "Xform").hasValue());
        // OVStage keeps no value of an unauthored dome light's guide radius, so a read of it looks up the schema
        // fallback through the context.
        REQUIRE_UNARY(context->definePrim(g_kLight, "DomeLight").hasValue());
        REQUIRE_UNARY(context->finalize().hasValue());
        auto created = isaacsim::usd::ovstage::WorldState::create(context->getStageId());
        REQUIRE(created);
        state = std::move(created.getValue());
        auto registered = isaacsim::usd::ovstage::registerRunAccess(*state, access, &owner, publication);
        REQUIRE(registered);
        registration = std::move(registered.getValue());
    }

    ~SimulatedContext()
    {
        registration.reset();
        state.reset();
    }

    SimulatedContext(const SimulatedContext&) = delete;
    SimulatedContext& operator=(const SimulatedContext&) = delete;

    /** @brief Write values at the ordinal after the floor and seal them, as the simulation publishes; returns it. */
    uint64_t publish(const Paths& paths, std::string_view attribute, const Values& values)
    {
        const auto ordinal = state->getWriteFloor().getValue() + 1;
        REQUIRE(state->write(paths, attribute, values, ordinal));
        REQUIRE(state->advanceWriteFloor(ordinal, isaacsim::usd::ovstage::SealedWrites::eWorldStateOnly));
        return ordinal;
    }

    /** @brief Record a mapping of one position per nanosecond, with time zero at @p timeZero. */
    void recordMapping(uint64_t timeZero)
    {
        REQUIRE(registration.recordTimeMapping(std::make_shared<const std::vector<isaacsim::usd::ovstage::RunTimeSegment>>(
            1, isaacsim::usd::ovstage::RunTimeSegment{ 0, static_cast<int64_t>(timeZero), 1 })));
    }

    /** @brief Stands for the simulation that marks its activations. */
    const int owner = 0;
    std::shared_ptr<LocalContext> context;
    std::shared_ptr<CountingRunAccess> access = std::make_shared<CountingRunAccess>();
    std::unique_ptr<isaacsim::usd::ovstage::WorldState> state;
    isaacsim::usd::ovstage::RunAccessRegistration registration;
};

/** @brief Whether a failure is a refusal because a simulation runs: PRECONDITION_FAILED with the detail set. */
bool isRunningRefusal(const interfaces::Status& status)
{
    const auto detail = status.details.find(std::string(interfaces::details::g_kSimulationRunningDetail));
    return status.code == StatusCode::ePreconditionFailed && detail != status.details.end() &&
           detail->second == interfaces::DetailValue(true);
}

/** @brief Whether a call was refused because a simulation runs. */
template <class Value>
bool refusedRunning(const interfaces::Result<Value>& result)
{
    return !result && isRunningRefusal(result.getError());
}

/** @brief Whether a failure allows reading or writing the columns of a batch separately. */
bool allowsScalarFallback(const interfaces::Status& status)
{
    return status.details.count("scalar_fallback") != 0;
}

/** @brief A finalized context with a "/World" rigid-body Xform whose "weight" is 8. */
std::shared_ptr<LocalContext> makeWeightedContext()
{
    auto context = makeAuthoredContext(false);
    // A simulated body, on which the mock engine's unscoped names are engine data.
    REQUIRE_UNARY(context->applyApi(g_kWorld, "PhysicsRigidBodyAPI").hasValue());
    REQUIRE_UNARY(context->createPrimAttribute(g_kWorld, "weight", "double").hasValue());
    REQUIRE_UNARY(context->write(g_kWorld, "weight", Values(array::Array(std::vector<double>{ 8.0 }))).hasValue());
    REQUIRE_UNARY(context->finalize().hasValue());
    return context;
}

/**
 * @brief A finalized context, by default makeWeightedContext(), and a simulation over its stage that publishes through
 * World State, whose run access reports a run in progress as told.
 */
struct RunningContext
{
    RunningContext() : RunningContext(makeWeightedContext())
    {
    }

    explicit RunningContext(std::shared_ptr<LocalContext> finalized) : context(std::move(finalized))
    {
        isaacsim::usd::ovstage::definePrim(context->getStageId(), s_kRouteMarkerPrim, "Xform");
        auto created = isaacsim::usd::ovstage::WorldState::create(context->getStageId());
        REQUIRE_UNARY(created.hasValue());
        state = std::move(created.getValue());
        auto registered = isaacsim::usd::ovstage::registerRunAccess(*state, access, &owner);
        REQUIRE_UNARY(registered.hasValue());
        registration = std::move(registered.getValue());
        // One position per nanosecond after what finalize published, which reads as published before time zero; the
        // latest published state is that of time s_kPublishedTime.
        timeZeroOrdinal = state->getWriteFloor().getValue() + 1;
        REQUIRE_UNARY(registration
                          .recordTimeMapping(std::make_shared<const std::vector<isaacsim::usd::ovstage::RunTimeSegment>>(
                              1, isaacsim::usd::ovstage::RunTimeSegment{ 0, static_cast<int64_t>(timeZeroOrdinal), 1 }))
                          .hasValue());
        // The run publishes a string array, which reads as an array only through the world state that wrote it, so a
        // read of it tells the published route from the stage's (readsPublished()).
        publish(Paths{ s_kRouteMarkerPrim }, s_kRouteMarker, Values(Values::NestedStringList{ { "published", "run" } }),
                s_kPublishedTime);
    }

    ~RunningContext()
    {
        registration.reset();
        state.reset();
    }

    RunningContext(const RunningContext&) = delete;
    RunningContext& operator=(const RunningContext&) = delete;

    /**
     * @brief Whether a context read serves the published state rather than the stage: only the published route reads
     * the run's string array as an array.
     */
    bool readsPublished(std::optional<interfaces::Timestamp> time = std::nullopt) const
    {
        const auto marker = context->read(std::string(s_kRouteMarkerPrim), s_kRouteMarker, time);
        REQUIRE_MESSAGE(marker.hasValue(), (marker ? std::string() : marker.getError().message));
        return std::holds_alternative<Values::NestedStringList>(marker.getValue().getStorage());
    }

    /** @brief Publish values of an attribute of some prims at a later time than the latest published state. */
    void publish(const interfaces::Paths& paths, std::string_view attribute, const Values& values, interfaces::Timestamp time)
    {
        const auto ordinal = timeZeroOrdinal + static_cast<uint64_t>(time);
        REQUIRE_UNARY(state->write(paths, attribute, values, ordinal).hasValue());
        REQUIRE_UNARY(state->advanceWriteFloor(ordinal, isaacsim::usd::ovstage::SealedWrites::eWorldStateOnly).hasValue());
    }

    double weight() const
    {
        auto values = context->read(g_kWorld, "weight");
        REQUIRE_MESSAGE(values.hasValue(), (values ? std::string() : values.getError().message));
        return std::get<array::Array>(values.getValue().getStorage()).flatten().get<std::vector<double>>().front();
    }

    /** @brief Time of the latest published state, once constructed. */
    static constexpr interfaces::Timestamp s_kPublishedTime = 42;
    /** @brief Prim and attribute that readsPublished() reads. */
    static constexpr const char* s_kRouteMarkerPrim = "/RouteMarker";
    static constexpr const char* s_kRouteMarker = "routeMarker";

    std::shared_ptr<LocalContext> context;
    std::shared_ptr<CountingRunAccess> access = std::make_shared<CountingRunAccess>();
    std::unique_ptr<isaacsim::usd::ovstage::WorldState> state;
    isaacsim::usd::ovstage::RunAccessRegistration registration;
    uint64_t timeZeroOrdinal = 0;
    int owner = 0;
};

} // namespace

TEST_SUITE("LocalContext")
{
    TEST_CASE("IContext is the first base class, as the Python binding requires")
    {
        // Python binds the context with IContext as its base and converts to it without a pointer adjustment.
        const auto context = makeLocalContext();
        const void* object = context.get();
        CHECK_UNARY(static_cast<const void*>(static_cast<interfaces::IContext*>(context.get())) == object);
    }

    TEST_CASE("Authoring goes to the OpenUSD stage")
    {
        auto context = makeLocalContext();
        CHECK_EQ(context->getStageId(), -1);
        CHECK_EQ(context->getStagePointer(), nullptr);
        CHECK_EQ(getStatusCode(context->definePrim(g_kWorld, "Xform")), StatusCode::ePreconditionFailed);

        REQUIRE_UNARY(context->create().hasValue());
        CHECK_NE(context->getStageId(), -1);
        CHECK_NE(context->getStagePointer(), nullptr);
        REQUIRE_UNARY(context->definePrim(g_kWorld, "Xform").hasValue());
        CHECK_EQ(readStrings(*context, g_kWorld, "usd-prim-type"), std::vector<std::string>{ "Xform" });
        CHECK_EQ(getStatusCode(context->create()), StatusCode::ePreconditionFailed);
    }

    TEST_CASE("finalize fails without a stage and stays in the authoring phase")
    {
        auto context = makeLocalContext();
        CHECK_EQ(getStatusCode(context->finalize()), StatusCode::ePreconditionFailed);
        CHECK_EQ(context->getStageId(), -1);
        REQUIRE_UNARY(context->create().hasValue());
        CHECK_UNARY(context->definePrim(g_kWorld, "Xform").hasValue());
    }

    TEST_CASE("finalize refuses a stage outside the simulation stage convention and stays in the authoring phase")
    {
        for (const std::string header :
             { std::string("(upAxis = \"Y\")"), std::string("(metersPerUnit = 0.01)"),
               std::string("(upAxis = \"Z\"; metersPerUnit = 1; kilogramsPerUnit = 2)"), std::string() })
        {
            CAPTURE(header);
            auto context = makeLocalContext();
            REQUIRE_UNARY(context
                              ->create(interfaces::SerializedUsd{
                                  "#usda 1.0\n" + header + "\ndef Xform \"World\"\n{\n}\n", std::nullopt })
                              .hasValue());
            const int64_t authoringStage = context->getStageId();
            const auto finalized = context->finalize();
            REQUIRE_UNARY_FALSE(finalized.hasValue());
            CHECK_EQ(finalized.getError().code, StatusCode::eInvalidArgument);
            CHECK_EQ(finalized.getError().message.rfind("Cannot finalize the authored stage. The stage is not a simulation "
                                                        "stage: ",
                                                        0),
                     0U);
            CHECK_NE(finalized.getError().message.find("simulation stages require upAxis = \"Z\", metersPerUnit = 1, "
                                                       "kilogramsPerUnit = 1"),
                     std::string::npos);
            CHECK_UNARY_FALSE(context->isSimulating());
            CHECK_EQ(context->getStageId(), authoringStage);
            CHECK_UNARY(context->definePrim(std::vector<std::string>{ "/World/Authored" }, "Xform").hasValue());

            // The corrected stage finalizes.
            REQUIRE_UNARY(context->setParameter("stage", "up-axis", std::string("Z")).hasValue());
            REQUIRE_UNARY(context->setParameter("stage", "meters-per-unit", 1.0).hasValue());
            REQUIRE_UNARY(context->setParameter("stage", "kilograms-per-unit", 1.0).hasValue());
            REQUIRE_UNARY(context->finalize().hasValue());
            CHECK_UNARY(context->isSimulating());
            CHECK_EQ(readStrings(*context, std::vector<std::string>{ "/World/Authored" }, "usd-prim-type"),
                     std::vector<std::string>{ "Xform" });
        }
    }

    TEST_CASE("A borrowed OVStage stage outside the simulation stage convention is refused")
    {
        const int64_t stageId = isaacsim::usd::ovstage::importStageFromString("#usda 1.0\n(upAxis = \"Y\")\n");
        REQUIRE_NE(stageId, -1);
        const auto borrowed = makeLocalContext(stageId, usd::Backend::eOvStage);
        REQUIRE_UNARY_FALSE(borrowed.hasValue());
        CHECK_EQ(borrowed.getError().code, StatusCode::eInvalidArgument);
        CHECK_UNARY(isaacsim::usd::ovstage::closeStage(stageId));
    }

    TEST_CASE("finalize moves the authored stage to OVStage once")
    {
        auto context = makeAuthoredContext(false);
        const void* openUsdStage = context->getStagePointer();

        REQUIRE_UNARY(context->finalize().hasValue());
        CHECK_NE(context->getStageId(), -1);
        CHECK_NE(context->getStagePointer(), nullptr);
        CHECK_NE(context->getStagePointer(), openUsdStage);
        const int64_t ovStageId = context->getStageId();

        // Prim types and schemas come from the OVStage stage, not from physics
        CHECK_EQ(readStrings(*context, g_kWorld, "usd-prim-type"), std::vector<std::string>{ "Xform" });
        auto xformable = context->isA(g_kWorld, "Xformable");
        REQUIRE_UNARY(xformable.hasValue());
        CHECK_EQ(xformable.getValue(), std::vector<bool>{ true });
        auto mesh = context->isA(g_kWorld, "Mesh");
        REQUIRE_UNARY(mesh.hasValue());
        CHECK_EQ(mesh.getValue(), std::vector<bool>{ false });

        // A second call has no effect
        REQUIRE_UNARY(context->finalize().hasValue());
        CHECK_EQ(context->getStageId(), ovStageId);
    }

    TEST_CASE("After finalize, calls fall back to OVStage when physics does not handle them")
    {
        MockEngine engine;
        auto context = makeAuthoredContext(true);
        // Physics does not know USD attributes (NOT_FOUND) nor stage operations (NOT_SUPPORTED)
        auto children = context->read(std::vector<std::string>{ "/" }, "usd-children");
        REQUIRE_UNARY(children.hasValue());
        const auto& rows = std::get<Values::NestedStringList>(children.getValue().getStorage());
        REQUIRE_EQ(rows.size(), 1);
        CHECK_NE(std::find(rows[0].begin(), rows[0].end(), "/World"), rows[0].end());
        REQUIRE_UNARY(context->definePrim(std::vector<std::string>{ "/World/Cube" }, "Cube").hasValue());
        CHECK_EQ(readStrings(*context, std::vector<std::string>{ "/World/Cube" }, "usd-prim-type"),
                 std::vector<std::string>{ "Cube" });
        // Writes and attribute creation fall back too
        REQUIRE_UNARY(context->createPrimAttribute(g_kWorld, "mass", "double").hasValue());
        REQUIRE_UNARY(context->write(g_kWorld, "mass", Values(array::Array(std::vector<double>{ 2.5 }))).hasValue());
        auto mass = context->read(g_kWorld, "mass");
        REQUIRE_UNARY(mass.hasValue());
        CHECK_EQ(std::get<array::Array>(mass.getValue().getStorage()).flatten().get<std::vector<double>>(),
                 std::vector<double>{ 2.5 });

        // When both fail and physics only did not handle the call, the OVStage error is returned
        CHECK_EQ(getStatusCode(context->create()), StatusCode::ePreconditionFailed);
        CHECK_EQ(getStatusCode(context->read(g_kWorld, "missing")), StatusCode::eInvalidArgument);
        std::string text;
        CHECK_EQ(getStatusCode(context->save(std::ref(text))), StatusCode::eNotSupported);
    }

    TEST_CASE("After finalize, physics handles its attributes first")
    {
        MockEngine engine;
        auto context = makeAuthoredContext(true);

        auto transforms = context->read(g_kWorld, "transforms");
        REQUIRE_UNARY(transforms.hasValue());
        const auto* numeric = std::get_if<array::Array>(&transforms.getValue().getStorage());
        REQUIRE(numeric != nullptr);
        CHECK_EQ(numeric->flatten().get<std::vector<float>>(), std::vector<float>{ 1.f, 1.f, 1.f });

        REQUIRE_UNARY(context->write(g_kWorld, "transforms", Values(makeRows(1, 4.f))).hasValue());
        CHECK_EQ(g_writtenTransforms, std::vector<float>{ 4.f, 4.f, 4.f });

        // Real physics failures are kept when the OVStage fallback fails too
        CHECK_EQ(getStatusCode(context->read(g_kWorld, "broken")), StatusCode::eInternalError);
        CHECK_EQ(
            getStatusCode(context->write(g_kWorld, "speeds", Values(makeRows(1, 0.f)))), StatusCode::eInvalidArgument);
    }

    TEST_CASE("Batches without a physics engine to serve them fail, except a table of stage attributes")
    {
        auto context = makeAuthoredContext(false);
        const interfaces::Query paths(g_kWorld);
        REQUIRE_UNARY(context->createPrimAttribute(g_kWorld, "weight", "double").hasValue());
        REQUIRE_UNARY(context->createPrimAttribute(g_kWorld, "height", "double").hasValue());
        REQUIRE_UNARY(context->write(g_kWorld, "weight", Values(array::Array(std::vector<double>{ 3.0 }))).hasValue());
        const interfaces::AttributeWrite write{ paths, "weight", Values(array::Array(std::vector<double>{ 2.0 })) };
        const interfaces::AttributeWrite height{ paths, "height", Values(array::Array(std::vector<double>{ 2.0 })) };
        const interfaces::Query none(std::vector<std::string>{});
        // An empty path list is physics' to accept or refuse.
        const auto check = [&](StatusCode code)
        {
            CHECK_EQ(getStatusCode(context->readAttributes(none, { "weight" })), code);
            CHECK_EQ(getStatusCode(context->readBatch(paths, { "weight" })), code);
            CHECK_EQ(getStatusCode(context->writeBatch({ write, height })), code);
        };
        // Authoring: only physics takes batches.
        check(StatusCode::eNotSupported);
        CHECK_EQ(getStatusCode(context->readAttributes(paths, { "weight" })), StatusCode::eNotSupported);
        REQUIRE_UNARY(context->finalize().hasValue());
        // Once simulating, a table of stage attributes is read from the stage, whatever engines are active.
        const auto checkTable = [&]
        {
            const auto table = context->readAttributes(paths, { "weight" });
            REQUIRE_MESSAGE(table.hasValue(), (table ? std::string() : table.getError().message));
            REQUIRE_EQ(table.getValue().columns.size(), 1);
            REQUIRE_UNARY(table.getValue().columns[0].rows[0].has_value());
            CHECK_EQ(
                table.getValue().columns[0].rows[0]->flatten().get<std::vector<double>>(), std::vector<double>{ 3.0 });
        };
        // No engine is active, then several are.
        check(StatusCode::ePreconditionFailed);
        checkTable();
        const auto first = registration::registerSimulation({}, "first-batch-engine");
        const auto second = registration::registerSimulation({}, "second-batch-engine");
        check(StatusCode::ePreconditionFailed);
        checkTable();
        registration::unregisterSimulation(second);
        registration::unregisterSimulation(first);
        // A batch of one write is that write, which the stage takes.
        REQUIRE_UNARY(context->writeBatch({ write }).hasValue());
        auto weight = context->read(g_kWorld, "weight");
        REQUIRE_UNARY(weight.hasValue());
        CHECK_EQ(std::get<array::Array>(weight.getValue().getStorage()).flatten().get<std::vector<double>>(),
                 std::vector<double>{ 2.0 });
    }

    TEST_CASE("A batch goes to physics only when physics serves every column, and keeps physics errors")
    {
        MockEngine engine;
        auto context = makeAuthoredContext(false);
        const interfaces::Query paths(g_kWorld);
        const Values stageValue(array::Array(std::vector<double>{ 8.0 }));
        REQUIRE_UNARY(context->createPrimAttribute(g_kWorld, "weight", "double").hasValue());
        REQUIRE_UNARY(context->createPrimAttribute(g_kWorld, "broken", "double").hasValue());
        REQUIRE_UNARY(context->write(g_kWorld, "weight", stageValue).hasValue());
        REQUIRE_UNARY(context->write(g_kWorld, "broken", stageValue).hasValue());
        REQUIRE_UNARY(context->definePrim({ "/NoPhysics" }, "Xform").hasValue());
        REQUIRE_UNARY(context->createPrimAttribute({ "/NoPhysics" }, "transforms", "float3").hasValue());
        REQUIRE_UNARY(context->write({ "/NoPhysics" }, "transforms", Values(makeRows(1, 7.f))).hasValue());
        REQUIRE_UNARY(context->finalize().hasValue());

        auto transforms = context->readBatch(paths, { "transforms" });
        REQUIRE_UNARY(transforms.hasValue());
        REQUIRE_EQ(transforms.getValue().size(), 1);
        CHECK_EQ(std::get<array::Array>(transforms.getValue()[0].getStorage()).flatten().get<std::vector<float>>(),
                 std::vector<float>{ 1.f, 1.f, 1.f });
        auto table = context->readAttributes(paths, { "transforms" });
        REQUIRE_UNARY(table.hasValue());
        REQUIRE_EQ(table.getValue().columns.size(), 1);
        REQUIRE_EQ(table.getValue().columns[0].rows.size(), 1);
        REQUIRE_UNARY(table.getValue().columns[0].rows[0].has_value());
        CHECK_EQ(table.getValue().columns[0].rows[0]->flatten().get<std::vector<float>>(),
                 std::vector<float>{ 1.f, 1.f, 1.f });
        // A filter selects no explicit paths, and physics does not serve the prim type. An empty path list is
        // physics' to accept or refuse, whatever its attribute.
        CHECK_EQ(getStatusCode(context->readBatch(interfaces::Query(), { "transforms" })), StatusCode::eNotSupported);
        CHECK_EQ(getStatusCode(context->readAttributes(paths, { "usd-prim-type" })), StatusCode::eNotSupported);
        const interfaces::Query none(std::vector<std::string>{});
        CHECK_EQ(getStatusCode(context->readBatch(none, { "transforms" })), StatusCode::eInvalidArgument);
        for (const char* attribute : { "transforms", "weight" })
        {
            CAPTURE(attribute);
            auto empty = context->readAttributes(none, { attribute });
            REQUIRE_UNARY(empty.hasValue());
            CHECK_UNARY(empty.getValue().paths.empty());
            REQUIRE_EQ(empty.getValue().columns.size(), 1);
            CHECK_EQ(empty.getValue().columns[0].attribute, attribute);
            CHECK_UNARY(empty.getValue().columns[0].rows.empty());
        }
        CHECK_EQ(getStatusCode(context->readAttributes(none, { "transforms" }, 0)), StatusCode::eNotSupported);
        // Physics refuses a write without paths before it writes any column, even one it serves.
        const interfaces::AttributeWrite servedWrite{ paths, "transforms", Values(makeRows(1, 5.f)) };
        const interfaces::AttributeWrite emptyWrite{ none, "weight", Values(array::Array(std::vector<double>{})) };
        // A batch of one write without paths is that write.
        const auto single = context->writeBatch({ emptyWrite });
        const auto direct = context->write(none, "weight", emptyWrite.values);
        REQUIRE_EQ(single.hasValue(), direct.hasValue());
        if (!single)
        {
            CHECK_EQ(single.getError().code, direct.getError().code);
            CHECK_EQ(single.getError().message, direct.getError().message);
        }
        CHECK_EQ(getStatusCode(context->writeBatch({ servedWrite, emptyWrite })), StatusCode::eInvalidArgument);
        CHECK_EQ(getStatusCode(context->writeBatch({ emptyWrite, servedWrite })), StatusCode::eInvalidArgument);
        CHECK_UNARY(g_writtenTransforms.empty());
        CHECK_EQ(getStatusCode(context->readBatch(paths, { "broken" })), StatusCode::eInternalError);
        CHECK_EQ(getStatusCode(context->readBatch(paths, { "broken" }, 0)), StatusCode::eNotSupported);
        CHECK_EQ(getStatusCode(context->readAttributes(paths, { "weight", "transforms" })), StatusCode::eNotSupported);
        const interfaces::Query mixedPaths({ "/World", "/NoPhysics" });
        CHECK_EQ(getStatusCode(context->readAttributes(mixedPaths, { "transforms" })), StatusCode::eNotSupported);
        CHECK_EQ(getStatusCode(context->writeBatch(
                     { { mixedPaths, "transforms", Values(makeRows(2, 3.f)) }, { paths, "weight", stageValue } })),
                 StatusCode::eNotSupported);

        const interfaces::AttributeWrite stageWrite{ paths, "weight", Values(array::Array(std::vector<double>{ 9.0 })) };
        const interfaces::AttributeWrite physicsWrite{ paths, "transforms", Values(makeRows(1, 4.f)) };
        // A batch of stage attributes alone is refused too: read or write them one at a time. A table of them is read
        // from the stage instead.
        CHECK_EQ(getStatusCode(context->readBatch(paths, { "weight" })), StatusCode::eNotSupported);
        const auto stageTable = context->readAttributes(paths, { "weight" });
        REQUIRE_MESSAGE(stageTable.hasValue(), (stageTable ? std::string() : stageTable.getError().message));
        REQUIRE_UNARY(stageTable.getValue().columns[0].rows[0].has_value());
        CHECK_EQ(
            stageTable.getValue().columns[0].rows[0]->flatten().get<std::vector<double>>(), std::vector<double>{ 8.0 });
        CHECK_EQ(getStatusCode(context->writeBatch({ stageWrite, physicsWrite })), StatusCode::eNotSupported);
        CHECK_EQ(getStatusCode(context->writeBatch({ physicsWrite, stageWrite })), StatusCode::eNotSupported);
        CHECK_EQ(getStatusCode(context->writeBatch({ physicsWrite }, 0)), StatusCode::eInvalidArgument);
        CHECK_UNARY(g_writtenTransforms.empty());
        auto weight = context->read(g_kWorld, "weight");
        REQUIRE_UNARY(weight.hasValue());
        CHECK_EQ(std::get<array::Array>(weight.getValue().getStorage()).flatten().get<std::vector<double>>(),
                 std::vector<double>{ 8.0 });
        REQUIRE_UNARY(context->writeBatch({ physicsWrite }).hasValue());
        CHECK_EQ(g_writtenTransforms, std::vector<float>{ 4.f, 4.f, 4.f });
        // A batch of one stage write is that write, which the stage takes.
        REQUIRE_UNARY(context->writeBatch({ stageWrite }).hasValue());
        weight = context->read(g_kWorld, "weight");
        REQUIRE_UNARY(weight.hasValue());
        CHECK_EQ(std::get<array::Array>(weight.getValue().getStorage()).flatten().get<std::vector<double>>(),
                 std::vector<double>{ 9.0 });
    }

    TEST_CASE("A live velocity failure cannot read or write the stage fallback")
    {
        auto context = makeAuthoredContext(false);
        const Values original(makeRows(1, 2.f));
        REQUIRE(context->createPrimAttribute(g_kWorld, "physics:velocity", "float3"));
        REQUIRE(context->write(g_kWorld, "physics:velocity", original));
        REQUIRE(context->finalize());
        {
            MockEngine engine;
            CHECK_EQ(getStatusCode(context->read(g_kWorld, "physics:velocity")), StatusCode::eInternalError);
            CHECK_EQ(getStatusCode(context->write(g_kWorld, "physics:velocity", Values(makeRows(1, 9.f)))),
                     StatusCode::eInternalError);
        }
        auto stored = context->read(g_kWorld, "physics:velocity");
        REQUIRE(stored);
        CHECK_EQ(std::get<array::Array>(stored.getValue().getStorage()).flatten().get<std::vector<float>>(),
                 std::vector<float>{ 2.f, 2.f, 2.f });
    }

    TEST_CASE("A context over a stage that the engine does not simulate uses its own stage")
    {
        MockEngine engine;
        auto owner = makeOwnedStage(usd::Backend::eOvStage);
        auto borrowed = borrow(*owner);
        auto finalized = makeAuthoredContext(true);
        const auto readFloats = [](const LocalContext& context)
        {
            auto values = context.read(g_kWorld, "transforms");
            REQUIRE_UNARY(values.hasValue());
            return std::get<array::Array>(values.getValue().getStorage()).flatten().get<std::vector<float>>();
        };
        // Each context serves the engine's "/World" body only while the engine simulates its stage.
        for (const auto& [simulated, other] : { std::pair(borrowed, finalized), std::pair(finalized, borrowed) })
        {
            CAPTURE(simulated == borrowed);
            g_attachedStage = simulated->getStageId();
            CHECK_EQ(readFloats(*simulated), std::vector<float>{ 1.f, 1.f, 1.f });
            g_writtenTransforms.clear();
            REQUIRE_UNARY(simulated->write(g_kWorld, "transforms", Values(makeRows(1, 4.f))).hasValue());
            CHECK_EQ(g_writtenTransforms, std::vector<float>{ 4.f, 4.f, 4.f });

            // The other stage's "/World" has no such attribute, and its physics failure names the engine's stage.
            g_writtenTransforms.clear();
            auto missing = other->read(g_kWorld, "transforms");
            REQUIRE_UNARY_FALSE(missing.hasValue());
            CHECK_UNARY(interfaces::details::isAbsent(missing.getError()));
            CHECK_NE(missing.getError().message.find("simulates stage"), std::string::npos);
            CHECK_EQ(getStatusCode(other->write(g_kWorld, "transforms", Values(makeRows(1, 5.f)))),
                     StatusCode::ePreconditionFailed);
            const auto refused = other->readBatch(interfaces::Query(g_kWorld), { "transforms" });
            REQUIRE_UNARY_FALSE(refused.hasValue());
            CHECK_EQ(refused.getError().code, StatusCode::ePreconditionFailed);
            CHECK_UNARY(interfaces::details::allowsScalarFallback(refused.getError()));
            CHECK_UNARY(g_writtenTransforms.empty());
        }

        // A stage attribute at the engine body's path is read and written on the stage.
        g_attachedStage = owner->getStageId();
        REQUIRE_UNARY(finalized->createPrimAttribute(g_kWorld, "transforms", "float3").hasValue());
        REQUIRE_UNARY(finalized->write(g_kWorld, "transforms", Values(makeRows(1, 5.f))).hasValue());
        CHECK_UNARY(g_writtenTransforms.empty());
        CHECK_EQ(readFloats(*finalized), std::vector<float>{ 5.f, 5.f, 5.f });
        CHECK_EQ(readFloats(*borrowed), std::vector<float>{ 1.f, 1.f, 1.f });

        // An engine that reports no stage, as a Newton participant does, serves every context.
        g_attachedStage = 0;
        CHECK_EQ(readFloats(*finalized), std::vector<float>{ 1.f, 1.f, 1.f });
        CHECK_EQ(readFloats(*borrowed), std::vector<float>{ 1.f, 1.f, 1.f });
    }

    TEST_CASE("Physics attributes need an active engine after finalize")
    {
        auto context = makeAuthoredContext(true);
        // A read stays absent, as the stage reports it, and names the physics failure
        auto transforms = context->read(g_kWorld, "transforms");
        REQUIRE_UNARY_FALSE(transforms.hasValue());
        CHECK_UNARY(interfaces::details::isAbsent(transforms.getError()));
        CHECK_NE(transforms.getError().message.find("No physics engine is active"), std::string::npos);
        CHECK_EQ(transforms.getError().details.count("physics_precondition"), 1);
        CHECK_EQ(getStatusCode(context->write(g_kWorld, "transforms", Values(makeRows(1, 4.f)))),
                 StatusCode::ePreconditionFailed);

        // Without an engine, the attributes and operations of the OVStage stage are still served
        REQUIRE_UNARY(context->createPrimAttribute(g_kWorld, "mass", "double").hasValue());
        REQUIRE_UNARY(context->write(g_kWorld, "mass", Values(array::Array(std::vector<double>{ 2.5 }))).hasValue());
        auto mass = context->read(g_kWorld, "mass");
        REQUIRE_UNARY(mass.hasValue());
        CHECK_EQ(std::get<array::Array>(mass.getValue().getStorage()).flatten().get<std::vector<double>>(),
                 std::vector<double>{ 2.5 });
        REQUIRE_UNARY(context->read(std::vector<std::string>{ "/" }, "usd-children").hasValue());
    }

    TEST_CASE("close after finalize returns to the authoring phase")
    {
        auto context = makeAuthoredContext(true);
        REQUIRE_UNARY(context->close().hasValue());
        CHECK_EQ(context->getStageId(), -1);
        CHECK_EQ(getStatusCode(context->close()), StatusCode::ePreconditionFailed);

        // A new OpenUSD stage can be authored and finalized again
        REQUIRE_UNARY(context->create().hasValue());
        REQUIRE_UNARY(context->definePrim(g_kWorld, "Scope").hasValue());
        REQUIRE_UNARY(context->finalize().hasValue());
        CHECK_EQ(readStrings(*context, g_kWorld, "usd-prim-type"), std::vector<std::string>{ "Scope" });
    }

    TEST_CASE("A borrowed OVStage stage starts the simulation phase and stays open")
    {
        auto owner = makeOwnedStage(usd::Backend::eOvStage);
        auto context = borrow(*owner);
        CHECK_UNARY(context->isSimulating());
        CHECK_EQ(context->getStageId(), owner->getStageId());
        CHECK_EQ(context->getStagePointer(), owner->getStagePointer());
        CHECK_EQ(readStrings(*context, g_kWorld, "usd-prim-type"), std::vector<std::string>{ "Xform" });

        // Calls go to physics first, then to the borrowed stage, which the owner sees
        auto transforms = context->read(g_kWorld, "transforms");
        REQUIRE_UNARY_FALSE(transforms.hasValue());
        CHECK_UNARY(interfaces::details::isAbsent(transforms.getError()));
        REQUIRE_UNARY(context->definePrim(std::vector<std::string>{ "/World/Cube" }, "Cube").hasValue());
        CHECK_EQ(readStrings(*owner, std::vector<std::string>{ "/World/Cube" }, "usd-prim-type"),
                 std::vector<std::string>{ "Cube" });
        REQUIRE_UNARY(context->finalize().hasValue());
        CHECK_EQ(context->getStageId(), owner->getStageId());

        // close() detaches and returns to authoring, where the context can create a stage of its own
        REQUIRE_UNARY(context->close().hasValue());
        CHECK_UNARY_FALSE(context->isSimulating());
        CHECK_EQ(context->getStageId(), -1);
        CHECK_EQ(readStrings(*owner, g_kWorld, "usd-prim-type"), std::vector<std::string>{ "Xform" });
        REQUIRE_UNARY(context->create().hasValue());
        REQUIRE_UNARY(context->definePrim(g_kWorld, "Scope").hasValue());
        REQUIRE_UNARY(context->finalize().hasValue());
        CHECK_NE(context->getStagePointer(), owner->getStagePointer());
        CHECK_EQ(readStrings(*context, g_kWorld, "usd-prim-type"), std::vector<std::string>{ "Scope" });
        context.reset();
        CHECK_EQ(readStrings(*owner, g_kWorld, "usd-prim-type"), std::vector<std::string>{ "Xform" });

        // Releasing a context that still borrows the stage leaves it open too
        borrow(*owner).reset();
        CHECK_EQ(readStrings(*owner, g_kWorld, "usd-prim-type"), std::vector<std::string>{ "Xform" });
    }

    TEST_CASE("A borrowed OpenUSD stage is authored, then finalized into an owned OVStage stage")
    {
        auto owner = makeOwnedStage(usd::Backend::eOpenUsd);
        auto context = borrow(*owner);
        CHECK_UNARY_FALSE(context->isSimulating());
        CHECK_EQ(context->getStagePointer(), owner->getStagePointer());
        REQUIRE_UNARY(context->definePrim(std::vector<std::string>{ "/World/Cube" }, "Cube").hasValue());
        CHECK_EQ(readStrings(*owner, std::vector<std::string>{ "/World/Cube" }, "usd-prim-type"),
                 std::vector<std::string>{ "Cube" });

        REQUIRE_UNARY(context->finalize().hasValue());
        CHECK_UNARY(context->isSimulating());
        CHECK_NE(context->getStagePointer(), owner->getStagePointer());
        CHECK_EQ(readStrings(*context, std::vector<std::string>{ "/World/Cube" }, "usd-prim-type"),
                 std::vector<std::string>{ "Cube" });
        // The OpenUSD stage was only detached
        CHECK_EQ(readStrings(*owner, std::vector<std::string>{ "/World/Cube" }, "usd-prim-type"),
                 std::vector<std::string>{ "Cube" });
        REQUIRE_UNARY(context->close().hasValue());

        // Closing or releasing during authoring only detaches the borrowed OpenUSD stage
        auto authoring = borrow(*owner);
        REQUIRE_UNARY(authoring->close().hasValue());
        CHECK_EQ(authoring->getStageId(), -1);
        borrow(*owner).reset();
        CHECK_EQ(readStrings(*owner, std::vector<std::string>{ "/World/Cube" }, "usd-prim-type"),
                 std::vector<std::string>{ "Cube" });
    }

    TEST_CASE("Borrowing needs an open stage")
    {
        for (const auto backend : { usd::Backend::eOvStage, usd::Backend::eOpenUsd })
        {
            CHECK_EQ(getStatusCode(makeLocalContext(-1, backend)), StatusCode::eNotFound);
            auto owner = makeOwnedStage(backend);
            const int64_t closed = owner->getStageId();
            REQUIRE_UNARY(owner->close().hasValue());
            CHECK_EQ(getStatusCode(makeLocalContext(closed, backend)), StatusCode::eNotFound);
        }
    }
}

TEST_SUITE("LocalContext over a simulation's stage")
{
    TEST_CASE("Each data call outside an activation takes one lease, which calls made inside it reuse")
    {
        SimulatedContext simulated;
        auto& context = *simulated.context;
        const auto& access = *simulated.access;
        // A read of an unauthored schema attribute reads the prims' types and schemas through the context.
        const auto radius = context.read(g_kLight, "guideRadius");
        REQUIRE(radius);
        CHECK_EQ(std::get<array::Array>(radius.getValue().getStorage()).flatten().get<std::vector<float>>(),
                 std::vector<float>{ 100000.0f });
        CHECK_EQ(access.leases, 1u);
        // Whatever the outcome; without an engine, the stage refuses an attribute that no schema declares.
        static_cast<void>(context.write(g_kWorld, "custom:value", Values(array::Array(std::vector<float>{ 1.0f }))));
        CHECK_EQ(access.leases, 2u);
        const interfaces::Query world(std::vector<std::string>{ "/World" });
        static_cast<void>(context.readAttributes(world, { "custom:value" }));
        static_cast<void>(context.readBatch(world, { "custom:value" }));
        static_cast<void>(context.writeBatch(std::vector<interfaces::AttributeWrite>{
            { world, "custom:value", Values(array::Array(std::vector<float>{ 2.0f })) } }));
        CHECK_EQ(access.leases, 5u);
        CHECK_EQ(access.nested, 0u);
        CHECK_EQ(access.counted, 0u);
        // Stage operations other than data calls do not synchronize with the simulation.
        CHECK(context.isA(g_kWorld, "Xform"));
        CHECK_EQ(access.leases, 5u);
    }

    TEST_CASE("A data call inside an activation of the stage's simulation is counted instead of leased")
    {
        SimulatedContext simulated;
        const int64_t stageId = simulated.context->getStageId();
        auto kind = isaacsim::usd::ovstage::ActivationKind::eShared;
        SUBCASE("shared")
        {
        }
        SUBCASE("exclusive")
        {
            kind = isaacsim::usd::ovstage::ActivationKind::eExclusive;
        }
        const isaacsim::usd::ovstage::ActivationScope scope(stageId, &simulated.owner, kind);
        CHECK(simulated.context->read(g_kLight, "guideRadius"));
        CHECK_EQ(simulated.access->counted, 1u);
        CHECK_EQ(simulated.access->leases, 0u);
        CHECK_EQ(simulated.access->nested, 0u);
    }

    TEST_CASE("Another simulation's activation does not count; a refused count takes the lease")
    {
        SimulatedContext simulated;
        const int64_t stageId = simulated.context->getStageId();
        const int other = 0;
        SUBCASE("another owner's activation")
        {
            const isaacsim::usd::ovstage::ActivationScope scope(
                stageId, &other, isaacsim::usd::ovstage::ActivationKind::eShared);
            CHECK(simulated.context->read(g_kWorld, "usd-path"));
            CHECK_EQ(simulated.access->counted, 0u);
        }
        SUBCASE("an activation whose close() has begun")
        {
            simulated.access->refusesCounting = true;
            const isaacsim::usd::ovstage::ActivationScope scope(
                stageId, &simulated.owner, isaacsim::usd::ovstage::ActivationKind::eShared);
            CHECK(simulated.context->read(g_kWorld, "usd-path"));
            CHECK_EQ(simulated.access->counted, 1u);
        }
        CHECK_EQ(simulated.access->leases, 1u);
    }

    TEST_CASE("A refused lease fails the call, unless the simulation released the stage meanwhile")
    {
        SimulatedContext simulated;
        simulated.access->acquireRefusal = interfaces::Status{
            StatusCode::ePreconditionFailed,
            "The simulation keeps its stage because a native participant failed to close; retry close()",
            {}
        };
        SUBCASE("kept")
        {
            const auto read = simulated.context->read(g_kWorld, "usd-path");
            REQUIRE_FALSE(read);
            CHECK_EQ(read.getError().message, simulated.access->acquireRefusal->message);
            const auto written =
                simulated.context->write(g_kWorld, "custom:value", Values(array::Array(std::vector<float>{ 1.0f })));
            REQUIRE_FALSE(written);
            CHECK_EQ(written.getError().code, StatusCode::ePreconditionFailed);
        }
        SUBCASE("released")
        {
            simulated.access->onRefusal = [&] { simulated.registration.reset(); };
            CHECK(simulated.context->read(g_kWorld, "usd-path"));
        }
    }

    TEST_CASE("Reads at a time serve the state the simulation published then, through the mapping it recorded")
    {
        SimulatedContext simulated;
        auto& context = *simulated.context;
        const auto& access = *simulated.access;
        const std::vector<std::string> worldPath{ "/World" };
        const interfaces::Query world(worldPath);
        const auto one = [](double value) { return Values(array::Array(std::vector<double>{ value })); };
        const auto three = [](double value) {
            return Values(array::Array(std::vector<std::vector<double>>{ { value, value + 1, value + 2 } }));
        };

        // Before the simulation records a mapping, no time is published, and neither are its progression values.
        const auto timeZero = simulated.publish(g_kWorld, "custom:value", one(1.0));
        CHECK_EQ(codeOf(context.read(world, "custom:value", 0)), StatusCode::eOutOfRange);
        CHECK_EQ(codeOf(context.read(std::string("/__sp"), "__sp:timeZeroOrdinal")), StatusCode::eOutOfRange);
        // The value is published at time zero and the vector at time 1.
        simulated.publish(g_kWorld, "custom:vector", three(1.0));
        simulated.recordMapping(timeZero);
        const size_t leases = access.leases;

        CHECK_EQ(numbersOf(context.read(world, "custom:value", 0)), std::vector<double>{ 1.0 });
        CHECK_EQ(numbersOf(context.read(world, "custom:value", 1)), std::vector<double>{ 1.0 });
        CHECK_EQ(numbersOf(context.readColumns(world, "custom:vector", { 2, 0 }, 1)), std::vector<double>{ 3.0, 1.0 });
        // Past the published state, nothing is read yet.
        const auto beyond = context.read(world, "custom:value", 2);
        CHECK_EQ(codeOf(beyond), StatusCode::eOutOfRange);
        CHECK_EQ(beyond.getError().message, "Read time is beyond sealed progress");
        // A read at a time has the layout a read of the stage has.
        CHECK_EQ(shapeOf(context.read(world, "custom:value", 1)), shapeOf(context.read(world, "custom:value")));
        CHECK_EQ(shapeOf(context.read(world, "custom:vector", 1)), shapeOf(context.read(world, "custom:vector")));

        // Batches at a time read each column of the same published state.
        const auto batch = context.readBatch(world, { "custom:value", "custom:vector" }, 1);
        REQUIRE_MESSAGE(batch.hasValue(), (batch ? std::string() : batch.getError().message));
        CHECK_EQ(numbersOf(batch.getValue().at(0)), std::vector<double>{ 1.0 });
        CHECK_EQ(numbersOf(batch.getValue().at(1)), std::vector<double>{ 1.0, 2.0, 3.0 });
        CHECK_EQ(codeOf(context.readBatch(world, { "custom:value", "custom:value" }, 1)), StatusCode::eInvalidArgument);
        const auto table = context.readAttributes(world, { "custom:vector", "custom:value" }, 1);
        REQUIRE_MESSAGE(table.hasValue(), (table ? std::string() : table.getError().message));
        CHECK_EQ(table.getValue().time, 1);
        CHECK_EQ(table.getValue().paths, worldPath);
        const auto* column = table.getValue().find("custom:value");
        REQUIRE(column);
        REQUIRE(column->rows.at(0));
        CHECK_EQ(column->rows[0]->toDtype(array::Dtype::Float64()).flatten().get<std::vector<double>>(),
                 std::vector<double>{ 1.0 });
        // A table does not hold derived poses.
        CHECK_EQ(codeOf(context.readAttributes(world, { "custom:value", "rigid-body:transforms" }, 1)),
                 StatusCode::eNotSupported);

        // Each value is read with the time it was published.
        const auto stamped = context.readWithTimestamps(world, "custom:vector", 1);
        REQUIRE_MESSAGE(stamped.hasValue(), (stamped ? std::string() : stamped.getError().message));
        CHECK_EQ(stamped.getValue().timestamps, std::vector<interfaces::Timestamp>{ 1 });
        CHECK_EQ(context.readWithTimestamps(world, "custom:value", 1).getValue().timestamps,
                 std::vector<interfaces::Timestamp>{ 0 });

        // A later value is read from its time on; World State keeps only the latest, so an earlier time no longer
        // reads, rather than reading the later value.
        REQUIRE(simulated.state->advanceWriteFloor(timeZero + 9));
        REQUIRE_EQ(simulated.publish(g_kWorld, "custom:value", one(2.0)), timeZero + 10);
        CHECK_EQ(numbersOf(context.read(world, "custom:value", 10)), std::vector<double>{ 2.0 });
        CHECK_EQ(context.readWithTimestamps(world, "custom:value", 10).getValue().timestamps,
                 std::vector<interfaces::Timestamp>{ 10 });
        CHECK_EQ(codeOf(context.read(world, "custom:value", 1)), StatusCode::eOutOfRange);
        // Every timed call held the simulation's lease, so no native participant wrote the stage meanwhile.
        CHECK_GT(access.leases, leases);
        CHECK_EQ(access.nested, 0u);
    }

    TEST_CASE("The progression values are read from the recorded mapping in every state, without a lease")
    {
        SimulatedContext simulated;
        const auto timeZero = simulated.state->getWriteFloor().getValue() + 1;
        simulated.recordMapping(timeZero);
        const interfaces::Query root(std::string("/__sp"));
        const auto readRoot = [&]
        {
            CHECK_EQ(numbersOf(simulated.context->read(root, "__sp:timeZeroOrdinal")),
                     std::vector<double>{ double(timeZero) });
            CHECK_EQ(numbersOf(simulated.context->read(root, "__sp:roleCount", 0)), std::vector<double>{ 1.0 });
            // The protocol's other values are not kept here, and a value has no columns to select.
            CHECK_EQ(codeOf(simulated.context->read(root, "__sp:runState")), StatusCode::eInvalidArgument);
            CHECK_EQ(codeOf(simulated.context->readColumns(root, "__sp:roleCount", { 0 })), StatusCode::eInvalidArgument);
        };
        SUBCASE("outside an activation")
        {
            readRoot();
            CHECK_EQ(simulated.access->leases, 0u);
        }
        SUBCASE("while the simulation refuses its lease, as one whose native participant failed to close")
        {
            simulated.access->acquireRefusal =
                interfaces::Status{ StatusCode::ePreconditionFailed, "Closing failed", {} };
            readRoot();
            CHECK_EQ(codeOf(simulated.context->read(g_kWorld, "usd-path")), StatusCode::ePreconditionFailed);
        }
        SUBCASE("inside a native participant's call, which reads no other published data")
        {
            const isaacsim::usd::ovstage::ActivationScope scope(
                simulated.context->getStageId(), &simulated.owner, isaacsim::usd::ovstage::ActivationKind::eExclusive);
            readRoot();
            CHECK_EQ(simulated.access->counted, 0u);
            CHECK_EQ(codeOf(simulated.context->read(g_kWorld, "usd-path", 0)), StatusCode::ePreconditionFailed);
        }
    }

    TEST_CASE("A derived pose at a time is published when the newest transform it derives from is")
    {
        auto context = makeLocalContext();
        REQUIRE_UNARY(context
                          ->create(interfaces::SerializedUsd{ ISAACSIM_TEST_STAGE_HEADER R"(def Xform "Parent"
{
    def Xform "Child"
    {
        def Xform "Grand"
        {
        }
    }
    def Xform "Reset"
    {
    }
}
def Xform "Solo"
{
}
def Xform "Posed"
{
}
)",
                                                              std::nullopt })
                          .hasValue());
        REQUIRE_UNARY(context->finalize().hasValue());
        const int64_t stageId = context->getStageId();
        // Without a world matrix, a pose derives from the prim's local transform and its ancestors', unless it resets
        // the transform stack, as "/Parent/Reset" does; "/Posed" keeps its world matrix, which poses it alone.
        for (const auto* path : { "/Parent", "/Parent/Child", "/Parent/Child/Grand", "/Parent/Reset", "/Solo" })
        {
            isaacsim::usd::ovstage::removePrimAttribute(stageId, path, "omni:fabric:worldMatrix");
        }
        auto created = isaacsim::usd::ovstage::WorldState::create(stageId);
        REQUIRE_UNARY(created.hasValue());
        auto& state = *created.getValue();
        int owner = 0;
        auto registered = isaacsim::usd::ovstage::registerRunAccess(state, std::make_shared<CountingRunAccess>(), &owner);
        REQUIRE_UNARY(registered.hasValue());
        // One position per nanosecond after what finalize published, which reads as published before time zero.
        const uint64_t timeZero = state.getWriteFloor().getValue() + 1;
        REQUIRE_UNARY(registered.getValue()
                          .recordTimeMapping(std::make_shared<const std::vector<isaacsim::usd::ovstage::RunTimeSegment>>(
                              1, isaacsim::usd::ovstage::RunTimeSegment{ 0, static_cast<int64_t>(timeZero), 1 }))
                          .hasValue());
        // Translation matrices of prims, and the reset flag of "/Parent/Reset", each published at its own time, and
        // sealed together.
        std::map<interfaces::Timestamp, std::tuple<std::string, std::string, double>> published{
            { 10'000'001, { "/Parent", "omni:xform", 6.0 } },        { 5, { "/Solo", "omni:xform", 2.0 } },
            { 7, { "/Posed", "omni:fabric:worldMatrix", 4.0 } },     { 1, { "/Parent/Reset", "omni:xform", 3.0 } },
            { 2, { "/Parent/Reset", "omni:resetXformStack", 1.0 } },
        };
        interfaces::Timestamp childTime = 0;
        SUBCASE("a child whose transform was published before time zero")
        {
        }
        SUBCASE("a child whose own transform is newer than its parent's")
        {
            childTime = 20'000'000;
            published[childTime] = { "/Parent/Child", "omni:xform", 0.0 };
        }
        SUBCASE("a child whose own transform is older than its parent's")
        {
            childTime = 4;
            published[childTime] = { "/Parent/Child", "omni:xform", 0.0 };
        }
        uint64_t sealed = 0;
        for (const auto& [time, value] : published)
        {
            const auto& [path, attribute, x] = value;
            sealed = timeZero + static_cast<uint64_t>(time);
            if (attribute == "omni:resetXformStack")
            {
                Values flag(array::Array(std::vector<uint8_t>{ 1 }, array::Dtype::Bool()));
                flag.setTypeName("bool");
                REQUIRE_UNARY(state.write(interfaces::Paths{ path }, attribute, std::move(flag), sealed).hasValue());
                continue;
            }
            std::vector<double> matrix(16, 0.0);
            matrix[0] = matrix[5] = matrix[10] = matrix[15] = 1.0;
            matrix[12] = x;
            REQUIRE_UNARY(state
                              .write(interfaces::Paths{ path }, attribute,
                                     Values(array::Array(std::move(matrix)).reshape(array::Shape({ 1, 4, 4 }))), sealed)
                              .hasValue());
        }
        // Only World State wrote, so each value keeps its exact publication time.
        REQUIRE_UNARY(state.advanceWriteFloor(sealed, isaacsim::usd::ovstage::SealedWrites::eWorldStateOnly).hasValue());
        const interfaces::Query prims(std::vector<std::string>{ "/Parent/Child", "/Parent", "/Solo", "/Posed",
                                                                "/Parent/Reset", "/Parent/Child/Grand" });
        const auto newest = published.rbegin()->first;
        auto stamped = context->readWithTimestamps(prims, "rigid-body:transforms", newest);
        REQUIRE_MESSAGE(stamped.hasValue(), (stamped ? std::string() : stamped.getError().message));
        // Each row is the pose of its prim: an xyz position and an xyzw quaternion, as read() reads it.
        const auto poses = std::get<array::Array>(stamped.getValue().values.getStorage())
                               .toDtype(array::Dtype::Float64())
                               .flatten()
                               .get<std::vector<double>>();
        CHECK_EQ(poses, std::vector<double>{ 6, 0, 0, 0, 0, 0, 1, 6, 0, 0, 0, 0, 0, 1, 2, 0, 0, 0, 0, 0, 1,
                                             4, 0, 0, 0, 0, 0, 1, 3, 0, 0, 0, 0, 0, 1, 6, 0, 0, 0, 0, 0, 1 });
        CHECK_EQ(numbersOf(context->read(prims, "rigid-body:transforms", newest)), poses);
        // Each row is stamped with the newest of the transforms it derives from, its ancestors' included, except for a
        // prim that resets the transform stack; "/Posed" with its world matrix's own publication time.
        const auto newestLocal = std::max<interfaces::Timestamp>(childTime, 10'000'001);
        std::vector<interfaces::Timestamp> posed;
        REQUIRE(isaacsim::usd::ovstage::readPublished(
            stageId, interfaces::Query(std::string("/Posed")), "omni:fabric:worldMatrix", newest, &posed));
        REQUIRE_EQ(posed.size(), 1u);
        CHECK_EQ(stamped.getValue().timestamps,
                 std::vector<interfaces::Timestamp>{ newestLocal, 10'000'001, 5, posed.front(), 2, newestLocal });
        // World State keeps only the latest transforms, so a pose before the newest of them is no longer read.
        CHECK_EQ(codeOf(context->read(interfaces::Query(std::string("/Solo")), "rigid-body:transforms", 5)),
                 StatusCode::eOutOfRange);
        registered.getValue().reset();
    }

    TEST_CASE("A participant's copy of a stage whose simulation publishes elsewhere is read as without a simulation")
    {
        SimulatedContext joined(isaacsim::usd::ovstage::RunPublication::eElsewhere);
        auto plain = makeLocalContext();
        REQUIRE_UNARY(plain->create().hasValue());
        REQUIRE_UNARY(plain->definePrim(g_kWorld, "Xform").hasValue());
        REQUIRE_UNARY(plain->finalize().hasValue());
        // Neither reads at a time, nor /__sp, nor takes the simulation's lease for them.
        CHECK_EQ(codeOf(joined.context->read(g_kWorld, "usd-path", 0)), codeOf(plain->read(g_kWorld, "usd-path", 0)));
        const interfaces::Query world(std::vector<std::string>{ "/World" });
        CHECK_EQ(codeOf(joined.context->readWithTimestamps(world, "usd-path", 0)),
                 codeOf(plain->readWithTimestamps(world, "usd-path", 0)));
        CHECK_EQ(codeOf(joined.context->read(std::string("/__sp"), "__sp:roleCount")),
                 codeOf(plain->read(std::string("/__sp"), "__sp:roleCount")));
        CHECK_EQ(joined.access->leases, 0u);
    }
}

TEST_SUITE("LocalContext over a running simulation")
{
    TEST_CASE("With a run in progress, a context serves published data and refuses engine data")
    {
        MockEngine engine;
        RunningContext simulated;
        auto& context = *simulated.context;
        auto& access = *simulated.access;
        access.running = true;

        // A published scalar reads as the stage reads it, one column.
        auto weight = context.read(g_kWorld, "weight");
        REQUIRE_UNARY(weight.hasValue());
        const auto& values = std::get<array::Array>(weight.getValue().getStorage());
        CHECK_EQ(values.shape().shape(), std::vector<int64_t>{ 1, 1 });
        CHECK_EQ(values.flatten().get<std::vector<double>>(), std::vector<double>{ 8.0 });
        CHECK_EQ(access.leases, 1);
        CHECK_UNARY(simulated.readsPublished());

        // Engine data the run does not publish is refused, for reads and writes, before it reaches the engine.
        for (const std::string attribute : { "physics:velocity", "transforms" })
        {
            CAPTURE(attribute);
            CHECK_UNARY(refusedRunning(context.read(g_kWorld, attribute)));
            CHECK_UNARY(refusedRunning(context.write(g_kWorld, attribute, Values(makeRows(1, 3.f)))));
        }
        CHECK_UNARY(g_writtenTransforms.empty());
        const interfaces::Query paths(std::vector<std::string>{ "/World" });
        CHECK_UNARY(refusedRunning(context.readBatch(paths, { "transforms" })));
        CHECK_UNARY(refusedRunning(context.readAttributes(paths, { "weight", "transforms" })));
        CHECK_UNARY(refusedRunning(context.readWithTimestamps(paths, "physics:velocity")));
        const interfaces::AttributeWrite physicsWrite{ paths, "transforms", Values(makeRows(1, 4.f)) };
        CHECK_UNARY(refusedRunning(context.writeBatch({ physicsWrite })));
        CHECK_UNARY(g_writtenTransforms.empty());
        CHECK_EQ(access.inputs + access.batches, 0);

        // One lease covers a whole batch, whose columns then all describe the same published state.
        const auto before = access.leases;
        auto batch = context.readBatch(paths, { "weight", "usd-prim-type" });
        REQUIRE_MESSAGE(batch.hasValue(), (batch ? std::string() : batch.getError().message));
        CHECK_EQ(batch.getValue().size(), 2);
        CHECK_EQ(access.leases, before + 1);
        auto table = context.readAttributes(paths, { "weight" });
        REQUIRE_MESSAGE(table.hasValue(), (table ? std::string() : table.getError().message));
        REQUIRE_UNARY(table.getValue().columns.front().rows.front().has_value());
        CHECK_EQ(table.getValue().columns.front().rows.front()->flatten().get<std::vector<double>>(),
                 std::vector<double>{ 8.0 });
        // As every provider's batch read, it requires distinct paths and names.
        CHECK_EQ(getStatusCode(context.readBatch(paths, { "weight", "weight" })), StatusCode::eInvalidArgument);
        CHECK_EQ(getStatusCode(context.readBatch(
                     interfaces::Query(std::vector<std::string>{ "/World", "/World" }), { "weight" })),
                 StatusCode::eInvalidArgument);
        // The transforms that a USD context generates are not published; their stored forms are.
        for (const auto* generated : { "xform:local:translation", "xform:local:orientation", "xform:local:scale",
                                       "xform:world:position", "xform:world:orientation" })
        {
            CAPTURE(generated);
            const auto refused = context.read(g_kWorld, generated);
            REQUIRE_FALSE(refused.hasValue());
            CHECK_EQ(refused.getError().code, StatusCode::eNotSupported);
            for (const auto* stored : { "'omni:xform'", "'omni:fabric:worldMatrix'", "'rigid-body:transforms'" })
            {
                CHECK_NE(refused.getError().message.find(stored), std::string::npos);
            }
            // Every read that serves the published state refuses it alike, with or without a time.
            CHECK_EQ(getStatusCode(context.read(g_kWorld, generated, RunningContext::s_kPublishedTime)),
                     StatusCode::eNotSupported);
            CHECK_EQ(getStatusCode(context.readWithTimestamps(paths, generated)), StatusCode::eNotSupported);
            CHECK_EQ(getStatusCode(context.readBatch(paths, { generated })), StatusCode::eNotSupported);
            CHECK_EQ(getStatusCode(context.readAttributes(paths, { generated })), StatusCode::eNotSupported);
            CHECK_EQ(getStatusCode(context.readColumns(paths, generated, { 0 })), StatusCode::eNotSupported);
        }
        // An articulation tensor's columns are engine data, which the run does not publish.
        registration::TensorRegistry::getInstance().registerEntity(
            g_kEngine, "articulation",
            [](const std::vector<std::string>&,
               const std::optional<registration::EntityOptions>&) -> std::shared_ptr<registration::IEntityView>
            { return nullptr; },
            std::unordered_set<std::string>{ "dof-positions" });
        CHECK_UNARY(refusedRunning(context.readColumns(paths, "articulation:dof-positions", { 0 })));
        registration::TensorRegistry::getInstance().unregisterEntity(g_kEngine, "articulation");
        REQUIRE_UNARY(context.read(g_kWorld, "omni:xform").hasValue());
        // A derived pose is read on its own, never in a table.
        CHECK_EQ(getStatusCode(context.readAttributes(paths, { "weight", "rigid-body:transforms" })),
                 StatusCode::eNotSupported);

        // Publication times exist only for published data: finalize published before time zero.
        auto stamped = context.readWithTimestamps(paths, "weight");
        REQUIRE_MESSAGE(stamped.hasValue(), (stamped ? std::string() : stamped.getError().message));
        CHECK_EQ(stamped.getValue().timestamps, std::vector<interfaces::Timestamp>{ 0 });
        simulated.publish(Paths{ g_kWorld }, "weight", Values(array::Array(std::vector<double>{ 5.0 })), 43);
        stamped = context.readWithTimestamps(paths, "weight");
        REQUIRE_UNARY(stamped.hasValue());
        CHECK_EQ(std::get<array::Array>(stamped.getValue().values.getStorage()).flatten().get<std::vector<double>>(),
                 std::vector<double>{ 5.0 });
        CHECK_EQ(stamped.getValue().timestamps, std::vector<interfaces::Timestamp>{ 43 });

        // A stage attribute written during a run is input to the run's next step.
        REQUIRE_UNARY(simulated.state->beginExclusiveUse().hasValue());
        REQUIRE_UNARY(context.write(g_kWorld, "weight", Values(array::Array(std::vector<double>{ 2.0 }))).hasValue());
        CHECK_EQ(access.writes, std::vector<std::string>{ "weight" });
        CHECK_EQ(access.writeTimes, std::vector<std::optional<interfaces::Timestamp>>{ std::nullopt });
        simulated.state->endExclusiveUse();
    }

    TEST_CASE("Engine data at an explicit time, or with publication times, has no published value")
    {
        MockEngine engine;
        RunningContext simulated;
        auto& context = *simulated.context;
        const interfaces::Query paths(std::vector<std::string>{ "/World" });
        bool running = false;
        SUBCASE("while nothing runs")
        {
        }
        SUBCASE("during a run")
        {
            running = true;
        }
        simulated.access->running = running;
        const auto unpublished = [](const auto& result)
        {
            REQUIRE_FALSE(result.hasValue());
            CHECK_EQ(result.getError().code, StatusCode::eNotSupported);
            CHECK_NE(result.getError().message.find("engine data"), std::string::npos);
        };
        // Every call kind at a time, and a timestamped read without one outside a run.
        for (const std::string attribute : { "physics:velocity", "transforms" })
        {
            CAPTURE(attribute);
            unpublished(context.read(paths, attribute, 5));
            unpublished(context.readBatch(paths, { "weight", attribute }, 5));
            unpublished(context.readAttributes(paths, { "weight", attribute }, 5));
            unpublished(context.readWithTimestamps(paths, attribute, 5));
            if (!running)
            {
                unpublished(context.readWithTimestamps(paths, attribute));
            }
        }
        // Stage data and derived poses are read at a time.
        REQUIRE_UNARY(context.read(paths, "weight", 5).hasValue());
        REQUIRE_UNARY(context.read(paths, "rigid-body:transforms", 5).hasValue());
        // A name that only the engine knows is refused before a time beyond the published state is checked, as it never
        // has a value; a stage attribute is out of range there.
        unpublished(context.read(paths, "physics:velocity", RunningContext::s_kPublishedTime + 1));
        CHECK_EQ(getStatusCode(context.read(paths, "weight", RunningContext::s_kPublishedTime + 1)),
                 StatusCode::eOutOfRange);
        // A name whose ownership depends on the prims is classified by reading them at that time, so such a time fails
        // first; at a published time, the same name on the same body is engine data.
        CHECK_EQ(getStatusCode(context.read(paths, "transforms", RunningContext::s_kPublishedTime + 1)),
                 StatusCode::eOutOfRange);
        unpublished(context.read(paths, "transforms", RunningContext::s_kPublishedTime));
    }

    TEST_CASE("Rigid-body schema fields are engine data by name during a run, whatever the catalogs list")
    {
        // The mock engine's catalogs do not list `disable-simulations`, which `physics:rigidBodyEnabled` names, as
        // Newton serves it from the stage; the field is still refused, as for every engine.
        MockEngine engine;
        RunningContext simulated;
        simulated.access->running = true;
        auto& context = *simulated.context;
        CHECK_UNARY(refusedRunning(context.read(g_kWorld, "physics:rigidBodyEnabled")));
        CHECK_UNARY(refusedRunning(
            context.write(g_kWorld, "physics:rigidBodyEnabled", Values(array::Array(std::vector<double>{ 0.0 })))));
    }

    TEST_CASE("With nothing running, a context uses physics and the stage directly, holding the lease")
    {
        MockEngine engine;
        RunningContext simulated;
        auto& context = *simulated.context;
        auto& access = *simulated.access;

        CHECK_EQ(simulated.weight(), 8.0);
        REQUIRE_UNARY(context.read(g_kWorld, "transforms").hasValue());
        REQUIRE_UNARY(context.write(g_kWorld, "transforms", Values(makeRows(1, 6.f))).hasValue());
        CHECK_EQ(g_writtenTransforms, std::vector<float>{ 6.f, 6.f, 6.f });
        CHECK_EQ(access.leases, 3);
        CHECK_UNARY_FALSE(simulated.readsPublished());
        CHECK_UNARY(simulated.readsPublished(RunningContext::s_kPublishedTime));

        // An explicit time reads the published state in every state: a time not published yet is refused. A write sets
        // no time, which is refused before anything is applied.
        auto timed = context.read(g_kWorld, "weight", 5);
        REQUIRE_UNARY(timed.hasValue());
        CHECK_EQ(std::get<array::Array>(timed.getValue().getStorage()).flatten().get<std::vector<double>>(),
                 std::vector<double>{ 8.0 });
        CHECK_EQ(getStatusCode(context.read(g_kWorld, "weight", RunningContext::s_kPublishedTime + 1)),
                 StatusCode::eOutOfRange);
        CHECK_EQ(getStatusCode(context.write(g_kWorld, "weight", Values(array::Array(std::vector<double>{ 1.0 })), 9)),
                 StatusCode::eInvalidArgument);
        CHECK_UNARY(access.writes.empty());
        CHECK_EQ(simulated.weight(), 8.0);
        // Publication times are read from the published state in every state.
        auto stamped = context.readWithTimestamps(interfaces::Query(std::vector<std::string>{ "/World" }), "weight");
        REQUIRE_MESSAGE(stamped.hasValue(), (stamped ? std::string() : stamped.getError().message));
        CHECK_EQ(stamped.getValue().timestamps, std::vector<interfaces::Timestamp>{ 0 });
        // A stage attribute and its columns are physics only in a batch while nothing runs, as before.
        CHECK_EQ(getStatusCode(context.readBatch(interfaces::Query(std::vector<std::string>{ "/World" }), { "weight" })),
                 StatusCode::eNotSupported);
    }

    TEST_CASE("Inside an activation, a context neither takes the lease nor reads published data without a time")
    {
        MockEngine engine;
        RunningContext simulated;
        auto& context = *simulated.context;
        auto& access = *simulated.access;
        access.running = true;
        for (const auto kind :
             { isaacsim::usd::ovstage::ActivationKind::eShared, isaacsim::usd::ovstage::ActivationKind::eExclusive })
        {
            CAPTURE(static_cast<int>(kind));
            const isaacsim::usd::ovstage::ActivationScope activation(context.getStageId(), &simulated.owner, kind);
            CHECK_EQ(simulated.weight(), 8.0);
            REQUIRE_UNARY(context.read(g_kWorld, "transforms").hasValue());
            CHECK_UNARY_FALSE(simulated.readsPublished());
            CHECK_EQ(access.leases, 0);
        }
        {
            // A time still reads the published state, where a time not published yet is refused.
            const isaacsim::usd::ovstage::ActivationScope activation(
                context.getStageId(), &simulated.owner, isaacsim::usd::ovstage::ActivationKind::eShared);
            REQUIRE_UNARY(context.read(g_kWorld, "weight", 5).hasValue());
            CHECK_EQ(getStatusCode(context.read(g_kWorld, "weight", RunningContext::s_kPublishedTime + 1)),
                     StatusCode::eOutOfRange);
            CHECK_UNARY(simulated.readsPublished(RunningContext::s_kPublishedTime));
            // Publication times come from the published state, even without a time.
            REQUIRE_UNARY(context.readWithTimestamps(interfaces::Query(std::vector<std::string>{ "/World" }), "weight"));
        }
        {
            // A native participant's own call cannot read what the run published.
            const isaacsim::usd::ovstage::ActivationScope activation(
                context.getStageId(), &simulated.owner, isaacsim::usd::ovstage::ActivationKind::eExclusive);
            CHECK_EQ(getStatusCode(
                         context.readWithTimestamps(interfaces::Query(std::vector<std::string>{ "/World" }), "weight")),
                     StatusCode::ePreconditionFailed);
        }
        // Another simulation's activation does not count.
        int stranger = 0;
        const isaacsim::usd::ovstage::ActivationScope foreign(
            context.getStageId(), &stranger, isaacsim::usd::ovstage::ActivationKind::eShared);
        CHECK_UNARY(refusedRunning(context.read(g_kWorld, "transforms")));
        CHECK_EQ(access.leases, 1);
    }

    TEST_CASE("A batch written during a run is one input, typed as a write is, and refused before any column queues")
    {
        MockEngine engine;
        RunningContext simulated;
        auto& context = *simulated.context;
        auto& access = *simulated.access;
        access.running = true;
        REQUIRE_UNARY(simulated.state->beginExclusiveUse().hasValue());
        const interfaces::Query paths(std::vector<std::string>{ "/World" });
        const Values number(array::Array(std::vector<double>{ 3.0 }));
        // Text that the schemas declare as a token is named so; the undeclared height goes as given.
        const Values purpose(Values::StringList{ "render" });
        REQUIRE_UNARY(context.writeBatch({ { paths, "purpose", purpose }, { paths, "height", number } }).hasValue());
        CHECK_EQ(access.batches, 1);
        CHECK_EQ(access.writes, std::vector<std::string>{ "purpose", "height" });
        CHECK_EQ(access.typeNames, std::vector<std::optional<std::string>>{ std::string("token"), std::nullopt });
        // A typed batch refused before anything is queued is written as given, all at once.
        access.batchRefusal = interfaces::Status{ StatusCode::eInvalidArgument, "stored with another type", {} };
        REQUIRE_UNARY(context.writeBatch({ { paths, "purpose", purpose }, { paths, "height", number } }).hasValue());
        CHECK_EQ(access.batches, 2);
        CHECK_EQ(access.typeNames[2], std::nullopt);
        CHECK_EQ(access.typeNames[3], std::nullopt);
        // Another refusal is the batch's.
        access.batchRefusal = interfaces::Status{ StatusCode::eWriteConflict, "a later write", {} };
        CHECK_EQ(getStatusCode(context.writeBatch({ { paths, "purpose", purpose }, { paths, "height", number } })),
                 StatusCode::eWriteConflict);
        // So is a refusal after the run began to change the stage, which a retry would apply twice.
        interfaces::Status started{ StatusCode::eInvalidArgument, "partly applied", {} };
        started.details.emplace("mutation_started", true);
        access.batchRefusal = started;
        CHECK_EQ(getStatusCode(context.writeBatch({ { paths, "purpose", purpose }, { paths, "height", number } })),
                 StatusCode::eInvalidArgument);
        CHECK_EQ(access.batches, 2);
        const auto queued = access.writes.size();

        // Structure is read-only, and numbers need a row per path, as a single write during a run requires.
        for (const auto* structural : { "usd-prim-type", "usd-kind" })
        {
            CAPTURE(structural);
            CHECK_EQ(getStatusCode(context.writeBatch(
                         { { paths, "height", number }, { paths, structural, Values(Values::StringList{ "Cube" }) } })),
                     StatusCode::eInvalidArgument);
            CHECK_EQ(getStatusCode(context.write(paths, structural, Values(Values::StringList{ "Cube" }))),
                     StatusCode::eInvalidArgument);
        }
        const interfaces::Query both(std::vector<std::string>{ "/World", RunningContext::s_kRouteMarkerPrim });
        const auto broadcast = context.writeBatch({ { both, "height", number } });
        REQUIRE_FALSE(broadcast.hasValue());
        CHECK_EQ(broadcast.getError().code, StatusCode::eInvalidArgument);
        CHECK_NE(broadcast.getError().message.find("not broadcast"), std::string::npos);
        // Text is repeated for every path, as a single write repeats it.
        REQUIRE_UNARY(
            context
                .writeBatch({ { both, "label", Values(std::string("a")) }, { both, "tag", Values(std::string("b")) } })
                .hasValue());
        CHECK_EQ(access.batches, 3);

        // No engine here takes a pose, so a batch with one is one input, the pose planned into the local matrix the
        // stage stores, as its single write is; other engine data is refused.
        const Values pose(array::Array(std::vector<float>{ 1.f, 2.f, 3.f, 0.f, 0.f, 0.f, 1.f })
                              .reshape(array::Shape(std::vector<int64_t>{ 1, 7 })));
        REQUIRE_UNARY(
            context.writeBatch({ { paths, "weight", number }, { paths, "rigid-body:transforms", pose } }).hasValue());
        CHECK_EQ(access.batches, 4);
        CHECK_EQ(std::vector<std::string>(access.writes.end() - 2, access.writes.end()),
                 std::vector<std::string>{ "weight", "omni:xform" });
        const auto refused =
            context.writeBatch({ { paths, "weight", number }, { paths, "transforms", Values(makeRows(1, 1.f)) } });
        REQUIRE_FALSE(refused.hasValue());
        CHECK_UNARY(isRunningRefusal(refused.getError()));
        CHECK_UNARY_FALSE(allowsScalarFallback(refused.getError()));
        // Mass properties are engine data. An articulation property is converted as its single write converts it, which
        // refuses a prim that is no articulation; ragged values are refused in a batch, which may then be written
        // column by column; a generated transform is refused either way.
        CHECK_UNARY(refusedRunning(
            context.writeBatch({ { paths, "rigid-body:masses", Values(array::Array(std::vector<float>{ 2.f })) } })));
        // A world pose alone, which no engine here takes, is the run's input, planned into the local matrix the stage
        // stores, also as a batch of that one write.
        const auto planned = [&](const interfaces::Result<void>& written)
        {
            REQUIRE_UNARY(written.hasValue());
            CHECK_EQ(access.writes.back(), "omni:xform");
        };
        planned(context.write(paths, "rigid-body:transforms", pose));
        planned(context.write(paths, "articulation:root-transforms", pose));
        planned(context.writeBatch({ { paths, "articulation:root-transforms", pose } }));
        // A whole pose takes the earliest open input position; a position alone, merged into the completed state, the
        // position after it, which the run refuses once sealed.
        CHECK_EQ(access.writeTimes.back(), std::nullopt);
        const Values position(
            array::Array(std::vector<float>{ 1.f, 2.f, 3.f }).reshape(array::Shape(std::vector<int64_t>{ 1, 3 })));
        REQUIRE_UNARY(context.write(paths, "rigid-body:transforms", position).hasValue());
        CHECK_EQ(access.writes.back(), "omni:xform");
        CHECK_EQ(access.writeTimes.back(), RunningContext::s_kPublishedTime + 1);
        const Values translation(
            array::Array(std::vector<double>{ 1.0, 2.0, 3.0 }).reshape(array::Shape(std::vector<int64_t>{ 1, 3 })));
        const auto converted =
            context.writeBatch({ { paths, "weight", number },
                                 { paths, "articulation:dof-limits", Values(array::Array(std::vector<float>{ 2.f })) } });
        REQUIRE_FALSE(converted.hasValue());
        CHECK_EQ(converted.getError().code, StatusCode::eInvalidArgument);
        CHECK_UNARY_FALSE(allowsScalarFallback(converted.getError()));
        CHECK_EQ(getStatusCode(
                     context.write(paths, "articulation:dof-limits", Values(array::Array(std::vector<float>{ 2.f })))),
                 converted.getError().code);
        const auto ragged = context.writeBatch(
            { { paths, "weight", number },
              { paths, "samples", Values(Values::ArrayList{ array::Array(std::vector<float>{ 1.f, 2.f }) }) } });
        REQUIRE_FALSE(ragged.hasValue());
        CHECK_UNARY(allowsScalarFallback(ragged.getError()));
        // A masked articulation field goes to the run, ragged or not, which refuses the batch as its single write.
        REQUIRE_UNARY(context
                          .writeBatch({ { paths, "weight", number },
                                        { paths, "articulation:op:masked",
                                          Values(Values::ArrayList{ array::Array(std::vector<float>{ 1.f, 2.f }) }) } })
                          .hasValue());
        CHECK_EQ(access.writes.back(), "articulation:op:masked");
        const auto generated = context.writeBatch({ { paths, "xform:local:translation", translation } });
        REQUIRE_FALSE(generated.hasValue());
        CHECK_EQ(generated.getError().code, StatusCode::eNotSupported);
        CHECK_UNARY_FALSE(allowsScalarFallback(generated.getError()));
        CHECK_NE(generated.getError().message.find("omni:xform"), std::string::npos);
        // The first column the run cannot take decides the refusal.
        CHECK_EQ(getStatusCode(context.writeBatch({ { paths, "xform:local:translation", translation },
                                                    { paths, "transforms", Values(makeRows(1, 1.f)) } })),
                 StatusCode::eNotSupported);
        CHECK_UNARY(refusedRunning(context.writeBatch(
            { { paths, "transforms", Values(makeRows(1, 1.f)) }, { paths, "xform:local:translation", translation } })));
        CHECK_EQ(access.batches, 5);
        CHECK_EQ(access.writes.size(), queued + 10);
        simulated.state->endExclusiveUse();
    }

    TEST_CASE("A world pose the run takes as input during a run keeps the values it was called with")
    {
        MockEngine engine;
        RunningContext simulated;
        auto& context = *simulated.context;
        auto& access = *simulated.access;
        access.running = true;
        REQUIRE_UNARY(simulated.state->beginExclusiveUse().hasValue());
        // The caller's buffer, as a Python array lends it, which another thread changes while the call waits for the
        // run's lease.
        constexpr size_t kBytes = 7 * sizeof(float);
        const std::shared_ptr<std::byte[]> buffer(new std::byte[kBytes]);
        auto* lanes = reinterpret_cast<float*>(buffer.get());
        const std::vector<float> pose{ 1.f, 2.f, 3.f, 0.f, 0.f, 0.f, 1.f };
        std::copy(pose.begin(), pose.end(), lanes);
        const Values lent(array::Array::fromBuffer(buffer, kBytes, array::Shape({ 1, 7 }), array::Dtype::Float32()));
        access.onGrant = [&] { std::fill(lanes, lanes + 3, 9.f); };
        REQUIRE_UNARY(context.write(g_kWorld, "rigid-body:transforms", lent).hasValue());
        access.onGrant = nullptr;
        REQUIRE_EQ(access.writes.back(), "omni:xform");
        const auto matrix = std::get<array::Array>(access.inputValues.back().getStorage())
                                .toDtype(array::Dtype::Float64())
                                .flatten()
                                .get<std::vector<double>>();
        REQUIRE_EQ(matrix.size(), 16);
        CHECK_EQ(std::vector<double>(matrix.begin() + 12, matrix.begin() + 15), std::vector<double>{ 1.0, 2.0, 3.0 });
        simulated.state->endExclusiveUse();
    }

    TEST_CASE("A write or batch at a time is refused before anything is applied, in and outside an activation")
    {
        MockEngine engine;
        RunningContext simulated;
        auto& context = *simulated.context;
        auto& access = *simulated.access;
        const interfaces::Query paths(std::vector<std::string>{ "/World" });
        const interfaces::Query both(std::vector<std::string>{ "/World", RunningContext::s_kRouteMarkerPrim });
        const Values number(array::Array(std::vector<double>{ 3.0 }));
        const Values pose(array::Array(std::vector<float>{ 1.f, 2.f, 3.f, 0.f, 0.f, 0.f, 1.f })
                              .reshape(array::Shape(std::vector<int64_t>{ 1, 7 })));
        // A caller of the context has no participant identity, so a time is refused first: before a reserved name, a
        // missing row or anything the run, physics or the stage would take.
        const auto refusedAll = [&]
        {
            for (const auto& written :
                 { context.write(paths, "weight", number, 9), context.write(g_kWorld, "rigid-body:transforms", pose, 9),
                   context.write(paths, "physics:velocity", Values(makeRows(1, 1.f)), 9),
                   context.write(both, "weight", number, 9), context.write(paths, "__sp:requestedState", number, 0),
                   context.writeBatch({ { paths, "weight", number } }, 9),
                   context.writeBatch({ { paths, "weight", number }, { paths, "other", number } }, 9),
                   context.writeBatch({}, 9) })
            {
                REQUIRE_FALSE(written.hasValue());
                CHECK_EQ(written.getError().code, StatusCode::eInvalidArgument);
                CHECK_NE(written.getError().message.find("sets no simulation time"), std::string::npos);
            }
        };
        refusedAll();
        {
            const isaacsim::usd::ovstage::ActivationScope scope(
                context.getStageId(), &simulated.owner, isaacsim::usd::ovstage::ActivationKind::eShared);
            refusedAll();
        }
        CHECK_EQ(access.inputs, 0);
        CHECK_EQ(access.batches, 0);
        CHECK_UNARY(access.writes.empty());
        CHECK_UNARY(g_writtenTransforms.empty());
        // The same write and batch without a time are taken.
        REQUIRE_UNARY(context.write(paths, "weight", number).hasValue());
        REQUIRE_UNARY(context.writeBatch({ { paths, "weight", number }, { paths, "other", number } }).hasValue());
    }

    TEST_CASE("A call nested in one that serves a run in progress serves it too, under the outer lease")
    {
        MockEngine engine;
        RunningContext simulated;
        auto& context = *simulated.context;
        auto& access = *simulated.access;
        access.running = true;
        std::optional<interfaces::Result<Values>> nested;
        access.onInput = [&] { nested.emplace(context.read(g_kWorld, "transforms")); };
        REQUIRE_UNARY(simulated.state->beginExclusiveUse().hasValue());
        REQUIRE_UNARY(context.write(g_kWorld, "weight", Values(array::Array(std::vector<double>{ 1.0 }))).hasValue());
        simulated.state->endExclusiveUse();
        REQUIRE_UNARY(nested.has_value());
        CHECK_UNARY(refusedRunning(*nested));
        CHECK_EQ(access.leases, 1);
        CHECK_EQ(access.nested, 0);
        CHECK_UNARY(g_writtenTransforms.empty());
    }

    TEST_CASE("A name that an engine without a catalog may expose is read when published or declared, refused otherwise")
    {
        MockEngine engine;
        struct Uncataloged
        {
            Uncataloged()
            {
                registration::TensorRegistry::getInstance().registerEntity(
                    g_kEngine, "custom",
                    [](const std::vector<std::string>& paths, const std::optional<registration::EntityOptions>&)
                    { return std::make_shared<MockBodyView>(paths); });
            }
            ~Uncataloged()
            {
                registration::TensorRegistry::getInstance().unregisterEntity(g_kEngine, "custom");
            }
            Uncataloged(const Uncataloged&) = delete;
            Uncataloged& operator=(const Uncataloged&) = delete;
        } uncataloged;
        RunningContext simulated;
        auto& context = *simulated.context;
        simulated.access->running = true;
        // A factory without a catalog may expose any name.
        REQUIRE_UNARY(context.read(g_kWorld, "weight").hasValue());
        CHECK_UNARY(refusedRunning(context.read(g_kWorld, "missing")));
        CHECK_UNARY(context.read(g_kWorld, "usd-prim-type").hasValue());
        // An unauthored attribute that the prim's schemas declare reads its fallback.
        const auto visibility = context.read(g_kWorld, "visibility");
        REQUIRE_MESSAGE(visibility.hasValue(), (visibility ? std::string() : visibility.getError().message));
        CHECK_EQ(std::get<Values::StringList>(visibility.getValue().getStorage()), Values::StringList{ "inherited" });
        // At a time it has no value either.
        CHECK_EQ(getStatusCode(context.read(g_kWorld, "missing", 5)), StatusCode::eNotSupported);
        // The same rule decides every path: a name no prim declares or holds is engine data, a held one is stage data.
        const interfaces::Query paths(std::vector<std::string>{ "/World" });
        const Values number(array::Array(std::vector<double>{ 3.0 }));
        CHECK_UNARY(refusedRunning(context.readWithTimestamps(paths, "missing")));
        CHECK_UNARY(refusedRunning(context.readAttributes(paths, { "missing" })));
        CHECK_UNARY(refusedRunning(context.readBatch(paths, { "missing" })));
        CHECK_UNARY(refusedRunning(context.write(paths, "missing", number)));
        CHECK_UNARY(refusedRunning(context.writeBatch({ { paths, "missing", number } })));
        CHECK_UNARY(context.readWithTimestamps(paths, "weight").hasValue());
        REQUIRE_UNARY(context.write(paths, "weight", number).hasValue());
        // A missing prim fails as the selection does, not as engine data.
        const auto missingPrim = context.read(std::string("/Missing"), "missing");
        REQUIRE_FALSE(missingPrim.hasValue());
        CHECK_EQ(interfaces::details::getAbsence(missingPrim.getError()), interfaces::details::Absence::ePrim);
    }

    TEST_CASE("Generated transforms are refused as run input before an uncataloged factory could claim them")
    {
        MockEngine engine;
        // A factory without a catalog may expose any name, so ownership would be asked of the prims, which would fail
        // for a missing prim before the generated transform were refused.
        registration::TensorRegistry::getInstance().registerEntity(
            g_kEngine, "custom",
            [](const std::vector<std::string>& paths, const std::optional<registration::EntityOptions>&)
            { return std::make_shared<MockBodyView>(paths); });
        RunningContext simulated;
        auto& context = *simulated.context;
        simulated.access->running = true;
        REQUIRE_UNARY(simulated.state->beginExclusiveUse().hasValue());
        const Values flag(array::Array(std::vector<uint8_t>{ 1, 1 }));
        const interfaces::Query withMissing(std::vector<std::string>{ "/World", "/Missing" });
        // The refusal names what to write instead: the local matrix, or nothing for the operation order's reset.
        for (const auto& [attribute, instead] :
             { std::pair{ "xform:op-order:reset", "the stage keeps no operation order, so there is nothing to write" },
               std::pair{ "xform:local:translation", "write the local matrix 'omni:xform'" } })
        {
            CAPTURE(attribute);
            for (const auto& refused : { context.write(withMissing, attribute, flag),
                                         context.writeBatch({ { withMissing, attribute, flag } }) })
            {
                REQUIRE_FALSE(refused.hasValue());
                CHECK_EQ(refused.getError().code, StatusCode::eNotSupported);
                CHECK_NE(refused.getError().message.find("generated from the transforms the stage stores"),
                         std::string::npos);
                CHECK_NE(refused.getError().message.find(instead), std::string::npos);
                CHECK_FALSE(interfaces::details::allowsScalarFallback(refused.getError()));
            }
            CHECK_EQ(simulated.access->inputs + simulated.access->batches, 0);
        }
        simulated.state->endExclusiveUse();
        registration::TensorRegistry::getInstance().unregisterEntity(g_kEngine, "custom");
    }

    TEST_CASE("A masked articulation field is converted as its single write converts it")
    {
        MockEngine engine;
        // An articulation factory without a catalog may expose the masked limits, which no prim can be read for.
        registration::TensorRegistry::getInstance().registerEntity(
            g_kEngine, "articulation",
            [](const std::vector<std::string>& paths, const std::optional<registration::EntityOptions>&)
            { return std::make_shared<MockBodyView>(paths); });
        RunningContext simulated;
        auto& context = *simulated.context;
        simulated.access->running = true;
        REQUIRE_UNARY(simulated.state->beginExclusiveUse().hasValue());
        const interfaces::Query world(g_kWorld);
        const Values limits(
            array::Array(std::vector<float>{ 0.f, 1.f }).reshape(array::Shape(std::vector<int64_t>{ 1, 2 })));
        const Values number(array::Array(std::vector<float>{ 1.f }));
        // The masked field is converted as its single write converts it, which refuses a prim that is no
        // articulation; a batch refuses it as the write does, before any column queues.
        const auto single = context.write(world, "articulation:dof-limits:masked", limits);
        const auto batch =
            context.writeBatch({ { world, "articulation:dof-limits:masked", limits }, { world, "height", number } });
        REQUIRE_FALSE(single.hasValue());
        REQUIRE_FALSE(batch.hasValue());
        CHECK_EQ(batch.getError().code, single.getError().code);
        CHECK_UNARY_FALSE(interfaces::details::allowsScalarFallback(batch.getError()));
        // Only an articulation field takes the suffix as a mask; another name the factory may expose is refused.
        CHECK_UNARY(refusedRunning(context.write(world, "foo:masked", number)));
        CHECK_UNARY(refusedRunning(context.writeBatch({ { world, "foo:masked", number }, { world, "height", number } })));
        CHECK_EQ(simulated.access->inputs + simulated.access->batches, 0);
        CHECK_UNARY(simulated.access->writes.empty());
        simulated.state->endExclusiveUse();
        registration::TensorRegistry::getInstance().unregisterEntity(g_kEngine, "articulation");
    }

    TEST_CASE("Text for no path is refused before anything is queued")
    {
        MockEngine engine;
        RunningContext simulated;
        auto& context = *simulated.context;
        simulated.access->running = true;
        REQUIRE_UNARY(simulated.state->beginExclusiveUse().hasValue());
        const interfaces::Query none(std::vector<std::string>{});
        for (const auto& text : { Values(std::string("label")), Values(Values::StringList{ "label" }) })
        {
            for (const auto& refused :
                 { context.write(none, "custom:label", text), context.writeBatch({ { none, "custom:label", text } }) })
            {
                REQUIRE_FALSE(refused.hasValue());
                CHECK_EQ(refused.getError().code, StatusCode::eInvalidArgument);
                CHECK_EQ(refused.getError().message, "Expected 0 values, got 1");
            }
        }
        CHECK_EQ(simulated.access->inputs + simulated.access->batches, 0);
        simulated.state->endExclusiveUse();
    }

    TEST_CASE("A typed batch the run refuses is written again as given, all or none, as a single write is")
    {
        auto authored = makeAuthoredContext(false);
        REQUIRE_UNARY(authored->definePrim("/Dome", "DomeLight").hasValue());
        REQUIRE_UNARY(authored->write(std::string("/Dome"), "purpose", Values(Values::StringList{ "render" })).hasValue());
        REQUIRE_UNARY(authored->finalize().hasValue());
        RunningContext simulated(authored);
        auto& context = *simulated.context;
        auto& access = *simulated.access;
        access.running = true;
        REQUIRE_UNARY(simulated.state->beginExclusiveUse().hasValue());
        const interfaces::Query paths(std::vector<std::string>{ "/Dome" });
        // The light holds `purpose`, perhaps with another type than declared, and lacks `light:materialSyncMode`; a
        // refused typed batch is written again with both columns as given.
        const std::vector<interfaces::AttributeWrite> batch{ { paths, "purpose", Values(Values::StringList{ "guide" }) },
                                                             { paths, "light:materialSyncMode",
                                                               Values(Values::StringList{ "independent" }) } };
        access.batchRefusal = interfaces::Status{ StatusCode::eInvalidArgument, "stored with another type", {} };
        REQUIRE_UNARY(context.writeBatch(batch).hasValue());
        CHECK_EQ(access.batches, 1);
        CHECK_EQ(access.typeNames, std::vector<std::optional<std::string>>{ std::nullopt, std::nullopt });
        // Refused that way too, the batch fails, and nothing is queued.
        access.batchRefusal = interfaces::Status{ StatusCode::eInvalidArgument, "stored with another type", {} };
        access.batchRefusalRepeats = 1;
        CHECK_EQ(getStatusCode(context.writeBatch(batch)), StatusCode::eInvalidArgument);
        CHECK_EQ(access.batches, 1);
        // Another refusal of the typed batch is the batch's failure, without a retry.
        access.batchRefusal = interfaces::Status{ StatusCode::eWriteConflict, "a later write", {} };
        CHECK_EQ(getStatusCode(context.writeBatch(batch)), StatusCode::eWriteConflict);
        CHECK_EQ(access.batches, 1);
        simulated.state->endExclusiveUse();
    }

    TEST_CASE("Text handed to the run has one entry per path, or one string for every path, on every write route")
    {
        auto authored = makeAuthoredContext(false);
        const std::vector<std::string> lights{ "/L1", "/L2", "/L3" };
        for (const auto& light : lights)
        {
            REQUIRE_UNARY(authored->definePrim(light, "DomeLight").hasValue());
        }
        REQUIRE_UNARY(
            authored->write(std::string("/L1"), "light:materialSyncMode", Values(Values::StringList{ "materialsOnly" }))
                .hasValue());
        const std::vector<std::string> xforms{ "/X1", "/X2" };
        for (const auto& xform : xforms)
        {
            REQUIRE_UNARY(authored->definePrim(xform, "Xform").hasValue());
        }
        REQUIRE_UNARY(
            authored
                ->write(std::string("/X1"), "xformOpOrder", Values(Values::NestedStringList{ { "xformOp:translate" } }))
                .hasValue());
        REQUIRE_UNARY(authored->finalize().hasValue());
        RunningContext simulated(authored);
        auto& context = *simulated.context;
        auto& access = *simulated.access;
        access.running = true;
        REQUIRE_UNARY(simulated.state->beginExclusiveUse().hasValue());
        // Two strings for three prims, and one string array for two prims, which a string array never stands for.
        const interfaces::Query three(lights);
        const interfaces::Query two(xforms);
        const Values twoStrings(Values::StringList{ "independent", "independent" });
        const Values oneOrder(Values::NestedStringList{ { "xformOp:translate" } });
        for (const auto& [paths, attribute, values, expected] :
             { std::tuple<interfaces::Query, std::string, Values, std::string>{ three, "light:materialSyncMode",
                                                                                twoStrings, "Expected 3 values, got 2" },
               std::tuple<interfaces::Query, std::string, Values, std::string>{ two, "xformOpOrder", oneOrder,
                                                                                "Expected 2 values, got 1" } })
        {
            CAPTURE(attribute);
            for (const auto& refused :
                 { context.write(paths, attribute, values), context.writeBatch({ { paths, attribute, values } }) })
            {
                REQUIRE_FALSE(refused.hasValue());
                CHECK_EQ(refused.getError().code, StatusCode::eInvalidArgument);
                CHECK_EQ(refused.getError().message, expected);
            }
        }
        CHECK_EQ(access.inputs + access.batches, 0);
        // One string is taken for every prim.
        REQUIRE_UNARY(context
                          .writeBatch({ { three, "light:materialSyncMode", Values(Values::StringList{ "independent" }) },
                                        { three, "label", Values(Values::StringList{ "a" }) } })
                          .hasValue());
        CHECK_EQ(access.batches, 1);
        simulated.state->endExclusiveUse();
    }

    TEST_CASE("A refused typed batch of numbers and text is written again with every column whole, as given")
    {
        auto authored = makeAuthoredContext(false);
        const std::vector<std::string> lights{ "/A", "/B", "/C" };
        for (const auto& light : lights)
        {
            REQUIRE_UNARY(authored->definePrim(light, "DomeLight").hasValue());
        }
        // The first and last prims hold the radius; the middle one lacks it.
        for (const auto* held : { "/A", "/C" })
        {
            REQUIRE_UNARY(
                authored->write(std::string(held), "guideRadius", Values(array::Array(std::vector<float>{ 1.f })))
                    .hasValue());
        }
        REQUIRE_UNARY(authored->finalize().hasValue());
        RunningContext simulated(authored);
        auto& access = *simulated.access;
        access.running = true;
        REQUIRE_UNARY(simulated.state->beginExclusiveUse().hasValue());
        access.batchRefusal = interfaces::Status{ StatusCode::eInvalidArgument, "stored with another type", {} };
        const interfaces::Query paths(lights);
        const Values radii(array::Array(std::vector<float>{ 10.f, 20.f, 30.f }));
        const Values modes(Values::StringList{ "independent", "materialsOnly", "none" });
        REQUIRE_UNARY(simulated.context
                          ->writeBatch({ { paths, "guideRadius", radii }, { paths, "light:materialSyncMode", modes } })
                          .hasValue());
        CHECK_EQ(access.batches, 1);
        REQUIRE_EQ(access.columns.size(), 2u);
        for (const auto& column : access.columns)
        {
            CAPTURE(column.attribute);
            CHECK_EQ(*interfaces::details::QueryAccess::pathList(column.paths), lights);
            CHECK_EQ(column.values.getTypeName(), std::nullopt);
        }
        CHECK_EQ(std::get<array::Array>(access.columns[0].values.getStorage()).flatten().get<std::vector<float>>(),
                 std::vector<float>{ 10.f, 20.f, 30.f });
        CHECK_EQ(std::get<Values::StringList>(access.columns[1].values.getStorage()),
                 Values::StringList{ "independent", "materialsOnly", "none" });
        simulated.state->endExclusiveUse();
    }

    TEST_CASE("A body field's position in a batch is planned over the state of the latest completed time")
    {
        // Two positions per nanosecond, so a time's state is complete only once both are published.
        auto finalized = makeWeightedContext();
        isaacsim::usd::ovstage::definePrim(finalized->getStageId(), "/Plain", "Xform");
        auto created = isaacsim::usd::ovstage::WorldState::create(finalized->getStageId());
        REQUIRE_UNARY(created.hasValue());
        auto state = std::move(created.getValue());
        const auto access = std::make_shared<CountingRunAccess>();
        const int owner = 0;
        auto registered = isaacsim::usd::ovstage::registerRunAccess(*state, access, &owner);
        REQUIRE_UNARY(registered.hasValue());
        auto registration = std::move(registered.getValue());
        // The initial world, before time zero.
        const auto initial = state->getWriteFloor().getValue() + 1;
        const auto timeZero = initial + 1;
        const auto publish = [&](const Paths& paths, std::string_view attribute, const Values& values, uint64_t ordinal)
        {
            REQUIRE_UNARY(state->write(paths, attribute, values, ordinal).hasValue());
            REQUIRE_UNARY(
                state->advanceWriteFloor(ordinal, isaacsim::usd::ovstage::SealedWrites::eWorldStateOnly).hasValue());
        };
        const auto pose = [](float w)
        {
            return Values(array::Array(std::vector<float>{ 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, w })
                              .reshape(array::Shape(std::vector<int64_t>{ 1, 7 })));
        };
        const Values position(
            array::Array(std::vector<float>{ 1.f, 2.f, 3.f }).reshape(array::Shape(std::vector<int64_t>{ 1, 3 })));
        const Values number(array::Array(std::vector<double>{ 1.0 }));
        publish(g_kWorld, "rigid-body:transforms", pose(1.f), initial);
        REQUIRE_UNARY(registration
                          .recordTimeMapping(std::make_shared<const std::vector<isaacsim::usd::ovstage::RunTimeSegment>>(
                              1, isaacsim::usd::ovstage::RunTimeSegment{ 0, static_cast<int64_t>(timeZero), 2 }))
                          .hasValue());
        // A paused batch of a position alone and a plain column is one input; the position is planned into the pose
        // the published state stores.
        const auto batch = [&]
        {
            return finalized->writeBatch({ { interfaces::Query(g_kWorld), "rigid-body:transforms", position },
                                           { interfaces::Query(Paths{ "/Plain" }), "weight", number } });
        };
        const auto plannedPose = [&]
        {
            const auto found =
                std::find_if(access->columns.rbegin(), access->columns.rend(),
                             [](const auto& column) { return column.attribute == "rigid-body:transforms"; });
            REQUIRE(found != access->columns.rend());
            return numbersOf(interfaces::Result<Values>(found->values));
        };
        // Time 4 is complete; time 5 has published its first position only, so time 4 is the latest completed.
        publish(g_kWorld, "rigid-body:transforms", pose(2.f), timeZero + 4 * 2 + 1);
        publish(std::vector<std::string>{ "/Plain" }, "weight", number, timeZero + 5 * 2);
        const auto planned = batch();
        REQUIRE_MESSAGE(planned.hasValue(), (planned ? std::string() : planned.getError().message));
        REQUIRE_EQ(access->batches, 1);
        CHECK_EQ(plannedPose(), std::vector<double>{ 1, 2, 3, 0, 0, 0, 2 });
        // A pose that changed after the latest completed time is no longer held for it, so the plan fails as the
        // owner's does, before anything is queued, rather than planning over the incomplete time.
        publish(std::vector<std::string>{ "/Plain" }, "weight", number, timeZero + 5 * 2 + 1);
        publish(g_kWorld, "rigid-body:transforms", pose(3.f), timeZero + 6 * 2);
        CHECK_EQ(getStatusCode(batch()), StatusCode::eOutOfRange);
        CHECK_EQ(access->batches, 1);
        // Once time 6 is complete, it is planned over.
        publish(std::vector<std::string>{ "/Plain" }, "weight", number, timeZero + 6 * 2 + 1);
        REQUIRE_UNARY(batch().hasValue());
        REQUIRE_EQ(access->batches, 2);
        CHECK_EQ(plannedPose(), std::vector<double>{ 1, 2, 3, 0, 0, 0, 3 });
        // A selection of a prim with a stored pose and one placed by the stage is refused, as the owner's plan refuses
        // it, before anything is queued.
        const auto mixed = finalized->writeBatch(
            { { interfaces::Query(std::vector<std::string>{ "/World", "/Plain" }), "rigid-body:transforms",
                Values(array::Array(std::vector<float>(14, 0.f)).reshape(array::Shape(std::vector<int64_t>{ 2, 7 }))) },
              { interfaces::Query(Paths{ "/Plain" }), "weight", number } });
        CHECK_EQ(getStatusCode(mixed), StatusCode::eNotSupported);
        CHECK_EQ(access->batches, 2);
        registration.reset();
        state.reset();
    }

    TEST_CASE("A published table gives an unauthored schema property its fallback, as a read does")
    {
        auto authored = makeAuthoredContext(false);
        REQUIRE_UNARY(authored->definePrim("/Authored", "DomeLight").hasValue());
        REQUIRE_UNARY(authored->definePrim("/Unauthored", "DomeLight").hasValue());
        // The mesh collision schema declares a text attribute with a fallback, which neither prim authors.
        REQUIRE_UNARY(authored->applyApi("/Authored", "PhysicsMeshCollisionAPI").hasValue());
        REQUIRE_UNARY(authored->applyApi("/Unauthored", "PhysicsMeshCollisionAPI").hasValue());
        REQUIRE_UNARY(
            authored->write(std::string("/Authored"), "guideRadius", Values(array::Array(std::vector<float>{ 4.f })))
                .hasValue());
        REQUIRE_UNARY(authored->finalize().hasValue());
        RunningContext simulated(authored);
        simulated.access->running = true;
        auto& context = *simulated.context;
        const auto numbers = [](const array::Array& row)
        { return row.flatten().toDtype(array::Dtype::Float64()).get<std::vector<double>>(); };
        const auto mixed = context.readAttributes(
            interfaces::Query(std::vector<std::string>{ "/Authored", "/Unauthored" }), { "guideRadius" });
        REQUIRE_MESSAGE(mixed.hasValue(), (mixed ? std::string() : mixed.getError().message));
        const auto& rows = mixed.getValue().columns.front().rows;
        REQUIRE_UNARY(rows[0].has_value());
        REQUIRE_UNARY(rows[1].has_value());
        CHECK_EQ(numbers(*rows[1]), std::vector<double>{ 100000.0 });
        CHECK_EQ(rows[1]->shape().shape(), rows[0]->shape().shape());
        // Alone, the unauthored row has the shape of a scalar row, and the value a read gives.
        const auto alone =
            context.readAttributes(interfaces::Query(std::vector<std::string>{ "/Unauthored" }), { "guideRadius" });
        REQUIRE_MESSAGE(alone.hasValue(), (alone ? std::string() : alone.getError().message));
        REQUIRE_UNARY(alone.getValue().columns.front().rows.front().has_value());
        const auto read = context.read(std::string("/Unauthored"), "guideRadius");
        REQUIRE_UNARY(read.hasValue());
        CHECK_EQ(numbers(*alone.getValue().columns.front().rows.front()),
                 numbers(std::get<array::Array>(read.getValue().getStorage())));
        // A read at a time, a table at a time and a timestamped read, with or without a time, running or not, give the
        // fallback too; it is stamped as a value published before time zero is. A missing prim still fails as absent.
        for (const bool running : { true, false })
        {
            CAPTURE(running);
            simulated.access->running = running;
            const interfaces::Query both(std::vector<std::string>{ "/Authored", "/Unauthored" });
            const auto timed = context.read(both, "guideRadius", RunningContext::s_kPublishedTime);
            REQUIRE_MESSAGE(timed.hasValue(), (timed ? std::string() : timed.getError().message));
            CHECK_EQ(
                numbers(std::get<array::Array>(timed.getValue().getStorage())), std::vector<double>{ 4.0, 100000.0 });
            const auto table = context.readAttributes(both, { "guideRadius" }, RunningContext::s_kPublishedTime);
            REQUIRE_MESSAGE(table.hasValue(), (table ? std::string() : table.getError().message));
            REQUIRE_UNARY(table.getValue().columns.front().rows[1].has_value());
            CHECK_EQ(numbers(*table.getValue().columns.front().rows[1]), std::vector<double>{ 100000.0 });
            // While nothing runs, a table without a time comes from physics and the stage, not the published state.
            const interfaces::Query missing(std::vector<std::string>{ "/Authored", "/Missing" });
            for (const auto time : { running ? std::optional<interfaces::Timestamp>() :
                                               std::optional<interfaces::Timestamp>(RunningContext::s_kPublishedTime),
                                     std::optional<interfaces::Timestamp>(RunningContext::s_kPublishedTime) })
            {
                const auto absent = context.readAttributes(missing, { "guideRadius" }, time);
                REQUIRE_FALSE(absent.hasValue());
                CHECK_MESSAGE(interfaces::details::getAbsence(absent.getError()) == interfaces::details::Absence::ePrim,
                              absent.getError().message);
            }
            // A table of no attribute still reads the prims, so a missing one fails too.
            const auto none = context.readAttributes(missing, {}, RunningContext::s_kPublishedTime);
            REQUIRE_FALSE(none.hasValue());
            CHECK_MESSAGE(interfaces::details::getAbsence(none.getError()) == interfaces::details::Absence::ePrim,
                          none.getError().message);
            // A table holds numbers only, so an unauthored text attribute is refused as an authored one is.
            CHECK_EQ(getStatusCode(
                         context.readAttributes(both, { "physics:approximation" }, RunningContext::s_kPublishedTime)),
                     StatusCode::eNotSupported);
            REQUIRE_UNARY(context.read(both, "physics:approximation", RunningContext::s_kPublishedTime).hasValue());
        }
        // A fallback is stamped zero beside the publication time of an authored value, whatever the order of the paths
        // and also for a repeated path.
        simulated.publish(Paths{ "/Authored" }, "guideRadius", Values(array::Array(std::vector<float>{ 5.f })),
                          RunningContext::s_kPublishedTime + 1);
        simulated.access->running = true;
        const interfaces::Query fallbackFirst(std::vector<std::string>{ "/Unauthored", "/Authored", "/Unauthored" });
        for (const auto time : { std::optional<interfaces::Timestamp>(),
                                 std::optional<interfaces::Timestamp>(RunningContext::s_kPublishedTime + 1) })
        {
            const auto stamped = context.readWithTimestamps(fallbackFirst, "guideRadius", time);
            REQUIRE_MESSAGE(stamped.hasValue(), (stamped ? std::string() : stamped.getError().message));
            CHECK_EQ(numbers(std::get<array::Array>(stamped.getValue().values.getStorage())),
                     std::vector<double>{ 100000.0, 5.0, 100000.0 });
            CHECK_EQ(stamped.getValue().timestamps,
                     std::vector<interfaces::Timestamp>{ 0, RunningContext::s_kPublishedTime + 1, 0 });
        }
    }

    TEST_CASE("A lone prim reads its published fallback as among other prims, and its absence as World State reports it")
    {
        auto authored = makeAuthoredContext(false);
        REQUIRE_UNARY(authored->definePrim("/Authored", "DomeLight").hasValue());
        REQUIRE_UNARY(authored->definePrim("/Unauthored", "DomeLight").hasValue());
        REQUIRE_UNARY(
            authored->write(std::string("/Authored"), "guideRadius", Values(array::Array(std::vector<float>{ 4.f })))
                .hasValue());
        REQUIRE_UNARY(authored->finalize().hasValue());
        RunningContext simulated(authored);
        auto& context = *simulated.context;
        const auto numbers = [](const Values& values)
        {
            return std::get<array::Array>(values.getStorage())
                .flatten()
                .toDtype(array::Dtype::Float64())
                .get<std::vector<double>>();
        };
        const interfaces::Query lone(std::vector<std::string>{ "/Unauthored" });
        const interfaces::Query pair(std::vector<std::string>{ "/Authored", "/Unauthored" });
        // Running without a time, and at a time running or not, the context reads the published state.
        for (const auto& [running, time] :
             { std::pair<bool, std::optional<interfaces::Timestamp>>{ true, std::nullopt },
               std::pair<bool, std::optional<interfaces::Timestamp>>{ true, RunningContext::s_kPublishedTime },
               std::pair<bool, std::optional<interfaces::Timestamp>>{ false, RunningContext::s_kPublishedTime } })
        {
            CAPTURE(running);
            CAPTURE(time.has_value());
            simulated.access->running = running;
            REQUIRE_UNARY(simulated.readsPublished(time));
            const auto both = context.read(pair, "guideRadius", time);
            REQUIRE_MESSAGE(both.hasValue(), (both ? std::string() : both.getError().message));
            CHECK_EQ(numbers(both.getValue()), std::vector<double>{ 4.0, 100000.0 });
            const auto alone = context.read(lone, "guideRadius", time);
            REQUIRE_MESSAGE(alone.hasValue(), (alone ? std::string() : alone.getError().message));
            CHECK_EQ(numbers(alone.getValue()), std::vector<double>{ 100000.0 });
            CHECK_EQ(std::get<array::Array>(alone.getValue().getStorage()).shape().shape(), std::vector<int64_t>{ 1, 1 });
            CHECK_EQ(alone.getValue().getTypeName(), both.getValue().getTypeName());
            const auto stamped = context.readWithTimestamps(lone, "guideRadius", time);
            REQUIRE_MESSAGE(stamped.hasValue(), (stamped ? std::string() : stamped.getError().message));
            CHECK_EQ(numbers(stamped.getValue().values), std::vector<double>{ 100000.0 });
            CHECK_EQ(stamped.getValue().values.getTypeName(), both.getValue().getTypeName());
            CHECK_EQ(stamped.getValue().timestamps, std::vector<interfaces::Timestamp>{ 0 });
            // An attribute that no schema declares, and a missing prim, fail as World State's own read fails.
            const auto ordinal = simulated.timeZeroOrdinal + static_cast<uint64_t>(RunningContext::s_kPublishedTime);
            for (const auto& [path, attribute] : { std::pair<std::string, std::string>{ "/Authored", "missing" },
                                                   std::pair<std::string, std::string>{ "/Missing", "guideRadius" } })
            {
                CAPTURE(path);
                const interfaces::Query prim(std::vector<std::string>{ path });
                const auto stored = simulated.state->read(prim, attribute, ordinal);
                const auto read = context.read(prim, attribute, time);
                const auto stampedRead = context.readWithTimestamps(prim, attribute, time);
                REQUIRE_FALSE(stored.hasValue());
                REQUIRE_FALSE(read.hasValue());
                REQUIRE_FALSE(stampedRead.hasValue());
                REQUIRE_UNARY(interfaces::details::isAbsent(stored.getError()));
                for (const auto* failure : { &read.getError(), &stampedRead.getError() })
                {
                    CHECK_EQ(failure->code, stored.getError().code);
                    CHECK_EQ(failure->message, stored.getError().message);
                    CHECK_EQ(
                        interfaces::details::getAbsence(*failure), interfaces::details::getAbsence(stored.getError()));
                }
            }
        }
    }

    TEST_CASE("Only the progression protocol's names of the simulation's root skip the published route's refusals")
    {
        RunningContext simulated;
        simulated.access->running = true;
        auto& context = *simulated.context;
        const interfaces::Query root(std::string("/__sp"));
        CHECK_UNARY(refusedRunning(context.read(root, "physics-entity-types")));
        CHECK_EQ(getStatusCode(context.read(root, "xform:local:translation")), StatusCode::eNotSupported);
        const auto roleCount = context.read(root, "__sp:roleCount");
        REQUIRE_MESSAGE(roleCount.hasValue(), (roleCount ? std::string() : roleCount.getError().message));
    }

    TEST_CASE("A query that the stage resolves itself cannot select from the published state")
    {
        RunningContext simulated;
        auto& context = *simulated.context;
        // The stage selects every Xformable prim for a generated transform, every body for a mass field, and every
        // articulation root for an articulation attribute; World State would test a stored attribute of that name.
        for (const auto* name : { "xform:local:translation", "rigid-body:masses", "articulation:dof-names" })
        {
            CAPTURE(name);
            interfaces::Query resolved;
            resolved.has(name);
            for (const bool running : { true, false })
            {
                CAPTURE(running);
                simulated.access->running = running;
                const auto time = running ? std::optional<interfaces::Timestamp>() :
                                            std::optional<interfaces::Timestamp>(RunningContext::s_kPublishedTime);
                CHECK_EQ(getStatusCode(context.read(resolved, "weight", time)), StatusCode::eNotSupported);
                CHECK_EQ(getStatusCode(context.readAttributes(resolved, { "weight" }, time)), StatusCode::eNotSupported);
                CHECK_EQ(getStatusCode(context.readWithTimestamps(resolved, "weight", time)), StatusCode::eNotSupported);
            }
        }
        // A predicate on a stored attribute selects from the published state.
        simulated.access->running = true;
        interfaces::Query stored;
        stored.has("weight");
        const auto weight = context.read(stored, "weight");
        REQUIRE_MESSAGE(weight.hasValue(), (weight ? std::string() : weight.getError().message));
        // A selection of no prim reads an empty string list, as a read of the stage gives.
        interfaces::Query nothing;
        nothing.has("no-such-attribute");
        const auto empty = context.read(nothing, "weight");
        REQUIRE_MESSAGE(empty.hasValue(), (empty ? std::string() : empty.getError().message));
        CHECK_EQ(std::get<Values::StringList>(empty.getValue().getStorage()), Values::StringList{});
        const auto stamped = context.readWithTimestamps(nothing, "weight");
        REQUIRE_MESSAGE(stamped.hasValue(), (stamped ? std::string() : stamped.getError().message));
        CHECK_EQ(std::get<Values::StringList>(stamped.getValue().values.getStorage()), Values::StringList{});
        CHECK_UNARY(stamped.getValue().timestamps.empty());
    }

    TEST_CASE("Numbers handed to a run need one row per path, also when they count as many as the prims")
    {
        auto authored = makeAuthoredContext(false);
        const std::vector<std::string> prims{ "/A", "/B", "/C" };
        for (const auto& prim : prims)
        {
            REQUIRE_UNARY(authored->definePrim(prim, "Xform").hasValue());
            REQUIRE_UNARY(authored->createPrimAttribute(prim, "offset", "float3").hasValue());
            REQUIRE_UNARY(authored->createPrimAttribute(prim, "weight", "float").hasValue());
            REQUIRE_UNARY(authored->createPrimAttribute(prim, "weights", "float[]").hasValue());
            REQUIRE_UNARY(authored
                              ->write(prim, "offset",
                                      Values(array::Array(std::vector<float>{ 0.f, 0.f, 0.f })
                                                 .reshape(array::Shape(std::vector<int64_t>{ 1, 3 }))))
                              .hasValue());
            REQUIRE_UNARY(authored->write(prim, "weight", Values(array::Array(std::vector<float>{ 0.f }))).hasValue());
            // As many array elements as prims, which a row per prim must not be mistaken for.
            REQUIRE_UNARY(authored
                              ->write(prim, "weights",
                                      Values(array::Array(std::vector<float>{ 0.f, 0.f, 0.f })
                                                 .reshape(array::Shape(std::vector<int64_t>{ 1, 3 }))))
                              .hasValue());
        }
        REQUIRE_UNARY(authored->finalize().hasValue());
        // Declared on the simulated stage, but holding no value until it is written.
        for (const auto& prim : prims)
        {
            REQUIRE_UNARY(isaacsim::usd::ovstage::createPrimAttribute(authored->getStageId(), prim, "pending", "float3"));
        }
        RunningContext simulated(authored);
        auto& context = *simulated.context;
        auto& access = *simulated.access;
        access.running = true;
        REQUIRE_UNARY(simulated.state->beginExclusiveUse().hasValue());
        const interfaces::Query paths(prims);
        // Three numbers for three prims are one float3, which the run would repeat for every prim, not one per prim, in
        // any shape, and also for a vector the prims declare without a value yet.
        const Values flat(array::Array(std::vector<float>{ 1.f, 2.f, 3.f }));
        const Values column(
            array::Array(std::vector<float>{ 1.f, 2.f, 3.f }).reshape(array::Shape(std::vector<int64_t>{ 3, 1 })));
        for (const auto& [selection, attribute] : { std::pair<interfaces::Query, std::string>{ paths, "offset" },
                                                    std::pair<interfaces::Query, std::string>{ paths, "pending" } })
        {
            for (const auto* numbers : { &flat, &column })
            {
                CAPTURE(attribute);
                for (const auto& refused : { context.write(selection, attribute, *numbers),
                                             context.writeBatch({ { selection, attribute, *numbers } }) })
                {
                    REQUIRE_FALSE(refused.hasValue());
                    CHECK_EQ(refused.getError().code, StatusCode::eInvalidArgument);
                    CHECK_NE(refused.getError().message.find("not broadcast"), std::string::npos);
                }
            }
        }
        CHECK_EQ(access.inputs + access.batches, 0);
        // One row per prim is taken, as are three numbers for the three scalars of a float.
        const Values rows(array::Array(std::vector<float>{ 1.f, 2.f, 3.f, 4.f, 5.f, 6.f, 7.f, 8.f, 9.f })
                              .reshape(array::Shape(std::vector<int64_t>{ 3, 3 })));
        REQUIRE_UNARY(context.writeBatch({ { paths, "offset", rows } }).hasValue());
        // Three numbers for three prims are a row each, of a float or of a float array, on every route.
        for (const auto* attribute : { "weight", "weights" })
        {
            CAPTURE(attribute);
            CHECK_UNARY(context.write(paths, attribute, flat).hasValue());
            CHECK_UNARY(context.writeBatch({ { paths, attribute, flat } }).hasValue());
        }
        // A batch of one write is that write.
        CHECK_EQ(access.batches, 0);
        CHECK_EQ(access.inputs, 5);
        simulated.state->endExclusiveUse();
    }

    TEST_CASE("A typeless prim with applied schemas is classified by them, as a typed one is")
    {
        MockEngine engine;
        registration::TensorRegistry::getInstance().registerEntityTypeResolver(
            g_kEngine, [](const std::vector<std::string>&) { return std::vector<std::string>{}; }, {},
            { { "rigid-body", { "PhysicsRigidBodyAPI" } } });
        auto authored = makeAuthoredContext(false);
        for (const auto* path : { "/Body", "/Plain" })
        {
            REQUIRE_UNARY(authored->definePrim(path, "").hasValue());
            REQUIRE_UNARY(authored->createPrimAttribute(path, "velocities", "double").hasValue());
            REQUIRE_UNARY(
                authored->write(std::string(path), "velocities", Values(array::Array(std::vector<double>{ 2.0 })))
                    .hasValue());
        }
        REQUIRE_UNARY(authored->applyApi("/Body", "PhysicsRigidBodyAPI").hasValue());
        REQUIRE_UNARY(authored->finalize().hasValue());
        RunningContext simulated(authored);
        simulated.access->running = true;
        auto& context = *simulated.context;
        // The mock engine's rigid bodies list `velocities`, so a typeless rigid body's is engine data; a typeless prim
        // without the schema holds its own.
        CHECK_UNARY(refusedRunning(context.read(std::string("/Body"), "velocities")));
        CHECK_UNARY(refusedRunning(
            context.read(interfaces::Query(std::vector<std::string>{ "/Plain", "/Body" }), "velocities")));
        const auto plain = context.read(std::string("/Plain"), "velocities");
        REQUIRE_MESSAGE(plain.hasValue(), (plain ? std::string() : plain.getError().message));
        // A missing prim fails as absent, wherever it is listed, also after a typeless prim the stage lists without a
        // type, and at a published time.
        for (const auto& selection : std::vector<std::vector<std::string>>{
                 { "/Plain", "/Missing" }, { "/Missing", "/Plain" }, { "/Body", "/Missing" } })
        {
            for (const auto time : { std::optional<interfaces::Timestamp>(),
                                     std::optional<interfaces::Timestamp>(RunningContext::s_kPublishedTime) })
            {
                CAPTURE(selection.front());
                const auto missing = context.read(interfaces::Query(selection), "velocities", time);
                REQUIRE_FALSE(missing.hasValue());
                CHECK_EQ(interfaces::details::getAbsence(missing.getError()), interfaces::details::Absence::ePrim);
            }
        }
    }

    TEST_CASE("A held unscoped name is engine data only on entities whose catalog lists it")
    {
        MockEngine engine;
        // The mock engine also simulates volume deformable bodies, whose catalog lists "velocities".
        struct DeformableBodies
        {
            DeformableBodies()
            {
                auto& registry = registration::TensorRegistry::getInstance();
                registry.registerEntity(
                    g_kEngine, "volume-deformable-body",
                    [](const std::vector<std::string>& paths, const std::optional<registration::EntityOptions>&)
                    { return std::make_shared<MockBodyView>(paths); },
                    std::unordered_set<std::string>{ "velocities" });
                registry.registerEntityTypeResolver(
                    g_kEngine, [](const std::vector<std::string>&) { return std::vector<std::string>{}; }, {},
                    { { "volume-deformable-body",
                        { "OmniPhysicsDeformableBodyAPI", "OmniPhysicsVolumeDeformableSimAPI" } } });
            }

            ~DeformableBodies()
            {
                registration::TensorRegistry::getInstance().unregisterEntity(g_kEngine, "volume-deformable-body");
                MockEngine::registerResolver();
            }

            DeformableBodies(const DeformableBodies&) = delete;
            DeformableBodies& operator=(const DeformableBodies&) = delete;
        } deformableBodies;
        const interfaces::SerializedUsd layer{
            ISAACSIM_TEST_STAGE_HEADER
            R"(def Xform "Body" (prepend apiSchemas = ["OmniPhysicsDeformableBodyAPI", "OmniPhysicsVolumeDeformableSimAPI"])
{
    custom float[] velocities = [1]
}
def Xform "SimOnly" (prepend apiSchemas = ["OmniPhysicsVolumeDeformableSimAPI"])
{
    custom float[] velocities = [1]
}
def Xform "Bare"
{
}
)",
            std::nullopt
        };
        auto authored = makeLocalContext();
        REQUIRE_UNARY(authored->create(layer).hasValue());
        REQUIRE_UNARY(authored->finalize().hasValue());
        RunningContext simulated(authored);
        auto& context = *simulated.context;
        simulated.access->running = true;
        REQUIRE_UNARY(simulated.state->beginExclusiveUse().hasValue());
        const auto velocities = Values(array::Array(std::vector<float>{ 2.f }));
        // The deformable body's catalog lists the name, so its held attribute is the engine's, alone or with another
        // prim.
        for (const auto& prims : { std::vector<std::string>{ "/Body" }, std::vector<std::string>{ "/SimOnly", "/Body" } })
        {
            CHECK_UNARY(refusedRunning(context.read(interfaces::Query(prims), "velocities")));
            CHECK_UNARY(refusedRunning(context.write(interfaces::Query(prims), "velocities", velocities)));
        }
        // Without the deformable body schema the prim is no such entity, and its held attribute is the stage's.
        const interfaces::Query simOnly(std::vector<std::string>{ "/SimOnly" });
        const auto held = context.read(simOnly, "velocities");
        REQUIRE_MESSAGE(held.hasValue(), (held ? std::string() : held.getError().message));
        CHECK_EQ(std::get<array::Array>(held.getValue().getStorage()).flatten().get<std::vector<float>>(),
                 std::vector<float>{ 1.f });
        REQUIRE_UNARY(context.write(simOnly, "velocities", velocities).hasValue());
        // A prim that neither declares nor holds the name has it as engine data.
        const interfaces::Query bare(std::vector<std::string>{ "/Bare" });
        CHECK_UNARY(refusedRunning(context.read(bare, "velocities")));
        // A failed read of the selection is the call's failure, not a refusal: a missing prim, or a time beyond what
        // was published; a selection of no prim refuses nothing.
        const auto missing = context.read(interfaces::Query(std::vector<std::string>{ "/Missing" }), "velocities");
        REQUIRE_FALSE(missing.hasValue());
        CHECK_UNARY(interfaces::details::isAbsent(missing.getError()));
        CHECK_EQ(getStatusCode(context.read(simOnly, "velocities", RunningContext::s_kPublishedTime + 1)),
                 StatusCode::eOutOfRange);
        interfaces::Query none;
        none.has("no-such-attribute");
        CHECK_UNARY_FALSE(refusedRunning(context.read(none, "velocities")));
        simulated.state->endExclusiveUse();
    }

    TEST_CASE("A parent of an articulation root keeps a held name its catalog lists, as physics serves only the root")
    {
        MockEngine engine;
        struct Articulations
        {
            Articulations()
            {
                auto& registry = registration::TensorRegistry::getInstance();
                registry.registerEntity(
                    g_kEngine, "articulation",
                    [](const std::vector<std::string>& paths, const std::optional<registration::EntityOptions>&)
                    { return std::make_shared<MockBodyView>(paths); },
                    std::unordered_set<std::string>{ "velocities" });
                registry.registerEntityTypeResolver(
                    g_kEngine, [](const std::vector<std::string>&) { return std::vector<std::string>{}; }, {},
                    { { "articulation", { "PhysicsArticulationRootAPI" } } });
            }

            ~Articulations()
            {
                registration::TensorRegistry::getInstance().unregisterEntity(g_kEngine, "articulation");
                MockEngine::registerResolver();
            }

            Articulations(const Articulations&) = delete;
            Articulations& operator=(const Articulations&) = delete;
        } articulations;
        const interfaces::SerializedUsd layer{ ISAACSIM_TEST_STAGE_HEADER R"(def Xform "Rig"
{
    custom float[] velocities = [1]
    def Xform "Root" (prepend apiSchemas = ["PhysicsArticulationRootAPI"])
    {
        custom float[] velocities = [2]
    }
}
)",
                                               std::nullopt };
        auto authored = makeLocalContext();
        REQUIRE_UNARY(authored->create(layer).hasValue());
        REQUIRE_UNARY(authored->finalize().hasValue());
        RunningContext simulated(authored);
        auto& context = *simulated.context;
        simulated.access->running = true;
        // An articulation view serves the root's path only, so the parent's held attribute is the stage's, during a run
        // and at a published time, while the root's is the engine's.
        const interfaces::Query rig(std::vector<std::string>{ "/Rig" });
        for (const auto time : { std::optional<interfaces::Timestamp>(),
                                 std::optional<interfaces::Timestamp>(RunningContext::s_kPublishedTime) })
        {
            const auto held = context.read(rig, "velocities", time);
            REQUIRE_MESSAGE(held.hasValue(), (held ? std::string() : held.getError().message));
            CHECK_EQ(std::get<array::Array>(held.getValue().getStorage()).flatten().get<std::vector<float>>(),
                     std::vector<float>{ 1.f });
        }
        CHECK_UNARY(
            refusedRunning(context.read(interfaces::Query(std::vector<std::string>{ "/Rig/Root" }), "velocities")));
    }

    TEST_CASE("An unscoped name's owner agrees on the published and the live stage with a check of each prim")
    {
        MockEngine engine;
        struct Bodies
        {
            Bodies()
            {
                auto& registry = registration::TensorRegistry::getInstance();
                registry.registerEntity(
                    g_kEngine, "volume-deformable-body",
                    [](const std::vector<std::string>& paths, const std::optional<registration::EntityOptions>&)
                    { return std::make_shared<MockBodyView>(paths); },
                    std::unordered_set<std::string>{ "velocities", "accelerations" });
                registry.registerEntity(
                    g_kEngine, "articulation",
                    [](const std::vector<std::string>& paths, const std::optional<registration::EntityOptions>&)
                    { return std::make_shared<MockBodyView>(paths); },
                    std::unordered_set<std::string>{ "velocities" });
                registry.registerEntityTypeResolver(
                    g_kEngine, [](const std::vector<std::string>&) { return std::vector<std::string>{}; }, {},
                    { { "volume-deformable-body", { "OmniPhysicsDeformableBodyAPI", "OmniPhysicsVolumeDeformableSimAPI" } },
                      { "articulation", { "PhysicsArticulationRootAPI" } } });
            }

            ~Bodies()
            {
                registration::TensorRegistry::getInstance().unregisterEntity(g_kEngine, "volume-deformable-body");
                registration::TensorRegistry::getInstance().unregisterEntity(g_kEngine, "articulation");
                MockEngine::registerResolver();
            }

            Bodies(const Bodies&) = delete;
            Bodies& operator=(const Bodies&) = delete;
        } bodies;
        // Each prim: an entity whose catalog lists both names, points that declare "velocities" and "accelerations",
        // Xforms that hold one, both or neither, and articulations, whose catalog lists only "velocities": roots, and
        // parents of one or two roots, which are no articulation.
        const interfaces::SerializedUsd layer{
            ISAACSIM_TEST_STAGE_HEADER
            R"(def Xform "Body" (prepend apiSchemas = ["OmniPhysicsDeformableBodyAPI", "OmniPhysicsVolumeDeformableSimAPI"])
{
    custom float[] velocities = [1]
}
def Xform "Rig"
{
    custom float[] velocities = [1]
    custom float[] accelerations = [1]
    def Xform "Frame"
    {
        def Xform "Root" (prepend apiSchemas = ["PhysicsArticulationRootAPI"])
        {
            custom float[] velocities = [1]
            custom float[] accelerations = [1]
        }
    }
}
def Xform "Pair"
{
    custom float[] velocities = [1]
    def Xform "First" (prepend apiSchemas = ["PhysicsArticulationRootAPI"])
    {
    }
    def Xform "Second" (prepend apiSchemas = ["PhysicsArticulationRootAPI"])
    {
    }
}
def Points "Points"
{
}
def Xform "HoldsVelocities"
{
    custom float[] velocities = [1]
}
def Xform "HoldsBoth"
{
    custom float[] velocities = [1]
    custom float[] accelerations = [1]
}
def Xform "Bare"
{
}
)",
            std::nullopt
        };
        auto authored = makeLocalContext();
        REQUIRE_UNARY(authored->create(layer).hasValue());
        REQUIRE_UNARY(authored->finalize().hasValue());
        RunningContext simulated(authored);
        auto& context = *simulated.context;
        simulated.access->running = true;
        REQUIRE_UNARY(simulated.state->beginExclusiveUse().hasValue());
        // Whether each prim has a name as a stage attribute, prim by prim.
        const std::map<std::string, std::set<std::string>> stageNames{
            { "/Body", {} },
            { "/Points", { "velocities", "accelerations" } },
            { "/HoldsVelocities", { "velocities" } },
            { "/HoldsBoth", { "velocities", "accelerations" } },
            { "/Bare", {} },
            { "/Rig", { "velocities", "accelerations" } },
            { "/Rig/Frame", {} },
            { "/Rig/Frame/Root", { "accelerations" } },
            { "/Pair", { "velocities" } },
            { "/Pair/First", {} },
        };
        std::vector<std::string> prims;
        for (const auto& entry : stageNames)
        {
            prims.push_back(entry.first);
        }
        std::mt19937 random(20261128);
        for (int trial = 0; trial < 200; ++trial)
        {
            std::shuffle(prims.begin(), prims.end(), random);
            const std::vector<std::string> selected(prims.begin(), prims.begin() + 1 + random() % prims.size());
            const std::string name = random() % 2 ? "velocities" : "accelerations";
            CAPTURE(trial);
            CAPTURE(name);
            const bool engineData =
                std::any_of(selected.begin(), selected.end(),
                            [&](const std::string& prim) { return stageNames.at(prim).count(name) == 0; });
            const interfaces::Query paths(selected);
            const auto read = context.read(paths, name);
            const auto queued = simulated.access->writes.size();
            const auto written = context.write(
                paths, name,
                Values(array::Array(std::vector<std::vector<float>>(selected.size(), std::vector<float>{ 2.f }))));
            if (engineData)
            {
                CHECK_UNARY(refusedRunning(read));
                CHECK_UNARY(refusedRunning(written));
                CHECK_EQ(simulated.access->writes.size(), queued);
                continue;
            }
            // Stage data is served and queued as input, never refused for another reason. The points declare both names
            // without a value or fallback, so a selection with them reads as absent.
            if (std::find(selected.begin(), selected.end(), "/Points") != selected.end())
            {
                REQUIRE_FALSE(read.hasValue());
                CHECK_UNARY(interfaces::details::isAbsent(read.getError()));
                CHECK_UNARY_FALSE(refusedRunning(written));
                continue;
            }
            CHECK_MESSAGE(read.hasValue(), (read ? std::string() : read.getError().message));
            CHECK_MESSAGE(written.hasValue(), (written ? std::string() : written.getError().message));
            CHECK_EQ(simulated.access->writes.size(), queued + 1);
        }
        simulated.state->endExclusiveUse();
    }

    TEST_CASE("A read during a run gives what a read while nothing runs gives, once published")
    {
        RunningContext simulated(makeWeightedContext());
        auto& context = *simulated.context;
        auto& access = *simulated.access;
        REQUIRE_UNARY(context.definePrim(std::string("/World/Child"), "Xform").hasValue());
        const std::vector<std::vector<std::string>> selections{ { "/World" },
                                                                { "/World/Child", "/World" },
                                                                { "/World", "/World/Child", "/World" } };
        std::vector<interfaces::Query> queries;
        for (const auto& selection : selections)
        {
            queries.emplace_back(selection);
        }
        interfaces::Query typed;
        typed.in("usd-prim-type", { "Xform" });
        queries.push_back(typed);
        const auto outcome = [&](const interfaces::Query& paths, const std::string& attribute)
        {
            const auto read = context.read(paths, attribute);
            if (!read)
            {
                return std::make_tuple(
                    std::optional<StatusCode>(read.getError().code), std::vector<int64_t>{}, std::string());
            }
            const auto& storage = read.getValue().getStorage();
            if (const auto* numbers = std::get_if<array::Array>(&storage))
            {
                std::string text;
                for (const auto number : numbers->flatten().toDtype(array::Dtype::Float64()).get<std::vector<double>>())
                {
                    text += std::to_string(number) + ",";
                }
                return std::make_tuple(std::optional<StatusCode>(), numbers->shape().shape(), text);
            }
            std::string text;
            for (const auto& entry : std::get<Values::StringList>(storage))
            {
                text += entry + ",";
            }
            return std::make_tuple(std::optional<StatusCode>(), std::vector<int64_t>{}, text);
        };
        for (const auto& paths : queries)
        {
            for (const std::string attribute : { "weight", "visibility", "usd-path", "usd-prim-type", "purpose" })
            {
                CAPTURE(attribute);
                access.running = false;
                const auto direct = outcome(paths, attribute);
                access.running = true;
                CHECK_EQ(outcome(paths, attribute), direct);
            }
        }
    }
}

namespace
{

namespace calls = isaacsim::common::exceptions::details;

/** @brief An access as a run's own, for comparison with servedRun(). */
const void* runOf(const isaacsim::usd::ovstage::IRunAccess& access)
{
    return &access;
}

/** @brief A context as a call scope names the provider a call was issued to. */
const void* providerOf(const LocalContext& context)
{
    return static_cast<const interfaces::details::IRunBoundData*>(&context);
}

/** @brief Run access that implements nothing beyond leases, as a simulation that does not tell when it retires. */
struct PlainRunAccess final : isaacsim::usd::ovstage::IRunAccess
{
    interfaces::Result<void> writeInput(const interfaces::Query& /*paths*/,
                                        std::string_view /*attribute*/,
                                        const Values& /*values*/,
                                        std::optional<interfaces::Timestamp> /*time*/) override
    {
        return {};
    }

    interfaces::Result<void> writeInputBatch(const std::vector<interfaces::AttributeWrite>& /*batch*/,
                                             std::optional<interfaces::Timestamp> /*time*/) override
    {
        return {};
    }

    interfaces::Result<isaacsim::usd::ovstage::RunLease> acquire() override
    {
        return isaacsim::usd::ovstage::RunLease(nullptr, false);
    }
};

/** @brief Whether a call was refused for a retired run: PRECONDITION_FAILED with its detail. */
template <class Value>
bool refusedRetired(const interfaces::Result<Value>& result)
{
    return !result && result.getError().code == StatusCode::ePreconditionFailed &&
           interfaces::details::isRunRetired(result.getError());
}

/** @brief The failure of a call, or no value if it succeeded. */
template <class Value>
std::optional<interfaces::Status> failureOf(const interfaces::Result<Value>& result)
{
    return result ? std::nullopt : std::optional<interfaces::Status>(result.getError());
}

/** @brief Whether a failure carries the `unpublished` detail, set to true. */
template <class Value>
bool markedUnpublished(const interfaces::Result<Value>& result)
{
    REQUIRE_FALSE(result.hasValue());
    const auto detail = result.getError().details.find("unpublished");
    return detail != result.getError().details.end() && detail->second == interfaces::DetailValue(true);
}

/** @brief The numbers of one table row, flattened. */
std::vector<double> rowNumbers(const interfaces::AttributeTable& table, size_t column, size_t row)
{
    REQUIRE(column < table.columns.size());
    REQUIRE(row < table.columns[column].rows.size());
    REQUIRE_UNARY(table.columns[column].rows[row].has_value());
    return table.columns[column].rows[row]->toDtype(array::Dtype::Float64()).flatten().get<std::vector<double>>();
}

using Access = details::StageTableAccess;
using TableResult = interfaces::Result<interfaces::AttributeTable>;

/** @brief The bytes of a row, compacted on the CPU. */
std::vector<std::byte> bytesOf(const array::Array& row)
{
    const auto host = row.toDevice(array::Device::Cpu(), true).copy();
    const auto* data = static_cast<const std::byte*>(host.data());
    return std::vector<std::byte>(data, data + host.nbytes());
}

/** @brief A table result in words, to report one that differs. */
std::string describe(const TableResult& result)
{
    if (!result)
    {
        return "failure " + std::to_string(static_cast<int>(result.getError().code)) + ": " + result.getError().message;
    }
    std::string text = "table of " + std::to_string(result.getValue().paths.size()) + " prims:";
    for (const auto& column : result.getValue().columns)
    {
        text += " " + column.attribute + "(" + column.typeName.value_or("-") + ")";
    }
    return text;
}

/**
 * @brief Checks that two table results are the same: a failure's code, message and details, or a table's prims, time
 * and columns, with each row's presence, element type, shape, device and bytes.
 */
void checkSameResult(const TableResult& actual, const TableResult& expected)
{
    INFO("actual: ", describe(actual), "; expected: ", describe(expected));
    REQUIRE_EQ(actual.hasValue(), expected.hasValue());
    if (!expected)
    {
        CHECK_EQ(actual.getError().code, expected.getError().code);
        CHECK_EQ(actual.getError().message, expected.getError().message);
        CHECK_UNARY(actual.getError().details == expected.getError().details);
        return;
    }
    const auto& got = actual.getValue();
    const auto& want = expected.getValue();
    CHECK_EQ(got.paths, want.paths);
    CHECK_EQ(got.time, want.time);
    REQUIRE_EQ(got.columns.size(), want.columns.size());
    for (size_t column = 0; column < want.columns.size(); ++column)
    {
        const auto& rows = got.columns[column];
        const auto& expectedRows = want.columns[column];
        CAPTURE(expectedRows.attribute);
        CHECK_EQ(rows.attribute, expectedRows.attribute);
        CHECK_EQ(rows.typeName.value_or("<none>"), expectedRows.typeName.value_or("<none>"));
        REQUIRE_EQ(rows.rows.size(), expectedRows.rows.size());
        for (size_t row = 0; row < expectedRows.rows.size(); ++row)
        {
            CAPTURE(row);
            REQUIRE_EQ(rows.rows[row].has_value(), expectedRows.rows[row].has_value());
            if (expectedRows.rows[row])
            {
                CHECK_EQ(rows.rows[row]->dtype(), expectedRows.rows[row]->dtype());
                CHECK_EQ(rows.rows[row]->shape().shape(), expectedRows.rows[row]->shape().shape());
                CHECK_EQ(rows.rows[row]->device(), expectedRows.rows[row]->device());
                CHECK_UNARY(bytesOf(*rows.rows[row]) == bytesOf(*expectedRows.rows[row]));
            }
        }
    }
}

/** @brief Which way a table request took after the checks before its columns. */
enum class TableWay
{
    eServed, ///< The stored read served it.
    eComposed, ///< The column reads composed it.
    eUnprepared, ///< It failed, or is physics', before its columns.
};

/**
 * @brief Runs a table request after one prologue both ways, the stored read and the column reads, and checks that a
 * served table is the composed one and, if asked, that readAttributes() gives the composed result.
 * @param[in] publicRead Whether to compare readAttributes() too: not where physics refuses the batch before the stage
 * composes it, as while a batch holds the engine.
 * @return The way the request takes.
 */
TableWay checkAgainstComposition(const LocalContext& context,
                                 const interfaces::Query& paths,
                                 const std::vector<std::string>& attributes,
                                 bool publicRead = true)
{
    const auto prepared = Access::prepare(context, paths, attributes);
    if (!prepared || !*prepared)
    {
        return TableWay::eUnprepared;
    }
    const auto served = Access::serve(context, paths, attributes, prepared->getValue());
    const auto composed = Access::compose(context, paths, attributes, prepared->getValue());
    if (served)
    {
        checkSameResult(TableResult(*served), composed);
    }
    if (publicRead)
    {
        checkSameResult(context.readAttributes(paths, attributes), composed);
    }
    return served ? TableWay::eServed : TableWay::eComposed;
}

/** @brief Opens an OVStage stage from USDA text, which closeStage() closes. */
int64_t importStage(const std::string& usda)
{
    const int64_t stageId = isaacsim::usd::ovstage::importStageFromString(usda);
    REQUIRE_MESSAGE(stageId >= 0, usda);
    return stageId;
}

/** @brief Closes a stage that importStage() opened when it goes out of scope, after the contexts that borrow it. */
struct ImportedStage
{
    explicit ImportedStage(const std::string& usda) : stageId(importStage(usda))
    {
    }

    ~ImportedStage()
    {
        isaacsim::usd::ovstage::closeStage(stageId);
    }

    ImportedStage(const ImportedStage&) = delete;
    ImportedStage& operator=(const ImportedStage&) = delete;

    /** @brief A context that borrows the stage. */
    std::shared_ptr<LocalContext> borrow() const
    {
        auto borrowed = makeLocalContext(stageId, usd::Backend::eOvStage);
        REQUIRE(borrowed);
        return borrowed.getValue();
    }

    int64_t stageId;
};

/**
 * @brief Counts the native reads of a stage and the native path queries it creates while this object lives, by wrapping
 * the stage's native calls. One object at a time; the stage must outlive it.
 */
class NativeReads
{
public:
    explicit NativeReads(int64_t stageId)
        : m_instance(static_cast<ovstage_instance_t*>(isaacsim::usd::ovstage::getStagePtr(stageId)))
    {
        REQUIRE(m_instance);
        s_native = m_instance->data_plane.vtable;
        m_counting = *s_native;
        m_counting.read_attributes = [](ovstage_data_plane_context_t* context, ovstage_query_handle_t query,
                                        const ovx_token_t* attributes, size_t count, ovstage_ordinal_range_t range,
                                        ovstage_read_handle_t* read)
        {
            ++s_reads;
            return s_native->read_attributes(context, query, attributes, count, range, read);
        };
        m_counting.query_from_path_list =
            [](ovstage_data_plane_context_t* context, ovx_primpath_list_t list, ovstage_query_handle_t* query)
        {
            ++s_queries;
            return s_native->query_from_path_list(context, list, query);
        };
        m_instance->data_plane.vtable = &m_counting;
        reset();
    }

    ~NativeReads()
    {
        m_instance->data_plane.vtable = s_native;
    }

    NativeReads(const NativeReads&) = delete;
    NativeReads& operator=(const NativeReads&) = delete;

    /** @brief Native reads since the last reset(). */
    size_t reads() const
    {
        return s_reads;
    }

    /** @brief Native path queries created since the last reset(). */
    size_t queries() const
    {
        return s_queries;
    }

    /** @brief Restart the counts. */
    void reset()
    {
        s_reads = 0;
        s_queries = 0;
    }

private:
    static inline const ovstage_data_plane_vtable_t* s_native = nullptr;
    static inline std::atomic<size_t> s_reads{ 0 };
    static inline std::atomic<size_t> s_queries{ 0 };
    ovstage_instance_t* m_instance;
    ovstage_data_plane_vtable_t m_counting{};
};

} // namespace

TEST_SUITE("LocalContext under a call scope")
{
    TEST_CASE("A context serves the run of the simulation that publishes into its stage, until its close() begins")
    {
        CHECK_FALSE(static_cast<bool>(makeAuthoredContext(false)->servedRun()));
        CHECK_FALSE(static_cast<bool>(makeAuthoredContext(true)->servedRun()));
        CHECK_EQ(makeAuthoredContext(false)->servedStageId(), -1);
        // A finalized context names its stage before any simulation serves it.
        const auto finalized = makeAuthoredContext(true);
        CHECK_EQ(finalized->servedStageId(), finalized->getStageId());
        {
            SimulatedContext simulated;
            CHECK_EQ(simulated.context->servedRun().get(), runOf(*simulated.access));
            CHECK_EQ(simulated.context->servedStageId(), simulated.context->getStageId());
            CHECK_NE(simulated.context->servedStageId(), -1);
            simulated.access->retired = true;
            CHECK_FALSE(static_cast<bool>(simulated.context->servedRun()));
            // The stage stays the context's, whichever run serves it.
            CHECK_EQ(simulated.context->servedStageId(), simulated.context->getStageId());
        }
        {
            SimulatedContext elsewhere(isaacsim::usd::ovstage::RunPublication::eElsewhere);
            CHECK_FALSE(static_cast<bool>(elsewhere.context->servedRun()));
        }
        // An access that does not tell when its simulation retires serves until it is withdrawn.
        SimulatedContext simulated;
        simulated.registration.reset();
        const auto plain = std::make_shared<PlainRunAccess>();
        auto registered = isaacsim::usd::ovstage::registerRunAccess(*simulated.state, plain, &simulated.owner);
        REQUIRE(registered);
        CHECK_EQ(simulated.context->servedRun().get(), runOf(*plain));
        registered.getValue().reset();
        CHECK_FALSE(static_cast<bool>(simulated.context->servedRun()));
    }

    TEST_CASE("A call that expects a run is refused before any lease once that run no longer serves the stage")
    {
        SimulatedContext simulated;
        auto& context = *simulated.context;
        const int64_t stageId = context.getStageId();
        const Values one(array::Array(std::vector<float>{ 1.0f }));
        const auto served = context.servedRun();
        const void* expected = served.get();
        REQUIRE(expected != nullptr);
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
        SUBCASE("the expected run serves the call, which is admitted")
        {
            const auto scope = calls::enterCallScope(
                deadline, [] { return false; }, calls::CallTarget{ stageId, expected, providerOf(context) });
            CHECK(context.read(g_kLight, "guideRadius"));
            CHECK_EQ(simulated.access->leases, 1u);
            const auto* admitted = calls::currentCallScope();
            REQUIRE(admitted != nullptr);
            CHECK_FALSE(admitted->deadline.has_value());
            CHECK_FALSE(admitted->cancelled);
            CHECK_FALSE(admitted->target.has_value());
            // An admitted call's nested calls are routed as without a scope.
            CHECK(context.read(g_kLight, "guideRadius"));
            CHECK_EQ(simulated.access->leases, 2u);
        }
        SUBCASE("a scope issued to another context leaves the call as it is, over any stage, and is not admitted")
        {
            // The other context runs over another stage, or over this one with a run that no longer serves it.
            SimulatedContext other;
            const auto otherServed = other.context->servedRun();
            const int retired = 0;
            for (const auto& target :
                 { calls::CallTarget{ other.context->getStageId(), otherServed.get(), providerOf(*other.context) },
                   calls::CallTarget{ stageId, &retired, providerOf(*other.context) } })
            {
                const auto scope = calls::enterCallScope(deadline, nullptr, target);
                CHECK(context.read(g_kLight, "guideRadius"));
                REQUIRE(calls::currentCallScope()->target.has_value());
                CHECK(calls::currentCallScope()->deadline.has_value());
            }
            CHECK_EQ(simulated.access->leases, 2u);
            // A second context over this stage is another provider too.
            const auto second = makeLocalContext(stageId, usd::Backend::eOvStage);
            REQUIRE(second);
            const auto scope =
                calls::enterCallScope(deadline, nullptr, calls::CallTarget{ stageId, &retired, providerOf(context) });
            CHECK(second.getValue()->read(g_kLight, "guideRadius"));
            CHECK_EQ(simulated.access->leases, 3u);
            CHECK_UNARY(refusedRetired(context.read(g_kLight, "guideRadius")));
            CHECK_EQ(simulated.access->leases, 3u);
        }
        SUBCASE("refused")
        {
            const int other = 0;
            const void* expectedRun = expected;
            int64_t expectedStage = stageId;
            SUBCASE("another run")
            {
                expectedRun = &other;
            }
            SUBCASE("the expected run, issued while the context used another stage")
            {
                expectedStage = stageId + 1000;
            }
            SUBCASE("no run")
            {
                expectedRun = nullptr;
            }
            SUBCASE("a run whose close() has begun, though it stays registered")
            {
                simulated.access->retired = true;
            }
            SUBCASE("a run withdrawn, whose stage the context then uses directly without a scope")
            {
                simulated.registration.reset();
                CHECK(context.read(g_kLight, "guideRadius"));
            }
            const auto scope = calls::enterCallScope(
                deadline, nullptr, calls::CallTarget{ expectedStage, expectedRun, providerOf(context) });
            const auto read = context.read(g_kLight, "guideRadius");
            REQUIRE_UNARY(refusedRetired(read));
            CHECK_NE(read.getError().message.find("nothing was applied"), std::string::npos);
            CHECK_UNARY(refusedRetired(context.write(g_kWorld, "custom:value", one)));
            CHECK_UNARY(refusedRetired(context.readAttributes(interfaces::Query(g_kWorld), { "custom:value" })));
            CHECK_UNARY(refusedRetired(context.writeBatch(
                std::vector<interfaces::AttributeWrite>{ { interfaces::Query(g_kWorld), "custom:value", one } })));
            // Nothing reached the simulation or the stage, and the scope still bounds what follows.
            CHECK_EQ(simulated.access->leases, 0u);
            CHECK_EQ(simulated.access->inputs + simulated.access->batches, 0u);
            CHECK_EQ(codeOf(context.read(g_kWorld, "custom:value")), StatusCode::ePreconditionFailed);
            CHECK(calls::currentCallScope()->target.has_value());
        }
    }

    TEST_CASE("A refused lease is marked for a run that retired meanwhile, and no call under a scope is routed again")
    {
        SimulatedContext simulated;
        auto& context = *simulated.context;
        const int64_t stageId = context.getStageId();
        const auto served = context.servedRun();
        const void* expected = served.get();
        const auto replacement = std::make_shared<CountingRunAccess>();
        isaacsim::usd::ovstage::RunAccessRegistration replaced;
        // Runs inside the lease's acquisition, after the route checked the expected run.
        const auto replace = [&]
        {
            simulated.registration.reset();
            auto registered = isaacsim::usd::ovstage::registerRunAccess(*simulated.state, replacement, &simulated.owner);
            REQUIRE(registered);
            replaced = std::move(registered.getValue());
        };
        simulated.access->acquireRefusal =
            interfaces::Status{ StatusCode::ePreconditionFailed, "The simulation is closed", {} };
        SUBCASE("replaced: without a scope the call is routed to the replacement")
        {
            simulated.access->onRefusal = replace;
            CHECK(context.read(g_kLight, "guideRadius"));
            CHECK_EQ(replacement->leases, 1u);
        }
        SUBCASE("replaced under the expected run")
        {
            simulated.access->onRefusal = replace;
            const auto scope = calls::enterCallScope(
                std::nullopt, nullptr, calls::CallTarget{ stageId, expected, providerOf(context) });
            const auto read = context.read(g_kLight, "guideRadius");
            REQUIRE_UNARY(refusedRetired(read));
            CHECK_NE(read.getError().message.find("The simulation is closed"), std::string::npos);
            CHECK_EQ(replacement->leases, 0u);
        }
        SUBCASE("withdrawn under the expected run: the stage is not used directly")
        {
            simulated.access->onRefusal = [&] { simulated.registration.reset(); };
            const auto scope = calls::enterCallScope(
                std::nullopt, nullptr, calls::CallTarget{ stageId, expected, providerOf(context) });
            CHECK_UNARY(refusedRetired(context.read(g_kLight, "guideRadius")));
        }
        SUBCASE("retired but registered, as after a failed native close")
        {
            simulated.access->acquireRefusal = interfaces::Status{
                StatusCode::ePreconditionFailed,
                "The simulation keeps its stage because a native participant failed to close; retry close()",
                {}
            };
            simulated.access->onRefusal = [&] { simulated.access->retired = true; };
            const auto scope = calls::enterCallScope(
                std::nullopt, nullptr, calls::CallTarget{ stageId, expected, providerOf(context) });
            CHECK_UNARY(refusedRetired(context.read(g_kLight, "guideRadius")));
        }
        SUBCASE("refused while the expected run still serves: the refusal as it is")
        {
            const auto scope = calls::enterCallScope(
                std::nullopt, nullptr, calls::CallTarget{ stageId, expected, providerOf(context) });
            const auto read = context.read(g_kLight, "guideRadius");
            REQUIRE_FALSE(read);
            CHECK_EQ(read.getError().message, "The simulation is closed");
            CHECK_FALSE(interfaces::details::isRunRetired(read.getError()));
        }
        SUBCASE("a lease that timed out or was cancelled under a scope without a run, or issued to another context")
        {
            const int other = 0;
            for (const auto& target : { std::optional<calls::CallTarget>(),
                                        std::optional<calls::CallTarget>({ stageId + 1000, &other, &other }) })
            {
                for (const auto code : { StatusCode::eTimeout, StatusCode::eCancelled })
                {
                    CAPTURE(code);
                    CAPTURE(target.has_value());
                    simulated.access->acquireRefusal = interfaces::Status{ code, "gave up", {} };
                    simulated.access->onRefusal = replace;
                    const auto scope = calls::enterCallScope(
                        std::chrono::steady_clock::now() + std::chrono::seconds(10), nullptr, target);
                    CHECK_EQ(codeOf(context.read(g_kLight, "guideRadius")), code);
                    CHECK_EQ(replacement->leases, 0u);
                    replaced.reset();
                    auto registered =
                        isaacsim::usd::ovstage::registerRunAccess(*simulated.state, simulated.access, &simulated.owner);
                    REQUIRE(registered);
                    simulated.registration = std::move(registered.getValue());
                }
            }
        }
    }
}

TEST_SUITE("LocalContext under a call scope")
{
    TEST_CASE("A call whose run's close() begins while its lease is taken is refused, and the lease released")
    {
        SimulatedContext simulated;
        auto& context = *simulated.context;
        const int64_t stageId = context.getStageId();
        const auto served = context.servedRun();
        const calls::CallTarget target{ stageId, served.get(), providerOf(context) };
        // The barrier: after the route checked the expected run, while the lease or counted call is being granted.
        simulated.access->onGrant = [&] { simulated.access->retired = true; };
        std::optional<isaacsim::usd::ovstage::ActivationScope> activation;
        SUBCASE("a lease")
        {
        }
        SUBCASE("a counted call inside an activation")
        {
            activation.emplace(stageId, &simulated.owner, isaacsim::usd::ovstage::ActivationKind::eShared);
        }
        const Values one(array::Array(std::vector<float>{ 1.0f }));
        {
            const auto scope = calls::enterCallScope(std::nullopt, nullptr, target);
            const std::vector<std::function<std::optional<interfaces::Status>()>> operations{
                [&] { return failureOf(context.read(g_kLight, "guideRadius")); },
                [&] { return failureOf(context.readAttributes(interfaces::Query(g_kLight), { "guideRadius" })); },
                [&] { return failureOf(context.write(g_kWorld, "custom:value", one)); },
                [&]
                {
                    return failureOf(context.writeBatch(std::vector<interfaces::AttributeWrite>{
                        { interfaces::Query(g_kWorld), "custom:value", one } }));
                },
            };
            for (size_t index = 0; index < operations.size(); ++index)
            {
                CAPTURE(index);
                simulated.access->retired = false;
                const auto refusal = operations[index]();
                REQUIRE(refusal.has_value());
                CHECK_EQ(refusal->code, StatusCode::ePreconditionFailed);
                CHECK_UNARY(interfaces::details::isRunRetired(*refusal));
                CHECK_NE(refusal->message.find("nothing was applied"), std::string::npos);
                // The lease was released, and the scope was not admitted.
                CHECK_EQ(CountingRunAccess::s_outstanding, 0u);
                CHECK(calls::currentCallScope()->target.has_value());
            }
            CHECK_EQ(simulated.access->leases + simulated.access->counted, operations.size());
        }
        // Nothing reached the simulation or the stage.
        CHECK_EQ(simulated.access->inputs + simulated.access->batches, 0u);
        activation.reset();
        simulated.registration.reset();
        CHECK_FALSE(context.read(g_kWorld, "custom:value"));
    }

    TEST_CASE("A call whose context leaves the stage while its lease is taken is refused, and the lease released")
    {
        SimulatedContext simulated;
        auto& context = *simulated.context;
        const auto served = context.servedRun();
        const calls::CallTarget target{ context.getStageId(), served.get(), providerOf(context) };
        // The barrier: the run still serves the stage, but the context is closed while the lease is being granted.
        simulated.access->onGrant = [&]
        {
            simulated.registration.reset();
            simulated.state.reset();
            REQUIRE_UNARY(context.close().hasValue());
        };
        const auto scope = calls::enterCallScope(std::nullopt, nullptr, target);
        const auto read = context.read(g_kLight, "guideRadius");
        REQUIRE_UNARY(refusedRetired(read));
        CHECK_NE(read.getError().message.find("nothing was applied"), std::string::npos);
        CHECK_EQ(simulated.access->leases, 1u);
        CHECK_EQ(CountingRunAccess::s_outstanding, 0u);
    }

    TEST_CASE("A call issued to a context that has since left the stage of its run is refused, not served unbound")
    {
        SimulatedContext simulated;
        auto& context = *simulated.context;
        const int64_t stageId = context.getStageId();
        const auto served = context.servedRun();
        const calls::CallTarget target{ stageId, served.get(), providerOf(context) };
        simulated.registration.reset();
        simulated.state.reset();
        REQUIRE_UNARY(context.close().hasValue());
        SUBCASE("closed")
        {
        }
        SUBCASE("finalized again over another stage, with a prim the call reads")
        {
            REQUIRE_UNARY(context.create().hasValue());
            REQUIRE_UNARY(context.definePrim(g_kWorld, "Xform").hasValue());
            REQUIRE_UNARY(context.definePrim(g_kLight, "DomeLight").hasValue());
            REQUIRE_UNARY(context.finalize().hasValue());
            REQUIRE_NE(context.getStageId(), stageId);
            // Without a scope, the new stage serves the read.
            CHECK(context.read(g_kLight, "guideRadius"));
        }
        const auto scope = calls::enterCallScope(std::nullopt, nullptr, target);
        const auto read = context.read(g_kLight, "guideRadius");
        REQUIRE_UNARY(refusedRetired(read));
        CHECK_NE(read.getError().message.find("nothing was applied"), std::string::npos);
        CHECK_UNARY(refusedRetired(context.readAttributes(interfaces::Query(g_kLight), { "guideRadius" })));
        CHECK_UNARY(
            refusedRetired(context.write(g_kWorld, "custom:value", Values(array::Array(std::vector<float>{ 1.0f })))));
        CHECK(calls::currentCallScope()->target.has_value());
    }
}

TEST_SUITE("LocalContext refusals of unpublished data")
{
    TEST_CASE("Only refusals of what the published state does not hold carry the unpublished detail")
    {
        MockEngine engine;
        RunningContext simulated;
        auto& context = *simulated.context;
        const interfaces::Query paths(g_kWorld);
        const auto at = RunningContext::s_kPublishedTime;
        for (const bool running : { false, true })
        {
            CAPTURE(running);
            simulated.access->running = running;
            // Engine data at a time or with publication times.
            CHECK_UNARY(markedUnpublished(context.read(paths, "transforms", at)));
            CHECK_UNARY(markedUnpublished(context.read(paths, "physics:velocity", at)));
            CHECK_UNARY(markedUnpublished(context.readAttributes(paths, { "weight", "transforms" }, at)));
            CHECK_UNARY(markedUnpublished(context.readWithTimestamps(paths, "physics:velocity", at)));
            // A generated transform, wherever the published state is served.
            CHECK_UNARY(markedUnpublished(context.read(paths, "xform:local:translation", at)));
            CHECK_UNARY(markedUnpublished(context.readWithTimestamps(paths, "xform:local:translation")));
            // A time beyond the published state is refused without it.
            CHECK_FALSE(markedUnpublished(context.read(paths, "weight", at + 1)));
        }
        // During a run, engine data without a time is refused for the run, and a derived pose in a table is read alone.
        simulated.access->running = true;
        CHECK_UNARY(markedUnpublished(context.read(paths, "xform:local:translation")));
        const auto running = context.read(paths, "transforms");
        CHECK_UNARY(refusedRunning(running));
        CHECK_FALSE(markedUnpublished(running));
        CHECK_FALSE(markedUnpublished(context.readAttributes(paths, { "weight", "rigid-body:transforms" })));
    }
}

TEST_SUITE("LocalContext tables while no run is in progress")
{
    TEST_CASE("A table of stage attributes is composed live, as read() reads each column, with every selection")
    {
        RunningContext simulated;
        auto& context = *simulated.context;
        simulated.access->running = false;
        REQUIRE_UNARY(context.write(g_kWorld, "weight", Values(array::Array(std::vector<double>{ 5.0 }))).hasValue());
        const interfaces::Query paths(std::vector<std::string>{ "/World" });
        const auto table = context.readAttributes(paths, { "weight" });
        REQUIRE_MESSAGE(table.hasValue(), (table ? std::string() : table.getError().message));
        CHECK_EQ(table.getValue().paths, std::vector<std::string>{ "/World" });
        CHECK_EQ(rowNumbers(table.getValue(), 0, 0), numbersOf(context.read(paths, "weight")));
        CHECK_EQ(rowNumbers(table.getValue(), 0, 0), std::vector<double>{ 5.0 });
        CHECK_EQ(table.getValue().columns[0].rows[0]->shape().shape(), std::vector<int64_t>{ 1 });
        // A filter selects the prims that hold the attribute, as the stage lists them.
        interfaces::Query holding;
        holding.has("weight");
        const auto filtered = context.readAttributes(holding, { "weight" });
        REQUIRE_MESSAGE(filtered.hasValue(), (filtered ? std::string() : filtered.getError().message));
        CHECK_EQ(filtered.getValue().paths, std::vector<std::string>{ "/World" });
        CHECK_EQ(rowNumbers(filtered.getValue(), 0, 0), std::vector<double>{ 5.0 });
        // An unauthored schema property takes its fallback; a prim that lacks an attribute without one keeps no row,
        // and a missing prim fails as absent.
        const interfaces::Query light(std::vector<std::string>{ "/World", "/RouteMarker" });
        const auto partial = context.readAttributes(light, { "weight" });
        REQUIRE_MESSAGE(partial.hasValue(), (partial ? std::string() : partial.getError().message));
        CHECK_UNARY(partial.getValue().columns[0].rows[0].has_value());
        CHECK_FALSE(partial.getValue().columns[0].rows[1].has_value());
        const auto missing =
            context.readAttributes(interfaces::Query(std::vector<std::string>{ "/World", "/Missing" }), { "weight" });
        REQUIRE_FALSE(missing.hasValue());
        CHECK_EQ(interfaces::details::getAbsence(missing.getError()), interfaces::details::Absence::ePrim);
        // As a table of the published state, it takes each prim and name once.
        CHECK_EQ(codeOf(context.readAttributes(
                     interfaces::Query(std::vector<std::string>{ "/World", "/World" }), { "weight" })),
                 StatusCode::eInvalidArgument);
        CHECK_EQ(codeOf(context.readAttributes(paths, { "weight", "weight" })), StatusCode::eInvalidArgument);
        // One lease covers the table.
        const auto leases = simulated.access->leases;
        CHECK(context.readAttributes(paths, { "weight" }));
        CHECK_EQ(simulated.access->leases, leases + 1);
        CHECK_EQ(simulated.access->nested, 0u);
    }

    TEST_CASE("A table holds numbers only: text and tokens are refused as a table of the published state refuses them")
    {
        RunningContext simulated;
        auto& context = *simulated.context;
        const interfaces::Query paths(g_kWorld);
        for (const bool running : { false, true })
        {
            CAPTURE(running);
            simulated.access->running = running;
            for (const auto& attributes :
                 { std::vector<std::string>{ "purpose" }, std::vector<std::string>{ "weight", "purpose" },
                   std::vector<std::string>{ "usd-prim-type" } })
            {
                CHECK_EQ(codeOf(context.readAttributes(paths, attributes)), StatusCode::eNotSupported);
            }
            CHECK(context.read(paths, "purpose"));
        }
    }

    TEST_CASE(
        "A composed table serves `uint64` columns and the stage's USD strings as numbers, as a table of the "
        "published state does, and refuses every text type")
    {
        // Population stores `string` and `string[]` as dictionary ids, in the `uint64` layout and without a type name,
        // which reads as numbers like a `uint64`; the other text types read as text. "/B" stores "u" as a double.
        const int64_t stageId =
            isaacsim::usd::ovstage::importStageFromString(ISAACSIM_TEST_STAGE_HEADER R"usda(def Xform "A"
{
    string s = "hi"
    string[] sa = ["a", "b"]
    token t = "yo"
    token[] ta = ["x"]
    asset a = @a.usd@
    asset[] aa = [@b.usd@]
    uint64 u = 9007199254740993
    uint64[] ua = [1, 18446744073709551615]
    double m = 1
}

def Xform "B"
{
    double u = 2
    double m = 3
}
)usda");
        REQUIRE(stageId >= 0);
        {
            auto borrowed = makeLocalContext(stageId, usd::Backend::eOvStage);
            REQUIRE(borrowed);
            RunningContext simulated(borrowed.getValue());
            auto& context = *simulated.context;
            const interfaces::Query a(std::vector<std::string>{ "/A" });
            for (const std::string attribute : { "t", "ta", "a", "aa" })
            {
                CAPTURE(attribute);
                const auto table = context.readAttributes(a, { "m", attribute });
                REQUIRE_FALSE(table.hasValue());
                CHECK_EQ(table.getError().code, StatusCode::eNotSupported);
                const auto named = table.getError().details.find("attribute");
                REQUIRE(named != table.getError().details.end());
                CHECK_EQ(std::get<std::string>(named->second), attribute);
                // A single read is unchanged.
                CHECK(context.read(a, attribute));
            }
            // The numbers of a `uint64` keep every bit, as a read of the prim gives them.
            const std::vector<std::pair<std::string, std::vector<uint64_t>>> numbers{
                { "u", { 9007199254740993ull } }, { "ua", { 1ull, 18446744073709551615ull } }
            };
            simulated.access->running = false;
            // The stored read serves the table.
            CHECK_EQ(checkAgainstComposition(context, a, { "m", "u", "ua", "s", "sa" }), TableWay::eServed);
            const auto live = context.readAttributes(a, { "m", "u", "ua", "s", "sa" });
            REQUIRE_MESSAGE(live.hasValue(), (live ? std::string() : live.getError().message));
            for (size_t column = 1; column <= numbers.size(); ++column)
            {
                const auto& [attribute, expected] = numbers[column - 1];
                CAPTURE(attribute);
                const auto& row = live.getValue().columns[column].rows[0];
                REQUIRE(row.has_value());
                CHECK_EQ(row->dtype(), array::Dtype::UInt64());
                CHECK_EQ(row->flatten().get<std::vector<uint64_t>>(), expected);
                const auto read = context.read(a, attribute);
                REQUIRE(read.hasValue());
                CHECK_EQ(std::get<array::Array>(read.getValue().getStorage()).flatten().get<std::vector<uint64_t>>(),
                         expected);
            }
            // A string reads in a table as read() gives it, the id that the stage stores, whatever that id means.
            for (size_t column = 3; column < 5; ++column)
            {
                const auto& attribute = live.getValue().columns[column].attribute;
                CAPTURE(attribute);
                const auto read = context.read(a, attribute);
                REQUIRE(read.hasValue());
                CHECK_EQ(std::get<array::Array>(read.getValue().getStorage()).flatten().get<std::vector<uint64_t>>(),
                         live.getValue().columns[column].rows[0]->flatten().get<std::vector<uint64_t>>());
            }
            // As a table of the published state serves every column here: the same numbers, and no type name for the
            // `uint64` layout. An array row keeps the unit axis of read(), which the published state drops for it.
            simulated.access->running = true;
            const auto published = context.readAttributes(a, { "m", "u", "ua", "s", "sa" });
            REQUIRE_MESSAGE(published.hasValue(), (published ? std::string() : published.getError().message));
            REQUIRE_EQ(published.getValue().columns.size(), live.getValue().columns.size());
            for (size_t column = 0; column < live.getValue().columns.size(); ++column)
            {
                const auto& expected = published.getValue().columns[column];
                const auto& actual = live.getValue().columns[column];
                CAPTURE(expected.attribute);
                CHECK_EQ(actual.typeName, expected.typeName);
                CHECK_EQ(actual.typeName.has_value(), column == 0);
                REQUIRE(expected.rows[0].has_value());
                REQUIRE(actual.rows[0].has_value());
                CHECK_EQ(actual.rows[0]->dtype(), expected.rows[0]->dtype());
                CHECK_EQ(actual.rows[0]->flatten().toString(), expected.rows[0]->flatten().toString());
            }
            // Where the prims store different types, each row keeps its prim's own.
            simulated.access->running = false;
            const auto mixed = context.readAttributes(interfaces::Query(std::vector<std::string>{ "/A", "/B" }), { "u" });
            REQUIRE_MESSAGE(mixed.hasValue(), (mixed ? std::string() : mixed.getError().message));
            CHECK_EQ(mixed.getValue().columns[0].rows[0]->dtype(), array::Dtype::UInt64());
            CHECK_EQ(mixed.getValue().columns[0].rows[1]->dtype(), array::Dtype::Float64());
        }
        isaacsim::usd::ovstage::closeStage(stageId);
    }

    TEST_CASE("A composed column names the type its prims store only when the rows that physics serves hold it")
    {
        MockEngine engine;
        const Uncataloged uncataloged;
        // Physics serves "hooked" as three float32 per prim, whatever the prim stores; "weight" is read from the stage.
        const std::vector<std::pair<std::string, Values>> storedTypes{
            { "double", Values(array::Array(std::vector<double>{ 8.0 })) },
            { "float", Values(array::Array(std::vector<float>{ 8.0f })) },
            { "double3", Values(array::Array(std::vector<double>{ 1.0, 2.0, 3.0 })
                                    .reshape(array::Shape(std::vector<int64_t>{ 1, 3 }))) },
            { "float3", Values(array::Array(std::vector<float>{ 1.0f, 2.0f, 3.0f })
                                   .reshape(array::Shape(std::vector<int64_t>{ 1, 3 }))) },
        };
        for (const auto& [stored, value] : storedTypes)
        {
            CAPTURE(stored);
            auto authored = makeAuthoredContext(false);
            REQUIRE_UNARY(authored->createPrimAttribute(g_kWorld, "hooked", stored).hasValue());
            REQUIRE_UNARY(authored->write(g_kWorld, "hooked", value).hasValue());
            REQUIRE_UNARY(authored->createPrimAttribute(g_kWorld, "weight", "double").hasValue());
            REQUIRE_UNARY(
                authored->write(g_kWorld, "weight", Values(array::Array(std::vector<double>{ 5.0 }))).hasValue());
            REQUIRE_UNARY(authored->finalize().hasValue());
            RunningContext simulated(authored);
            const auto table = simulated.context->readAttributes(interfaces::Query(g_kWorld), { "hooked", "weight" });
            REQUIRE_MESSAGE(table.hasValue(), (table ? std::string() : table.getError().message));
            const auto& hooked = table.getValue().columns[0];
            REQUIRE_UNARY(hooked.rows[0].has_value());
            CHECK_EQ(hooked.rows[0]->dtype(), array::Dtype::Float32());
            CHECK_EQ(rowNumbers(table.getValue(), 0, 0), std::vector<double>{ 1.0, 1.0, 1.0 });
            // Only a type of three float32 holds the row; the stage's column keeps its type.
            CHECK_EQ(hooked.typeName, stored == "float3" ? std::optional<std::string>("float3") : std::nullopt);
            CHECK_EQ(table.getValue().columns[1].typeName, std::optional<std::string>("double"));
        }
    }

    TEST_CASE("A composed table's rows that physics serves are a copy on the CPU, which later engine reads leave as read")
    {
        MockEngine engine;
        const Uncataloged uncataloged;
        auto authored = makeAuthoredContext(false);
        REQUIRE_UNARY(authored->createPrimAttribute(g_kWorld, "hooked", "double").hasValue());
        REQUIRE_UNARY(authored->write(g_kWorld, "hooked", Values(array::Array(std::vector<double>{ 8.0 }))).hasValue());
        REQUIRE_UNARY(authored->createPrimAttribute(g_kWorld, "weight", "double").hasValue());
        REQUIRE_UNARY(authored->write(g_kWorld, "weight", Values(array::Array(std::vector<double>{ 5.0 }))).hasValue());
        REQUIRE_UNARY(authored->finalize().hasValue());
        RunningContext simulated(authored);
        simulated.access->running = false;
        // The engine reads "hooked" into one buffer, which a later step changes in place; "weight" is a stage column.
        g_hookedBuffer = makeRows(1, 1.f);
        const std::vector<std::string> attributes{ "hooked", "weight" };
        const auto table = simulated.context->readAttributes(interfaces::Query(g_kWorld), attributes);
        REQUIRE_MESSAGE(table.hasValue(), (table ? std::string() : table.getError().message));
        const auto& row = table.getValue().columns[0].rows[0];
        REQUIRE_UNARY(row.has_value());
        CHECK_EQ(row->device(), array::Device::Cpu());
        CHECK_EQ(rowNumbers(table.getValue(), 0, 0), std::vector<double>{ 1.0, 1.0, 1.0 });
        g_hookedBuffer->set(makeRows(1, 2.f));
        CHECK_EQ(rowNumbers(table.getValue(), 0, 0), std::vector<double>{ 1.0, 1.0, 1.0 });
        // A later table reads the engine's new state.
        const auto later = simulated.context->readAttributes(interfaces::Query(g_kWorld), attributes);
        REQUIRE_MESSAGE(later.hasValue(), (later ? std::string() : later.getError().message));
        CHECK_EQ(rowNumbers(later.getValue(), 0, 0), std::vector<double>{ 2.0, 2.0, 2.0 });
        CHECK_EQ(rowNumbers(table.getValue(), 0, 0), std::vector<double>{ 1.0, 1.0, 1.0 });
    }

    TEST_CASE("A composed column of prims that store different types fills an unauthored row in its schema's type")
    {
        // "/X" stores the light schema's float "inputs:angle" as an int; "/L", a light, takes the schema fallback, as
        // a read of it alone does. "/D", a light defined after finalize(), takes it too.
        const int64_t stageId =
            isaacsim::usd::ovstage::importStageFromString(ISAACSIM_TEST_STAGE_HEADER R"usda(def Xform "X"
{
    int inputs:angle = 3
}

def DistantLight "L"
{
}
)usda");
        REQUIRE(stageId >= 0);
        {
            auto borrowed = makeLocalContext(stageId, usd::Backend::eOvStage);
            REQUIRE(borrowed);
            RunningContext simulated(borrowed.getValue());
            simulated.access->running = false;
            auto& context = *simulated.context;
            REQUIRE_UNARY(context.definePrim(std::string("/D"), "DistantLight").hasValue());
            const std::vector<std::string> paths{ "/X", "/L", "/D" };
            const auto table = context.readAttributes(interfaces::Query(paths), { "inputs:angle" });
            REQUIRE_MESSAGE(table.hasValue(), (table ? std::string() : table.getError().message));
            const auto& column = table.getValue().columns[0];
            CHECK_FALSE(column.typeName.has_value());
            for (size_t row = 0; row < paths.size(); ++row)
            {
                CAPTURE(paths[row]);
                const auto alone = context.read(interfaces::Query(paths[row]), "inputs:angle");
                REQUIRE_MESSAGE(alone.hasValue(), (alone ? std::string() : alone.getError().message));
                const auto expected = std::get<array::Array>(alone.getValue().getStorage()).at(0);
                REQUIRE_UNARY(column.rows[row].has_value());
                CHECK_EQ(column.rows[row]->dtype(), expected.dtype());
                CHECK_EQ(column.rows[row]->shape().shape(), expected.shape().shape());
                CHECK_EQ(rowNumbers(table.getValue(), 0, row),
                         expected.toDtype(array::Dtype::Float64()).flatten().get<std::vector<double>>());
            }
            CHECK_EQ(column.rows[0]->dtype(), array::Dtype::Int32());
            CHECK_EQ(column.rows[1]->dtype(), array::Dtype::Float32());
            CHECK_EQ(rowNumbers(table.getValue(), 0, 1), std::vector<double>{ static_cast<double>(0.53f) });
        }
        isaacsim::usd::ovstage::closeStage(stageId);
    }

    TEST_CASE("Arrays of different lengths over more than 1024 prims keep one row each, as each prim reads")
    {
        constexpr size_t prims = 1100;
        std::string usda = ISAACSIM_TEST_STAGE_HEADER;
        std::vector<std::string> paths;
        for (size_t index = 0; index < prims; ++index)
        {
            paths.push_back("/P" + std::to_string(index));
            usda += "def Xform \"P" + std::to_string(index) + "\" {\n    float[] radii = [";
            for (size_t element = 0; element <= index % 3; ++element)
            {
                usda += (element == 0 ? "" : ", ") + std::to_string(index + element);
            }
            usda += "]\n}\n";
        }
        const int64_t stageId = isaacsim::usd::ovstage::importStageFromString(usda);
        REQUIRE(stageId >= 0);
        {
            auto borrowed = makeLocalContext(stageId, usd::Backend::eOvStage);
            REQUIRE(borrowed);
            RunningContext simulated(borrowed.getValue());
            auto& context = *simulated.context;
            const interfaces::Query selection(paths);
            // A read of every prim refuses arrays of different lengths; the table keeps each prim's own.
            const auto whole = context.read(selection, "radii");
            REQUIRE_FALSE(whole.hasValue());
            CHECK_UNARY(interfaces::details::isIncompatibleRows(whole.getError()));
            const auto table = context.readAttributes(selection, { "radii" });
            REQUIRE_MESSAGE(table.hasValue(), (table ? std::string() : table.getError().message));
            REQUIRE_EQ(table.getValue().paths.size(), prims);
            for (size_t index = 0; index < prims; ++index)
            {
                CAPTURE(index);
                CHECK_EQ(rowNumbers(table.getValue(), 0, index),
                         numbersOf(context.read(interfaces::Query(paths[index]), "radii")));
                CHECK_EQ(table.getValue().columns[0].rows[index]->shape().shape().front(),
                         static_cast<int64_t>(index % 3 + 1));
            }
        }
        isaacsim::usd::ovstage::closeStage(stageId);
    }

    TEST_CASE("A composed table's time bounds its state from below: the latest published time, zero before any")
    {
        {
            // Without a simulation, and before its first start, nothing was published.
            auto context = makeAuthoredContext(false);
            REQUIRE_UNARY(context->definePrim(g_kLight, "DomeLight").hasValue());
            REQUIRE_UNARY(context->finalize().hasValue());
            const auto alone = context->readAttributes(interfaces::Query(g_kLight), { "guideRadius" });
            REQUIRE_MESSAGE(alone.hasValue(), (alone ? std::string() : alone.getError().message));
            CHECK_EQ(alone.getValue().time, 0);
            SimulatedContext simulated;
            const auto unstarted = simulated.context->readAttributes(interfaces::Query(g_kLight), { "guideRadius" });
            REQUIRE_MESSAGE(unstarted.hasValue(), (unstarted ? std::string() : unstarted.getError().message));
            CHECK_EQ(unstarted.getValue().time, 0);
            CHECK_EQ(rowNumbers(unstarted.getValue(), 0, 0), std::vector<double>{ 100000.0 });
        }
        RunningContext simulated;
        auto& context = *simulated.context;
        simulated.access->running = false;
        const interfaces::Query paths(g_kWorld);
        // Paused, the latest completed time, which the run published last.
        auto paused = context.readAttributes(paths, { "weight" });
        REQUIRE_MESSAGE(paused.hasValue(), (paused ? std::string() : paused.getError().message));
        CHECK_EQ(paused.getValue().time, RunningContext::s_kPublishedTime);
        simulated.publish(Paths{ "/RouteMarker" }, "routeMarker", Values(Values::NestedStringList{ { "later" } }),
                          RunningContext::s_kPublishedTime + 8);
        paused = context.readAttributes(paths, { "weight" });
        REQUIRE_UNARY(paused.hasValue());
        CHECK_EQ(paused.getValue().time, RunningContext::s_kPublishedTime + 8);
        // Inside an activation, which a run opens once it published the state of the activation's time.
        const isaacsim::usd::ovstage::ActivationScope activation(
            context.getStageId(), &simulated.owner, isaacsim::usd::ovstage::ActivationKind::eShared);
        const auto inside = context.readAttributes(paths, { "weight" });
        REQUIRE_MESSAGE(inside.hasValue(), (inside ? std::string() : inside.getError().message));
        CHECK_EQ(inside.getValue().time, RunningContext::s_kPublishedTime + 8);
        CHECK_EQ(simulated.access->counted, 1u);
    }

    TEST_CASE("A write that lands between two column reads shows in the later column: a composed table is not atomic")
    {
        MockEngine engine;
        // Physics serves "hooked", which the prim holds as a stage attribute too; the table is not physics', and
        // physics reads its first column.
        const Uncataloged uncataloged;
        auto authored = makeAuthoredContext(false);
        for (const char* attribute : { "weight", "hooked" })
        {
            REQUIRE_UNARY(authored->createPrimAttribute(g_kWorld, attribute, "double").hasValue());
            REQUIRE_UNARY(
                authored->write(g_kWorld, attribute, Values(array::Array(std::vector<double>{ 8.0 }))).hasValue());
        }
        REQUIRE_UNARY(authored->finalize().hasValue());
        RunningContext simulated(authored);
        auto& context = *simulated.context;
        const interfaces::Query paths(g_kWorld);
        // Another writer of the stage writes from inside the engine's read of the first column. The engine call in
        // progress refuses physics calls from its own thread, and another thread's would wait for it.
        auto writer = usd::makeUsdContext(usd::Backend::eOvStage);
        REQUIRE_UNARY(writer->attach(context.getStageId()).hasValue());
        std::optional<interfaces::Result<void>> wrote;
        g_onHookedRead = [&]
        { wrote = writer->write(g_kWorld, "weight", Values(array::Array(std::vector<double>{ 9.0 }))); };
        const auto table = context.readAttributes(paths, { "hooked", "weight" });
        g_onHookedRead = nullptr;
        REQUIRE_MESSAGE(table.hasValue(), (table ? std::string() : table.getError().message));
        REQUIRE(wrote.has_value());
        REQUIRE_MESSAGE(wrote->hasValue(), (*wrote ? std::string() : wrote->getError().message));
        CHECK_EQ(rowNumbers(table.getValue(), 0, 0), std::vector<double>{ 1.0, 1.0, 1.0 });
        CHECK_EQ(rowNumbers(table.getValue(), 1, 0), std::vector<double>{ 9.0 });
        // The table took one lease for both columns; the other writer does not use this context's run access.
        CHECK_EQ(simulated.access->leases, 1u);
    }

    TEST_CASE("A table that mixes stage and engine attributes is refused for each to be read alone, as before")
    {
        MockEngine engine;
        RunningContext simulated;
        auto& context = *simulated.context;
        simulated.access->running = false;
        const interfaces::Query paths(g_kWorld);
        const auto mixed = context.readAttributes(paths, { "weight", "speeds" });
        REQUIRE_FALSE(mixed.hasValue());
        CHECK_EQ(mixed.getError().code, StatusCode::eNotSupported);
        CHECK_UNARY(allowsScalarFallback(mixed.getError()));
        // Engine attributes alone still come from physics.
        const auto engineTable = context.readAttributes(paths, { "speeds" });
        REQUIRE_MESSAGE(engineTable.hasValue(), (engineTable ? std::string() : engineTable.getError().message));
        CHECK_EQ(rowNumbers(engineTable.getValue(), 0, 0), std::vector<double>{ 2.0, 2.0, 2.0 });
        // A batch of stage attributes is still refused while nothing runs.
        const auto batch = context.readBatch(paths, { "weight" });
        REQUIRE_FALSE(batch.hasValue());
        CHECK_UNARY(allowsScalarFallback(batch.getError()));
    }
}

TEST_SUITE("LocalContext tables while no run is in progress")
{
    TEST_CASE("A composed table equals the published table of the same state, over mixed prims and types")
    {
        const int64_t stageId = isaacsim::usd::ovstage::importStageFromString(
            ISAACSIM_TEST_STAGE_HEADER
            "def Cube \"A\" {\n    double size = 2\n    float[] radii = [1, 2]\n    int count = 3\n}\n"
            "def Cube \"B\" {\n    double size = 5\n    float[] radii = [3]\n    float3 offset = (1, 2, 3)\n}\n"
            "def DomeLight \"L\" {\n    int count = 7\n}\n"
            "def Xform \"X\" {\n    float3 offset = (4, 5, 6)\n}\n");
        REQUIRE(stageId >= 0);
        {
            auto borrowed = makeLocalContext(stageId, usd::Backend::eOvStage);
            REQUIRE(borrowed);
            RunningContext simulated(borrowed.getValue());
            auto& context = *simulated.context;
            const std::vector<std::string> attributes{ "size", "radii", "count", "offset", "guideRadius" };
            for (const auto& paths : { std::vector<std::string>{ "/A", "/B", "/L", "/X" },
                                       std::vector<std::string>{ "/X", "/L", "/B", "/A" },
                                       std::vector<std::string>{ "/B" }, std::vector<std::string>{ "/L" } })
            {
                CAPTURE(paths.size());
                CAPTURE(paths.front());
                simulated.access->running = true;
                const auto published = context.readAttributes(interfaces::Query(paths), attributes);
                simulated.access->running = false;
                const auto composed = context.readAttributes(interfaces::Query(paths), attributes);
                REQUIRE_MESSAGE(published.hasValue(), (published ? std::string() : published.getError().message));
                REQUIRE_MESSAGE(composed.hasValue(), (composed ? std::string() : composed.getError().message));
                CHECK_EQ(composed.getValue().paths, published.getValue().paths);
                REQUIRE_EQ(composed.getValue().columns.size(), published.getValue().columns.size());
                for (size_t column = 0; column < attributes.size(); ++column)
                {
                    CAPTURE(attributes[column]);
                    const auto& live = composed.getValue().columns[column];
                    const auto& stored = published.getValue().columns[column];
                    CHECK_EQ(live.attribute, stored.attribute);
                    CHECK_EQ(live.typeName.value_or("<none>"), stored.typeName.value_or("<none>"));
                    REQUIRE_EQ(live.rows.size(), stored.rows.size());
                    for (size_t row = 0; row < live.rows.size(); ++row)
                    {
                        CAPTURE(row);
                        REQUIRE_EQ(live.rows[row].has_value(), stored.rows[row].has_value());
                        if (live.rows[row])
                        {
                            CHECK_EQ(live.rows[row]->shape().shape(), stored.rows[row]->shape().shape());
                            CHECK_EQ(live.rows[row]->dtype(), stored.rows[row]->dtype());
                            CHECK_EQ(rowNumbers(composed.getValue(), column, row),
                                     rowNumbers(published.getValue(), column, row));
                        }
                    }
                }
            }
        }
        isaacsim::usd::ovstage::closeStage(stageId);
    }
}

TEST_SUITE("LocalContext tables while no run is in progress")
{
    TEST_CASE("Prims that store an attribute with different types keep each row's own type and values, as each reads")
    {
        // Each attribute but `u` has another type on each prim: scalars, tuples and arrays of int, float and double.
        const int64_t stageId = isaacsim::usd::ovstage::importStageFromString(
            ISAACSIM_TEST_STAGE_HEADER
            "def Xform \"A\" {\n    double s = 4\n    float3 t = (1, 2, 3)\n    float[] r = [1.5, 2.5]\n"
            "    int2 p = (1, 2)\n    float u = 1\n}\n"
            "def Xform \"B\" {\n    int s = 2\n    double3 t = (4, 5, 6)\n    int[] r = [7, 8]\n"
            "    float2 p = (3.5, 4.5)\n    float u = 2\n}\n"
            "def Xform \"C\" {\n    float s = 0.5\n    int3 t = (7, 8, 9)\n    double[] r = [9.25, 10.25, 11.25]\n"
            "    double2 p = (5, 6)\n    float u = 3\n}\n");
        REQUIRE(stageId >= 0);
        {
            auto borrowed = makeLocalContext(stageId, usd::Backend::eOvStage);
            REQUIRE(borrowed);
            RunningContext simulated(borrowed.getValue());
            simulated.access->running = false;
            auto& context = *simulated.context;
            const std::vector<std::string> attributes{ "s", "t", "r", "p", "u" };
            for (const auto& paths :
                 { std::vector<std::string>{ "/A", "/B", "/C" }, std::vector<std::string>{ "/C", "/B", "/A" },
                   std::vector<std::string>{ "/B", "/A" } })
            {
                CAPTURE(paths.front());
                CAPTURE(paths.size());
                CHECK_EQ(checkAgainstComposition(context, interfaces::Query(paths), attributes), TableWay::eServed);
                const auto table = context.readAttributes(interfaces::Query(paths), attributes);
                REQUIRE_MESSAGE(table.hasValue(), (table ? std::string() : table.getError().message));
                REQUIRE_EQ(table.getValue().columns.size(), attributes.size());
                for (size_t column = 0; column < attributes.size(); ++column)
                {
                    CAPTURE(attributes[column]);
                    const auto& rows = table.getValue().columns[column];
                    // Only a column whose prims store one type names it.
                    CHECK_EQ(rows.typeName.value_or("<none>"), attributes[column] == "u" ? "float" : "<none>");
                    for (size_t row = 0; row < paths.size(); ++row)
                    {
                        CAPTURE(paths[row]);
                        const auto alone = context.read(interfaces::Query(paths[row]), attributes[column]);
                        REQUIRE_MESSAGE(alone.hasValue(), (alone ? std::string() : alone.getError().message));
                        const auto expected = std::get<array::Array>(alone.getValue().getStorage()).at(0);
                        REQUIRE_UNARY(rows.rows[row].has_value());
                        CHECK_EQ(rows.rows[row]->dtype(), expected.dtype());
                        CHECK_EQ(rows.rows[row]->shape().shape(), expected.shape().shape());
                        CHECK_EQ(rowNumbers(table.getValue(), column, row),
                                 expected.toDtype(array::Dtype::Float64()).flatten().get<std::vector<double>>());
                    }
                }
            }
        }
        isaacsim::usd::ovstage::closeStage(stageId);
    }

    TEST_CASE("A table without columns lists the selected prims from the stage, with or without an engine")
    {
        const auto checkListed = [](const LocalContext& context)
        {
            const auto listed = context.readAttributes(interfaces::Query(g_kWorld), {});
            REQUIRE_MESSAGE(listed.hasValue(), (listed ? std::string() : listed.getError().message));
            CHECK_EQ(listed.getValue().paths, std::vector<std::string>{ "/World" });
            CHECK(listed.getValue().columns.empty());
            interfaces::Query holding;
            holding.has("weight");
            const auto filtered = context.readAttributes(holding, {});
            REQUIRE_MESSAGE(filtered.hasValue(), (filtered ? std::string() : filtered.getError().message));
            CHECK_EQ(filtered.getValue().paths, std::vector<std::string>{ "/World" });
            // A missing prim fails as absent, as with columns.
            const auto missing =
                context.readAttributes(interfaces::Query(std::vector<std::string>{ "/World", "/Missing" }), {});
            REQUIRE_FALSE(missing.hasValue());
            CHECK_EQ(interfaces::details::getAbsence(missing.getError()), interfaces::details::Absence::ePrim);
        };
        SUBCASE("no simulation and no engine")
        {
            checkListed(*makeWeightedContext());
        }
        SUBCASE("a simulation while no run is in progress, without an engine")
        {
            RunningContext simulated;
            simulated.access->running = false;
            checkListed(*simulated.context);
        }
        SUBCASE("a simulation while no run is in progress, with an engine")
        {
            MockEngine engine;
            RunningContext simulated;
            simulated.access->running = false;
            checkListed(*simulated.context);
        }
    }
}

TEST_SUITE("LocalContext reads for a caller that encodes them later")
{
    TEST_CASE("A listed untimed read names the type its prims store when the call scope asks, and refuses mixed types")
    {
        // `s` has another type on each prim; `c` has another type of one layout on each prim; `u` is float on both; `n`
        // is uint64; `/A` alone has `x`, which `/B` leaves to no value.
        const int64_t stageId = isaacsim::usd::ovstage::importStageFromString(
            ISAACSIM_TEST_STAGE_HEADER
            "def Xform \"A\" {\n    double s = 4\n    color3f c = (1, 2, 3)\n    float u = 1\n    uint64 n = 5\n"
            "    float3 x = (1, 2, 3)\n}\n"
            "def Xform \"B\" {\n    int s = 2\n    float3 c = (4, 5, 6)\n    float u = 2\n    uint64 n = 6\n}\n");
        REQUIRE(stageId >= 0);
        {
            auto borrowed = makeLocalContext(stageId, usd::Backend::eOvStage);
            REQUIRE(borrowed);
            RunningContext simulated(borrowed.getValue());
            simulated.access->running = false;
            auto& context = *simulated.context;
            const interfaces::Query both(std::vector<std::string>{ "/A", "/B" });
            const auto typeOf = [](const interfaces::Result<Values>& read)
            {
                REQUIRE_MESSAGE(read.hasValue(), (read ? std::string() : read.getError().message));
                return read.getValue().getTypeName().value_or("<none>");
            };
            // In process, the reads are unnamed, and mixed types are refused.
            const auto unnamedU = context.read(both, "u");
            CHECK_EQ(typeOf(unnamedU), "<none>");
            const auto mixed = context.read(both, "s");
            REQUIRE_FALSE(mixed.hasValue());
            CHECK_EQ(mixed.getError().code, StatusCode::eInvalidArgument);
            CHECK_FALSE(interfaces::details::isIncompatibleRows(mixed.getError()));
            // Types of one layout read as one unnamed array.
            const auto roles = context.read(both, "c");
            CHECK_EQ(typeOf(roles), "<none>");
            CHECK_EQ(std::get<array::Array>(roles.getValue().getStorage()).flatten().get<std::vector<float>>(),
                     std::vector<float>{ 1, 2, 3, 4, 5, 6 });
            const calls::CallScopeReads named{ /*snapshot=*/false, /*nameStoredTypes=*/true };
            const auto scope = calls::enterCallScope(std::nullopt, nullptr, std::nullopt, named);
            const auto u = context.read(both, "u");
            CHECK_EQ(typeOf(u), "float");
            CHECK_EQ(std::get<array::Array>(u.getValue().getStorage()).flatten().get<std::vector<float>>(),
                     std::get<array::Array>(unnamedU.getValue().getStorage()).flatten().get<std::vector<float>>());
            CHECK_EQ(typeOf(context.read(interfaces::Query(std::vector<std::string>{ "/A" }), "x")), "float3");
            // A single prim's type is its own.
            CHECK_EQ(typeOf(context.read(interfaces::Query(std::vector<std::string>{ "/B" }), "s")), "int");
            const auto refused = context.read(both, "s");
            REQUIRE_FALSE(refused.hasValue());
            CHECK_EQ(refused.getError().code, StatusCode::eInvalidArgument);
            CHECK_FALSE(interfaces::details::isIncompatibleRows(refused.getError()));
            // The scope refuses types of one layout too, which it could not name.
            CHECK_EQ(getStatusCode(context.read(both, "c")), StatusCode::eInvalidArgument);
            // uint64 stays unnamed, as a table leaves it.
            CHECK_EQ(typeOf(context.read(both, "n")), "<none>");
            // A predicate selection is not named.
            CHECK_EQ(typeOf(context.read(interfaces::Query().has("u"), "u")), "<none>");
        }
        isaacsim::usd::ovstage::closeStage(stageId);
    }

    TEST_CASE("A read whose values physics serves does not name a stored type that its rows do not hold")
    {
        MockEngine engine;
        const Uncataloged uncataloged;
        // Physics serves "hooked" as three float32 per prim, whatever the prim stores.
        const std::vector<std::tuple<std::string, Values, std::string>> storedTypes{
            { "double", Values(array::Array(std::vector<double>{ 8.0 })), "<none>" },
            { "float3",
              Values(
                  array::Array(std::vector<float>{ 1.0f, 2.0f, 3.0f }).reshape(array::Shape(std::vector<int64_t>{ 1, 3 }))),
              "float3" },
        };
        for (const auto& [stored, value, named] : storedTypes)
        {
            CAPTURE(stored);
            auto authored = makeAuthoredContext(false);
            REQUIRE_UNARY(authored->createPrimAttribute(g_kWorld, "hooked", stored).hasValue());
            REQUIRE_UNARY(authored->write(g_kWorld, "hooked", value).hasValue());
            REQUIRE_UNARY(authored->finalize().hasValue());
            RunningContext simulated(authored);
            simulated.access->running = false;
            const auto scope =
                calls::enterCallScope(std::nullopt, nullptr, std::nullopt, calls::CallScopeReads{ false, true });
            const auto read = simulated.context->read(g_kWorld, "hooked");
            REQUIRE_MESSAGE(read.hasValue(), (read ? std::string() : read.getError().message));
            CHECK_EQ(read.getValue().getTypeName().value_or("<none>"), named);
        }
    }

    TEST_CASE("Values physics serves from a buffer it reuses are a CPU copy when the call scope asks for a snapshot")
    {
        MockEngine engine;
        const Uncataloged uncataloged;
        auto authored = makeAuthoredContext(false);
        REQUIRE_UNARY(authored->createPrimAttribute(g_kWorld, "hooked", "double").hasValue());
        REQUIRE_UNARY(authored->write(g_kWorld, "hooked", Values(array::Array(std::vector<double>{ 8.0 }))).hasValue());
        REQUIRE_UNARY(authored->finalize().hasValue());
        RunningContext simulated(authored);
        simulated.access->running = false;
        // The engine reads "hooked" into one buffer, which a later step changes in place.
        g_hookedBuffer = makeRows(1, 1.f);
        const auto numbers = [](const interfaces::Result<Values>& read)
        {
            REQUIRE_MESSAGE(read.hasValue(), (read ? std::string() : read.getError().message));
            return std::get<array::Array>(read.getValue().getStorage()).flatten().get<std::vector<float>>();
        };
        // In process, a read is a copy on the engine's device.
        const auto owned = simulated.context->read(g_kWorld, "hooked");
        // A caller that encodes the values once the read returned gets a copy taken under the engine access.
        std::optional<interfaces::Result<Values>> snapshot;
        {
            const auto scope =
                calls::enterCallScope(std::nullopt, nullptr, std::nullopt, calls::CallScopeReads{ true, false });
            snapshot = simulated.context->read(g_kWorld, "hooked");
        }
        CHECK_EQ(std::get<array::Array>(snapshot->getValue().getStorage()).device(), array::Device::Cpu());
        CHECK_EQ(numbers(*snapshot), std::vector<float>{ 1.f, 1.f, 1.f });
        // The step after the read returned, before the caller encodes.
        g_hookedBuffer->set(makeRows(1, 2.f));
        CHECK_EQ(numbers(*snapshot), std::vector<float>{ 1.f, 1.f, 1.f });
        CHECK_EQ(numbers(owned), std::vector<float>{ 1.f, 1.f, 1.f });
        // The engine did change its buffer: a later read returns the new values.
        CHECK_EQ(numbers(simulated.context->read(g_kWorld, "hooked")), std::vector<float>{ 2.f, 2.f, 2.f });
    }
}

namespace
{

/** @brief A USD value type for the generated stages: its name, its element type, components and matrix order. */
struct GeneratedType
{
    std::string name;
    std::string element;
    int components;
    int order;
};

/** @brief Every numeric layout a stored table reads, and `string`, which population stores in the `uint64` layout. */
std::vector<GeneratedType> generatedTypes()
{
    std::vector<GeneratedType> types{
        { "bool", "bool", 1, 0 },       { "uchar", "uchar", 1, 0 },      { "int", "int", 1, 0 },
        { "uint", "uint", 1, 0 },       { "int64", "int64", 1, 0 },      { "uint64", "uint64", 1, 0 },
        { "half", "half", 1, 0 },       { "float", "float", 1, 0 },      { "double", "double", 1, 0 },
        { "timecode", "double", 1, 0 }, { "string", "string", 1, 0 },    { "matrix2d", "double", 4, 2 },
        { "matrix3d", "double", 9, 3 }, { "matrix4d", "double", 16, 4 }, { "frame4d", "double", 16, 4 },
    };
    for (const auto* element : { "int", "half", "float", "double" })
    {
        for (int components = 2; components <= 4; ++components)
        {
            types.push_back({ element + std::to_string(components), element, components, 0 });
        }
    }
    for (const auto& [suffix, element] :
         std::vector<std::pair<std::string, std::string>>{ { "h", "half" }, { "f", "float" }, { "d", "double" } })
    {
        for (const auto& [role, components] : std::vector<std::pair<std::string, int>>{ { "quat", 4 },
                                                                                        { "point3", 3 },
                                                                                        { "vector3", 3 },
                                                                                        { "normal3", 3 },
                                                                                        { "color3", 3 },
                                                                                        { "color4", 4 },
                                                                                        { "texCoord2", 2 },
                                                                                        { "texCoord3", 3 } })
        {
            types.push_back({ role + suffix, element, components, 0 });
        }
    }
    return types;
}

/** @brief One generated value of an element type, in USDA. */
std::string generateElement(const std::string& element, std::mt19937& random)
{
    const auto pick = [&](int low, int high) { return std::uniform_int_distribution<int>(low, high)(random); };
    if (element == "bool")
    {
        return pick(0, 1) ? "1" : "0";
    }
    if (element == "uchar" || element == "uint")
    {
        return std::to_string(pick(0, 250));
    }
    if (element == "uint64")
    {
        const int kind = pick(0, 3);
        return kind == 0 ? "18446744073709551615" : kind == 1 ? "9007199254740993" : std::to_string(pick(0, 99));
    }
    if (element == "int" || element == "int64")
    {
        return std::to_string(pick(-99, 99));
    }
    if (element == "string")
    {
        return "\"s" + std::to_string(pick(0, 5)) + "\"";
    }
    // Quarters, which half precision holds exactly.
    return std::to_string(pick(-40, 40) / 4.0);
}

/** @brief One generated value of a type, in USDA. */
std::string generateValue(const GeneratedType& type, std::mt19937& random)
{
    if (type.components == 1)
    {
        return generateElement(type.element, random);
    }
    const auto tuple = [&](int count)
    {
        std::string text = "(";
        for (int index = 0; index < count; ++index)
        {
            text += (index == 0 ? "" : ", ") + generateElement(type.element, random);
        }
        return text + ")";
    };
    if (type.order == 0)
    {
        return tuple(type.components);
    }
    std::string text = "(";
    for (int row = 0; row < type.order; ++row)
    {
        text += (row == 0 ? "" : ", ") + tuple(type.order);
    }
    return text + ")";
}

/** @brief A generated stage: its USDA and the prims it defines. */
struct GeneratedStage
{
    std::string usda;
    std::vector<std::string> prims;
};

/** @brief Attribute names of the generated stages: generic names, names that schemas declare, and one no prim has. */
const std::vector<std::string> g_kGeneratedNames{
    "a0", "a1", "a2", "a3", "a4", "size", "radius", "inputs:intensity", "never", "guideRadius", "primvars:displayColor"
};

/**
 * @brief Generates prims of several types, typeless ones too, with the generated names on random subsets: per name
 * mostly one type, sometimes another, fixed values and arrays of one length or of random lengths, empty ones included.
 */
GeneratedStage generateStage(std::mt19937& random, size_t primCount)
{
    const auto pick = [&](int low, int high) { return std::uniform_int_distribution<int>(low, high)(random); };
    const auto types = generatedTypes();
    const auto anyType = [&] { return types[static_cast<size_t>(pick(0, static_cast<int>(types.size()) - 1))]; };
    struct Column
    {
        GeneratedType type;
        bool array;
        int length;
    };
    std::map<std::string, Column> columns;
    for (const auto& name : g_kGeneratedNames)
    {
        columns[name] = { anyType(), pick(0, 2) == 0, pick(0, 3) };
    }
    // The schemas' own types, which the light and cube schemas declare with fallbacks.
    columns["size"] = { { "double", "double", 1, 0 }, false, 0 };
    columns["inputs:intensity"] = { { "float", "float", 1, 0 }, false, 0 };
    columns["guideRadius"] = { { "float", "float", 1, 0 }, false, 0 };
    columns["primvars:displayColor"] = { { "color3f", "float", 3, 0 }, true, 1 };
    const std::vector<std::string> primTypes{ "Xform", "Cube", "DomeLight", "DistantLight", "Scope", "" };
    GeneratedStage stage{ ISAACSIM_TEST_STAGE_HEADER, {} };
    for (size_t index = 0; index < primCount; ++index)
    {
        const std::string name = "P" + std::to_string(index);
        const auto& primType = primTypes[static_cast<size_t>(pick(0, static_cast<int>(primTypes.size()) - 1))];
        stage.prims.push_back("/" + name);
        stage.usda += "def " + (primType.empty() ? std::string() : primType + " ") + "\"" + name + "\"\n{\n";
        for (const auto& attribute : g_kGeneratedNames)
        {
            if (attribute == "never" || pick(0, 1) == 0)
            {
                continue;
            }
            auto column = columns[attribute];
            if (pick(0, 6) == 0)
            {
                column = { anyType(), pick(0, 1) == 0, pick(0, 3) };
            }
            const int length = column.array && pick(0, 3) == 0 ? pick(0, 3) : column.length;
            std::string value;
            if (column.array)
            {
                value = "[";
                for (int element = 0; element < length; ++element)
                {
                    value += (element == 0 ? "" : ", ") + generateValue(column.type, random);
                }
                value += "]";
            }
            else
            {
                value = generateValue(column.type, random);
            }
            stage.usda += "    " + column.type.name + (column.array ? "[] " : " ") + attribute + " = " + value + "\n";
        }
        stage.usda += "}\n";
    }
    return stage;
}

/** @brief Native participant whose first activation holds the stage's exclusive use until released. */
class HeldNative final : public interfaces::IParticipant, public isaacsim::common::ovstage::IOrdinalParticipant
{
public:
    interfaces::Result<interfaces::Timestamp> getNextActivationTime() const override
    {
        return m_next.load();
    }

    interfaces::Result<void> close() override
    {
        return {};
    }

    interfaces::Result<void> initializeNative(const isaacsim::common::ovstage::NativeInitialization& /*initialization*/) override
    {
        if (initialized)
        {
            initialized();
        }
        return {};
    }

    interfaces::Result<bool> executeNative(const isaacsim::common::ovstage::NativeActivation& activation) override
    {
        if (!m_held.exchange(true))
        {
            executing.set_value();
            released.wait();
        }
        m_next = activation.time + 10;
        return false;
    }

    /** @brief Set once the first activation holds exclusive use. */
    std::promise<void> executing;
    /** @brief Ends the first activation once ready. */
    std::shared_future<void> released;
    /** @brief Called when the run initializes the participant, if set. */
    std::function<void()> initialized;

private:
    std::atomic<bool> m_held{ false };
    std::atomic<interfaces::Timestamp> m_next{ 0 };
};

/** @brief Runs once, at the next blocking wait, before the wait; set by a test while waitingHook() is installed. */
std::function<void()> g_beforeWait;

/** @brief Blocking-wait hook that runs g_beforeWait first, as another Python thread may run while a caller waits. */
void waitingHook(void* state, void (*wait)(void* state))
{
    if (auto before = std::exchange(g_beforeWait, nullptr))
    {
        before();
    }
    wait(state);
}

/** @brief The numbers of a row, as float64, flattened. */
std::vector<double> numbersOf(const array::Array& row)
{
    return row.toDtype(array::Dtype::Float64()).flatten().get<std::vector<double>>();
}

/**
 * @brief Checks, on a stage imported from @p usda, that the public table read of one attribute gives @p prim's row with
 * the value that a read of @p prim alone gives, and that a stored read which serves the table gives the composed row.
 */
void checkTableRowKept(const std::string& usda,
                       const interfaces::Query& paths,
                       const std::string& attribute,
                       const std::string& prim)
{
    const ImportedStage stage(usda);
    const auto context = stage.borrow();
    const auto lone = context->read(interfaces::Query(prim), attribute);
    REQUIRE(lone);
    const auto loneNumbers = numbersOf(std::get<array::Array>(lone.getValue().getStorage()));
    const auto rowOf = [&](const interfaces::AttributeTable& table) -> const std::optional<array::Array>&
    {
        REQUIRE_EQ(table.columns.size(), 1u);
        const auto found = std::find(table.paths.begin(), table.paths.end(), prim);
        REQUIRE(found != table.paths.end());
        return table.columns[0].rows[static_cast<size_t>(found - table.paths.begin())];
    };
    const auto table = context->readAttributes(paths, { attribute });
    REQUIRE_MESSAGE(table.hasValue(), (table ? std::string() : table.getError().message));
    const auto& row = rowOf(table.getValue());
    REQUIRE(row.has_value());
    CHECK_EQ(numbersOf(*row), loneNumbers);
    // The stored read may decline the table, which is then composed; a table it serves keeps the row.
    const auto prepared = Access::prepare(*context, paths, { attribute });
    REQUIRE(prepared);
    REQUIRE(*prepared);
    const auto served = Access::serve(*context, paths, { attribute }, prepared->getValue());
    if (served)
    {
        const auto composed = Access::compose(*context, paths, { attribute }, prepared->getValue());
        REQUIRE(composed);
        const auto& servedRow = rowOf(*served);
        const auto& composedRow = rowOf(composed.getValue());
        REQUIRE(servedRow.has_value());
        REQUIRE(composedRow.has_value());
        CHECK_EQ(numbersOf(*servedRow), numbersOf(*composedRow));
        CHECK_EQ(numbersOf(*servedRow), loneNumbers);
    }
}

} // namespace

TEST_SUITE("LocalContext stored tables")
{
    TEST_CASE("A served table equals the table the column reads compose, over seeded random stages and requests")
    {
        size_t served = 0;
        size_t composed = 0;
        for (const uint32_t seed : { 11u, 23u, 37u, 41u, 53u })
        {
            CAPTURE(seed);
            std::mt19937 random(seed);
            const auto pick = [&](int low, int high) { return std::uniform_int_distribution<int>(low, high)(random); };
            const auto generated = generateStage(random, 12);
            const ImportedStage stage(generated.usda);
            const auto context = stage.borrow();
            for (int request = 0; request < 80; ++request)
            {
                CAPTURE(request);
                std::vector<std::string> attributes = g_kGeneratedNames;
                std::shuffle(attributes.begin(), attributes.end(), random);
                attributes.resize(static_cast<size_t>(pick(1, 4)));
                interfaces::Query paths;
                if (pick(0, 6) == 0)
                {
                    paths.has(attributes.front());
                }
                else
                {
                    auto prims = generated.prims;
                    std::shuffle(prims.begin(), prims.end(), random);
                    prims.resize(static_cast<size_t>(pick(1, 6)));
                    paths = interfaces::Query(prims);
                }
                switch (checkAgainstComposition(*context, paths, attributes))
                {
                case TableWay::eServed:
                    ++served;
                    break;
                case TableWay::eComposed:
                    ++composed;
                    break;
                case TableWay::eUnprepared:
                    break;
                }
            }
        }
        MESSAGE("served ", served, ", composed ", composed);
        // Both ways are taken often, so the comparison covers each.
        CHECK_GT(served, 100u);
        CHECK_GT(composed, 50u);
    }

    // A table of one attribute whose prims store three layouts, color3f[], half[] and vector3d[] (the last on a
    // typeless prim), keeps the half[] row, which the stored read leaves without a row. The stage is fixed rather than
    // generated, since standard distributions draw different numbers on each standard library.
    constexpr const char* g_kThreeLayoutsUsda = R"(#usda 1.0
(
    upAxis = "Z"
    metersPerUnit = 1
    kilogramsPerUnit = 1
)
def Scope "P1"
{
    color3f[] primvars:displayColor = [(1.25, -7.25, -6.5)]
}
def Xform "P2"
{
    color3f[] primvars:displayColor = [(-7.25, -1.75, -5.5)]
}
def Scope "P3"
{
    color3f[] primvars:displayColor = [(-1.75, -2.25, -4.25)]
}
def "P5"
{
    vector3d[] primvars:displayColor = [(-4.5, -9, 2.75), (6.75, -1.75, -9.25)]
}
def DistantLight "P6"
{
    float inputs:intensity = 6.75
}
def Cube "P7"
{
    half[] primvars:displayColor = [7.75, 7.75, 9.25]
}
def DistantLight "P10"
{
    color3f[] primvars:displayColor = [(7, 1.5, -9.5)]
}
def "P11"
{
    color3f[] primvars:displayColor = [(-6.5, -7.25, -8.5)]
}
)";

    TEST_CASE("A table with three stored layouts keeps the half[] row of a HAS request")
    {
        interfaces::Query paths;
        paths.has("primvars:displayColor");
        checkTableRowKept(g_kThreeLayoutsUsda, paths, "primvars:displayColor", "/P7");
    }

    TEST_CASE("A table with three stored layouts keeps the half[] row of an explicit list")
    {
        const interfaces::Query paths(std::vector<std::string>{ "/P10", "/P7", "/P3", "/P1", "/P2", "/P5", "/P11" });
        checkTableRowKept(g_kThreeLayoutsUsda, paths, "primvars:displayColor", "/P7");
    }

    TEST_CASE("Empty rows of explicit prims find their schemas in the stored read, unless physics may serve schemas")
    {
        // No schema of these prims declares `m` or `n` with a fallback, so every table with an empty row is served.
        const ImportedStage stage(ISAACSIM_TEST_STAGE_HEADER R"usda(def Xform "A"
{
    double m = 1
}
def Cube "B" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "MadeUpAPI"])
{
}
def "C" (prepend apiSchemas = ["ShapingAPI"])
{
    double m = 3
}
def Scope "D"
{
}
def SphereLight "E" (prepend apiSchemas = ["ShapingAPI"])
{
    double m = 5
}
)usda");
        const auto context = stage.borrow();
        const interfaces::Query listed(std::vector<std::string>{ "/D", "/A", "/C", "/B" });
        // An applied schema that declares a fallback for an empty row leaves the table to the column reads.
        CHECK_EQ(checkAgainstComposition(*context, interfaces::Query(std::vector<std::string>{ "/A", "/E" }),
                                         { "m", "inputs:shaping:cone:angle" }),
                 TableWay::eComposed);
        interfaces::Query filtered;
        filtered.has("m");
        const std::vector<std::string> sparse{ "m", "n" };
        NativeReads native(stage.stageId);
        // The native reads of serving a table, which is the table the column reads compose.
        const auto serve = [&](const interfaces::Query& paths) -> std::optional<size_t>
        {
            const auto prepared = Access::prepare(*context, paths, sparse);
            REQUIRE(prepared);
            REQUIRE(*prepared);
            native.reset();
            const auto served = Access::serve(*context, paths, sparse, prepared->getValue());
            const auto reads = native.reads();
            CHECK_EQ(checkAgainstComposition(*context, paths, sparse), served ? TableWay::eServed : TableWay::eComposed);
            return served ? std::optional<size_t>(reads) : std::nullopt;
        };
        // Without an engine, and with one whose catalogs rule out applied schemas: the values' read, a read of the
        // prims without a value alone for each of the two columns, and the structure's.
        CHECK_EQ(serve(listed), std::optional<size_t>(4));
        // A filter's prims are read through the context, as the column reads read them.
        const auto filteredReads = serve(filtered);
        REQUIRE(filteredReads.has_value());
        CHECK_GT(*filteredReads, 2u);
        // The values' read and the read alone of the prims without an `n` (every filtered prim holds an `m`), then
        // those reads of the prims' schemas: the stage does not read the structure that the filter's table would not
        // use.
        {
            const auto prepared = Access::prepare(*context, filtered, sparse);
            REQUIRE(prepared);
            REQUIRE(*prepared);
            native.reset();
            REQUIRE(details::findFallbackDeclarations(filtered, prepared->getValue().selected, { "n" }, *context, *context)
                        .has_value());
            CHECK_EQ(*filteredReads, 2 + native.reads());
        }
        MockEngine engine;
        const auto ordinary = serve(listed);
        CHECK_EQ(ordinary, std::optional<size_t>(4));
        // An entity type whose catalog may expose applied schemas: the context reads each prim's.
        auto& registry = registration::TensorRegistry::getInstance();
        registry.registerEntity(
            g_kEngine, "rigid-body",
            [](const std::vector<std::string>& paths, const std::optional<registration::EntityOptions>&)
            { return std::make_shared<MockBodyView>(paths); },
            std::unordered_set<std::string>{ "transforms", "speeds", "velocities", "broken", "usd-schemas" });
        const auto listedReads = serve(listed);
        REQUIRE(listedReads.has_value());
        CHECK_GT(*listedReads, *ordinary);
        // While a batch holds the engine, its applied schemas are busy: the table is composed, failing as the column
        // reads fail.
        std::optional<TableWay> busy;
        g_onTransformsWrite = [&] { busy = checkAgainstComposition(*context, listed, sparse, false); };
        REQUIRE_UNARY(
            context->writeBatch({ { interfaces::Query("/B"), "transforms", Values(makeRows(1, 3.f)) } }).hasValue());
        REQUIRE(busy.has_value());
        CHECK_EQ(*busy, TableWay::eComposed);
    }

    TEST_CASE("A table of prims read before reuses the stage's native selection, across borrowers and a reopened stage")
    {
        const std::string usda = ISAACSIM_TEST_STAGE_HEADER R"usda(def Xform "A"
{
    double m = 1
}
def Xform "B"
{
    double m = 2
}
)usda";
        const interfaces::Query paths(std::vector<std::string>{ "/B", "/A" });
        // The same paths on a stage opened again after the first closed with its kept selection.
        for (int opened = 0; opened < 2; ++opened)
        {
            CAPTURE(opened);
            const ImportedStage stage(usda);
            auto borrower = stage.borrow();
            NativeReads native(stage.stageId);
            const auto prepared = Access::prepare(*borrower, paths, { "m" });
            REQUIRE(prepared);
            REQUIRE(*prepared);
            REQUIRE(Access::serve(*borrower, paths, { "m" }, prepared->getValue()).has_value());
            CHECK_EQ(native.queries(), 1);
            // The table entry point reads the same prims through the kept selection, creating no native query.
            native.reset();
            REQUIRE_UNARY(borrower->readAttributes(paths, { "m" }).hasValue());
            CHECK_EQ(native.queries(), 0);
            CHECK_EQ(checkAgainstComposition(*borrower, paths, { "m" }), TableWay::eServed);
            // A borrower closed before the stage leaves the selection to the stage's other readers.
            REQUIRE_UNARY(borrower->close().hasValue());
            const auto other = stage.borrow();
            native.reset();
            REQUIRE(Access::serve(*other, paths, { "m" }, prepared->getValue()).has_value());
            CHECK_EQ(native.queries(), 0);
            CHECK_EQ(checkAgainstComposition(*other, paths, { "m" }), TableWay::eServed);
            // An engine attached to the stage, one that simulates another stage, a new engine, and none: each reads the
            // table through the kept selection.
            std::optional<MockEngine> engine;
            for (int event = 0; event < 4; ++event)
            {
                CAPTURE(event);
                if (event == 0 || event == 2)
                {
                    engine.reset();
                    engine.emplace();
                    g_attachedStage = stage.stageId;
                }
                else if (event == 1)
                {
                    g_attachedStage = stage.stageId + 1;
                }
                else
                {
                    engine.reset();
                }
                native.reset();
                REQUIRE(Access::serve(*other, paths, { "m" }, prepared->getValue()).has_value());
                CHECK_EQ(native.queries(), 0);
                CHECK_EQ(checkAgainstComposition(*other, paths, { "m" }), TableWay::eServed);
            }
        }
    }

    TEST_CASE("A composed table keeps the stage's own read of a dense column, and copies the rows physics serves")
    {
        // "guideRadius", which the dome's schema declares with a fallback, leaves the table to the column reads.
        const ImportedStage stage(ISAACSIM_TEST_STAGE_HEADER R"usda(def Xform "A"
{
    float[] big = [1, 2, 3]
}
def DomeLight "Dome"
{
    float[] big = [4, 5, 6]
}
def DomeLight "Lit"
{
    float[] big = [7, 8, 9]
    float guideRadius = 2
}
)usda");
        auto context = stage.borrow();
        const interfaces::Query paths(std::vector<std::string>{ "/A", "/Dome", "/Lit" });
        const auto compose =
            [&](const interfaces::Query& selection, const std::vector<std::string>& attributes, size_t& copied)
        {
            const auto prepared = Access::prepare(*context, selection, attributes);
            REQUIRE(prepared);
            REQUIRE(*prepared);
            CHECK_FALSE(Access::serve(*context, selection, attributes, prepared->getValue()).has_value());
            copied = 0;
            return Access::compose(*context, selection, attributes, prepared->getValue(), &copied);
        };
        size_t copied = 0;
        const auto table = compose(paths, { "big", "guideRadius" }, copied);
        REQUIRE_MESSAGE(table.hasValue(), (table ? std::string() : table.getError().message));
        // The dense column is the stage's own read; the fallback column is read prim by prim.
        CHECK_EQ(copied, 0);
        CHECK_EQ(checkAgainstComposition(*context, paths, { "big", "guideRadius" }), TableWay::eComposed);
        const auto& rows = table.getValue().columns[0].rows;
        REQUIRE_UNARY(rows[1].has_value());
        CHECK_EQ(rows[1]->device(), array::Device::Cpu());
        CHECK_EQ(rows[1]->flatten().get<std::vector<float>>(), std::vector<float>({ 4, 5, 6 }));
        // A later write leaves the rows as read, and they outlive the context.
        REQUIRE_UNARY(context
                          ->write(interfaces::Query("/Dome"), "big",
                                  Values(array::Array(std::vector<float>{ 0, 0, 0 }).reshape(array::Shape({ 1, 3 }))))
                          .hasValue());
        CHECK_EQ(rows[1]->flatten().get<std::vector<float>>(), std::vector<float>({ 4, 5, 6 }));
        REQUIRE_UNARY(context->close().hasValue());
        context.reset();
        CHECK_EQ(rows[2]->flatten().get<std::vector<float>>(), std::vector<float>({ 7, 8, 9 }));
        // A column that schema fallbacks complete is a copy, as physics may have read some of its rows.
        context = stage.borrow();
        const interfaces::Query lights(std::vector<std::string>{ "/Lit", "/Dome" });
        const auto rescued = compose(lights, { "guideRadius", "big" }, copied);
        REQUIRE_MESSAGE(rescued.hasValue(), (rescued ? std::string() : rescued.getError().message));
        CHECK_EQ(copied, 1);
        CHECK_EQ(checkAgainstComposition(*context, lights, { "guideRadius", "big" }), TableWay::eComposed);
        // A column physics serves is a copy.
        MockEngine engine;
        const Uncataloged uncataloged;
        auto authored = makeAuthoredContext(false);
        REQUIRE_UNARY(authored->createPrimAttribute(g_kWorld, "hooked", "double").hasValue());
        REQUIRE_UNARY(authored->write(g_kWorld, "hooked", Values(array::Array(std::vector<double>{ 8.0 }))).hasValue());
        REQUIRE_UNARY(authored->finalize().hasValue());
        RunningContext simulated(authored);
        simulated.access->running = false;
        const auto prepared = Access::prepare(*simulated.context, interfaces::Query(g_kWorld), { "hooked" });
        REQUIRE(prepared);
        REQUIRE(*prepared);
        copied = 0;
        REQUIRE_UNARY(Access::compose(
                          *simulated.context, interfaces::Query(g_kWorld), { "hooked" }, prepared->getValue(), &copied)
                          .hasValue());
        CHECK_EQ(copied, 1);
    }

    TEST_CASE("Every layout, fixed and as arrays, in a column every prim holds, is the table the column reads compose")
    {
        // A dense column is read in one array whose rows must hold the stored type for the column to name it.
        std::mt19937 random(7);
        std::string usda = ISAACSIM_TEST_STAGE_HEADER;
        std::vector<std::string> attributes;
        for (const char* prim : { "P", "Q" })
        {
            usda += "def Xform \"" + std::string(prim) + "\"\n{\n";
            for (const auto& type : generatedTypes())
            {
                usda += "    " + type.name + " f_" + type.name + " = " + generateValue(type, random) + "\n";
                usda += "    " + type.name + "[] a_" + type.name + " = [" + generateValue(type, random) + ", " +
                        generateValue(type, random) + "]\n";
            }
            usda += "}\n";
        }
        for (const auto& type : generatedTypes())
        {
            attributes.push_back("f_" + type.name);
            attributes.push_back("a_" + type.name);
        }
        const ImportedStage stage(usda);
        const auto context = stage.borrow();
        const interfaces::Query paths(std::vector<std::string>{ "/P", "/Q" });
        CHECK_EQ(checkAgainstComposition(*context, paths, attributes), TableWay::eServed);
        for (const auto& attribute : attributes)
        {
            CAPTURE(attribute);
            CHECK_EQ(checkAgainstComposition(*context, paths, { attribute }), TableWay::eServed);
        }
    }

    TEST_CASE("Arrays of different lengths over more than 1024 prims are served as each prim reads them")
    {
        std::string usda = ISAACSIM_TEST_STAGE_HEADER;
        std::vector<std::string> paths;
        for (size_t index = 0; index < 1100; ++index)
        {
            paths.push_back("/P" + std::to_string(index));
            usda += "def Xform \"P" + std::to_string(index) + "\" {\n";
            if (index % 7 != 3)
            {
                usda += "    float[] radii = [";
                for (size_t element = 0; element < index % 4; ++element)
                {
                    usda += (element == 0 ? "" : ", ") + std::to_string(index + element);
                }
                usda += "]\n    string[] names = [\"n" + std::to_string(index % 5) + "\"]\n";
            }
            usda += "    double3 offset = (" + std::to_string(index) + ", 1, 2)\n}\n";
        }
        const ImportedStage stage(usda);
        const auto context = stage.borrow();
        std::mt19937 random(5);
        std::shuffle(paths.begin(), paths.end(), random);
        CHECK_EQ(checkAgainstComposition(*context, interfaces::Query(paths), { "radii", "names", "offset" }),
                 TableWay::eServed);
    }

    TEST_CASE("A row a schema fallback could fill leaves the table to the column reads, which fill it as before")
    {
        const ImportedStage stage(ISAACSIM_TEST_STAGE_HEADER R"usda(def Cube "C1"
{
    double size = 3
}
def Cube "C2"
{
}
def Xform "X"
{
    double size = 4
    float radius = 1
    double light:shaderId = 1
    color3f[] primvars:displayColor = [(1, 0, 0)]
}
def DomeLight "D1"
{
    float inputs:intensity = 2
}
def DomeLight "D2"
{
}
def Xform "U"
{
    uint64 guideRadius = 7
}
def DistantLight "L"
{
}
def DistantLight "L2"
{
    float inputs:angle = 1
}
def "T" (prepend apiSchemas = ["ShapingAPI"])
{
    float radius = 2
}
def Cube "M" (prepend apiSchemas = ["CollectionAPI:a", "CollectionAPI:b"])
{
}
def Xform "K" (prepend apiSchemas = ["UnknownAPI"])
{
    double size = 1
}
)usda");
        const auto context = stage.borrow();
        const auto check =
            [&](const std::vector<std::string>& prims, const std::vector<std::string>& attributes, TableWay way)
        {
            CAPTURE(prims.front());
            CAPTURE(attributes.front());
            CHECK_EQ(checkAgainstComposition(*context, interfaces::Query(prims), attributes), way);
        };
        // Every row holds a value: served, whatever the schemas declare.
        check({ "/C1", "/X", "/K" }, { "size" }, TableWay::eServed);
        // Empty rows on prims whose schemas declare no fallback: served, the rows left empty.
        check({ "/X", "/L" }, { "size" }, TableWay::eServed);
        // Schemas declare `radius` as a double and as a float, so float rows may not hold their prims' types: the
        // column reads check them (details::passesRowTypeGate()).
        check({ "/T", "/X", "/L" }, { "radius" }, TableWay::eComposed);
        // A typeless prim has no definition to give a fallback, though its applied API schemas declare attributes.
        check({ "/T", "/L" }, { "inputs:shaping:cone:angle" }, TableWay::eServed);
        // A fallback declared on any selected prim, also one with a value, leaves the table to the column reads.
        check({ "/X", "/L" }, { "inputs:angle" }, TableWay::eComposed);
        check({ "/L2", "/X" }, { "inputs:angle", "radius" }, TableWay::eComposed);
        check({ "/D1", "/D2" }, { "guideRadius" }, TableWay::eComposed);
        check({ "/U", "/D2" }, { "guideRadius" }, TableWay::eComposed);
        // Multiple-apply and unknown API schemas, served or not, as the column reads compose.
        for (const auto* attribute : { "collection:a:includeRoot", "size", "radius" })
        {
            CAPTURE(attribute);
            static_cast<void>(checkAgainstComposition(
                *context, interfaces::Query(std::vector<std::string>{ "/M", "/K", "/X" }), { attribute }));
        }
        // A text fallback, which the composed table refuses, in both column orders with another fallback.
        check({ "/X", "/L" }, { "light:shaderId" }, TableWay::eComposed);
        check({ "/X", "/L", "/C2" }, { "light:shaderId", "size" }, TableWay::eComposed);
        check({ "/X", "/L", "/C2" }, { "size", "light:shaderId" }, TableWay::eComposed);
        // A declaration without a fallback fills nothing.
        check({ "/X", "/C2" }, { "primvars:displayColor" }, TableWay::eServed);
        // A has() filter is selected again to find the declarations.
        interfaces::Query sized;
        sized.has("size");
        CHECK_EQ(checkAgainstComposition(*context, sized, { "size", "radius" }), TableWay::eComposed);
        CHECK_EQ(checkAgainstComposition(*context, sized, { "size" }), TableWay::eServed);
    }

    TEST_CASE("Physics is checked without a getter: a table it may serve is composed, with today's engine reads")
    {
        MockEngine engine;
        g_hookedReads = 0;
        // A physics context caches the entity types of each selection, so each configuration has its own context.
        const auto makeHooked = []
        {
            auto authored = makeAuthoredContext(false);
            for (const char* attribute : { "weight", "hooked" })
            {
                REQUIRE_UNARY(authored->createPrimAttribute(g_kWorld, attribute, "double").hasValue());
                REQUIRE_UNARY(
                    authored->write(g_kWorld, attribute, Values(array::Array(std::vector<double>{ 8.0 }))).hasValue());
            }
            REQUIRE_UNARY(authored->finalize().hasValue());
            return authored;
        };
        const interfaces::Query paths(g_kWorld);
        {
            // An active engine whose catalogs list neither name for the prim's entity types serves no column.
            RunningContext simulated(makeHooked());
            simulated.access->running = false;
            CHECK_EQ(checkAgainstComposition(*simulated.context, paths, { "weight", "hooked" }), TableWay::eServed);
            CHECK_EQ(g_hookedReads.load(), 0);
        }
        {
            // An entity type without a catalog may expose any name: the table is composed, and reads "hooked" from
            // the engine as often as the column reads alone do.
            const Uncataloged uncataloged;
            RunningContext simulated(makeHooked());
            simulated.access->running = false;
            auto& context = *simulated.context;
            for (const auto& attributes :
                 { std::vector<std::string>{ "weight", "hooked" }, std::vector<std::string>{ "hooked", "weight" } })
            {
                CHECK_EQ(checkAgainstComposition(context, paths, attributes), TableWay::eComposed);
                const auto prepared = Access::prepare(context, paths, attributes);
                REQUIRE(prepared);
                REQUIRE(*prepared);
                g_hookedReads = 0;
                static_cast<void>(Access::compose(context, paths, attributes, prepared->getValue()));
                const int composedReads = g_hookedReads.exchange(0);
                static_cast<void>(context.readAttributes(paths, attributes));
                CHECK_EQ(g_hookedReads.load(), composedReads);
                CHECK_GT(composedReads, 0);
            }
            // While a batch holds the engine, a name it may expose is busy: composed, failing as physics refuses it.
            std::optional<TableWay> busy;
            g_onTransformsWrite = [&] {
                busy = checkAgainstComposition(context, paths, { "weight", "hooked" }, false);
            };
            REQUIRE_UNARY(
                context.writeBatch({ { interfaces::Query(g_kWorld), "transforms", Values(makeRows(1, 3.f)) } }).hasValue());
            REQUIRE(busy.has_value());
            CHECK_EQ(*busy, TableWay::eComposed);
            // An engine attached to another stage serves nothing on this one.
            g_attachedStage = context.getStageId() + 1000;
            CHECK_EQ(checkAgainstComposition(context, paths, { "weight", "hooked" }), TableWay::eServed);
            g_attachedStage = 0;
        }
        {
            // A view the context's column reads cached keeps serving its name after the factory is replaced with a
            // catalog that omits it, without a simulation event that drops the view: the table is composed, as before.
            const Uncataloged uncataloged;
            RunningContext simulated(makeHooked());
            simulated.access->running = false;
            auto& context = *simulated.context;
            CHECK_EQ(checkAgainstComposition(context, paths, { "weight", "hooked" }), TableWay::eComposed);
            registration::TensorRegistry::getInstance().registerEntity(
                g_kEngine, "custom",
                [](const std::vector<std::string>& selected, const std::optional<registration::EntityOptions>&)
                { return std::make_shared<MockBodyView>(selected); },
                std::unordered_set<std::string>{});
            g_hookedReads = 0;
            CHECK_EQ(checkAgainstComposition(context, paths, { "weight", "hooked" }), TableWay::eComposed);
            CHECK_GT(g_hookedReads.load(), 0);
        }
        {
            // While a batch holds the engine, names its catalogs rule out are served.
            RunningContext simulated(makeHooked());
            simulated.access->running = false;
            auto& context = *simulated.context;
            std::optional<TableWay> ruledOut;
            g_onTransformsWrite = [&] { ruledOut = checkAgainstComposition(context, paths, { "weight" }, false); };
            REQUIRE_UNARY(
                context.writeBatch({ { interfaces::Query(g_kWorld), "transforms", Values(makeRows(1, 3.f)) } }).hasValue());
            REQUIRE(ruledOut.has_value());
            CHECK_EQ(*ruledOut, TableWay::eServed);
        }
        g_hookedReads = 0;
        // A resolver that fails leaves the table to the column reads, which report what they report.
        auto& registry = registration::TensorRegistry::getInstance();
        registry.unregisterEntityTypeResolver(g_kEngine);
        registry.registerEntityTypeResolver(g_kEngine,
                                            [](const std::vector<std::string>&) -> std::vector<std::string>
                                            { throw std::runtime_error("resolver failure"); });
        RunningContext resolving(makeWeightedContext());
        resolving.access->running = false;
        CHECK_EQ(checkAgainstComposition(*resolving.context, paths, { "weight" }, false), TableWay::eComposed);
        registry.unregisterEntityTypeResolver(g_kEngine);
        MockEngine::registerResolver();
        CHECK_EQ(g_hookedReads.load(), 0);
    }

    TEST_CASE("Text, multi-array, declared-only, missing prims, structure and converted names are composed as before")
    {
        const ImportedStage stage(ISAACSIM_TEST_STAGE_HEADER R"usda(def Xform "A"
{
    double m = 1
    token t = "yo"
    asset s = @a.usd@
    double3 xformOp:translate = (1, 2, 3)
    uniform token[] xformOpOrder = ["xformOp:translate"]
    rel r = </B>
}
def Xform "B"
{
    double m = 2
    double n = 3
}
)usda");
        const auto context = stage.borrow();
        // A request the checks before the columns refuse, or leave to physics, is not served either.
        const auto check = [&](const interfaces::Query& paths, const std::vector<std::string>& attributes, TableWay way)
        {
            CAPTURE(attributes.size());
            CAPTURE((attributes.empty() ? std::string() : attributes.back()));
            CHECK_EQ(checkAgainstComposition(*context, paths, attributes) == TableWay::eServed, way == TableWay::eServed);
        };
        const interfaces::Query both(std::vector<std::string>{ "/A", "/B" });
        check(both, { "m" }, TableWay::eServed);
        // The stage's local transform is a stored value like any other.
        check(interfaces::Query(std::vector<std::string>{ "/A" }), { "m", "omni:xform" }, TableWay::eServed);
        for (const auto* name : { "t", "s", "r" })
        {
            check(both, { "m", name }, TableWay::eComposed);
        }
        // Structure, names the context generates or converts, progression values and selector patterns.
        for (const auto* name : { "usd-prim-type", "xform:local:translation", "xform:world:position",
                                  "rigid-body:transforms", "rigid-body:masses", "__sp:roleCount", "m*" })
        {
            check(both, { "m", name }, TableWay::eComposed);
        }
        // A missing prim, also before a text column, the root, property and variant paths.
        check(interfaces::Query(std::vector<std::string>{ "/A", "/Missing" }), { "m" }, TableWay::eComposed);
        check(interfaces::Query(std::vector<std::string>{ "/A", "/Missing" }), { "m", "t" }, TableWay::eComposed);
        check(interfaces::Query(std::vector<std::string>{ "/", "/A" }), { "m" }, TableWay::eComposed);
        check(interfaces::Query(std::vector<std::string>{ "/A.m" }), { "m" }, TableWay::eComposed);
        check(interfaces::Query(std::vector<std::string>{ "/A{v=x}" }), { "m" }, TableWay::eComposed);
        // No column, no prim, and a filter that selects none.
        check(both, {}, TableWay::eComposed);
        // physics takes a batch of an empty path list, so only the stage's composition is compared.
        CHECK_EQ(checkAgainstComposition(*context, interfaces::Query(std::vector<std::string>{}), { "m" }, false),
                 TableWay::eComposed);
        interfaces::Query none;
        none.has("never");
        check(none, { "m" }, TableWay::eComposed);
        // A prim that declares a type without a value, and a name that holds several arrays per prim.
        REQUIRE_UNARY(context->createPrimAttribute(std::string("/B"), "declared", "double").hasValue());
        check(both, { "m", "declared" }, TableWay::eComposed);
        check(interfaces::Query(std::vector<std::string>{ "/A" }), { "declared" }, TableWay::eServed);
        const array::Array row(std::vector<float>{ 1.f, 2.f });
        REQUIRE_UNARY(context->write(both, "samples", Values(Values::ArrayList{ row, row })).hasValue());
        check(both, { "m", "samples" }, TableWay::eComposed);
        // A removed attribute leaves the prim without a value, a prim removed and defined again holds none.
        REQUIRE_UNARY(context->removePrimAttribute(std::string("/B"), "m").hasValue());
        check(both, { "m", "n" }, TableWay::eServed);
        REQUIRE_UNARY(context->removePrim(std::string("/B")).hasValue());
        check(both, { "m" }, TableWay::eComposed);
        REQUIRE_UNARY(context->definePrim(std::string("/B"), "Xform").hasValue());
        check(both, { "m", "n" }, TableWay::eServed);
    }

    TEST_CASE("A served table is served in every state that reads the stage, with the time read before its columns")
    {
        {
            // Finalized, without a simulation.
            const auto context = makeWeightedContext();
            CHECK_EQ(checkAgainstComposition(*context, interfaces::Query(g_kWorld), { "weight" }), TableWay::eServed);
        }
        {
            // A simulation before its first start, whose table time is zero.
            SimulatedContext simulated;
            auto& context = *simulated.context;
            REQUIRE_UNARY(context.createPrimAttribute(g_kWorld, "weight", "double").hasValue());
            REQUIRE_UNARY(context.write(g_kWorld, "weight", Values(array::Array(std::vector<double>{ 2.0 }))).hasValue());
            CHECK_EQ(checkAgainstComposition(context, interfaces::Query(g_kWorld), { "weight" }), TableWay::eServed);
            const auto table = context.readAttributes(interfaces::Query(g_kWorld), { "weight" });
            REQUIRE(table);
            CHECK_EQ(table.getValue().time, 0);
        }
        RunningContext simulated;
        auto& context = *simulated.context;
        simulated.access->running = false;
        const interfaces::Query paths(g_kWorld);
        // Paused.
        CHECK_EQ(checkAgainstComposition(context, paths, { "weight" }), TableWay::eServed);
        const auto paused = context.readAttributes(paths, { "weight" });
        REQUIRE(paused);
        CHECK_EQ(paused.getValue().time, RunningContext::s_kPublishedTime);
        CHECK_EQ(rowNumbers(paused.getValue(), 0, 0), std::vector<double>{ 8.0 });
        // Inside an activation, at the activation's time.
        const isaacsim::usd::ovstage::ActivationScope activation(
            context.getStageId(), &simulated.owner, isaacsim::usd::ovstage::ActivationKind::eShared);
        CHECK_EQ(checkAgainstComposition(context, paths, { "weight" }), TableWay::eServed);
        const auto inside = context.readAttributes(paths, { "weight" });
        REQUIRE(inside);
        CHECK_EQ(inside.getValue().time, RunningContext::s_kPublishedTime);
    }

    TEST_CASE("A served table reads the latest values, declines a change not yet sealed, and keeps CPU copies")
    {
        const int64_t stageId = importStage(ISAACSIM_TEST_STAGE_HEADER
                                            "def Xform \"A\" {\n double m = 1\n float3 v = (1, 2, 3)\n}\n"
                                            "def Xform \"B\" {\n double m = 2\n float3 v = (4, 5, 6)\n}\n");
        auto borrowed = makeLocalContext(stageId, usd::Backend::eOvStage);
        REQUIRE(borrowed);
        auto context = std::move(borrowed.getValue());
        const interfaces::Query both(std::vector<std::string>{ "/A", "/B" });
        const std::vector<std::string> attributes{ "m", "v" };
        REQUIRE_UNARY(context->write(both, "m", Values(array::Array(std::vector<double>{ 5.0, 6.0 }))).hasValue());
        CHECK_EQ(checkAgainstComposition(*context, both, attributes), TableWay::eServed);
        auto table = context->readAttributes(both, attributes);
        REQUIRE(table);
        CHECK_EQ(rowNumbers(table.getValue(), 0, 1), std::vector<double>{ 6.0 });
        // A native change not yet sealed fails the stored read of its attribute, so the request is left to the column
        // reads; another attribute is still served.
        auto created = isaacsim::usd::ovstage::WorldState::create(stageId);
        REQUIRE(created);
        auto state = std::move(created.getValue());
        const auto ordinal = state->getWriteFloor().getValue() + 1;
        REQUIRE(state->write(Paths{ "/A" }, "m", Values(array::Array(std::vector<double>{ 7.0 })), ordinal));
        const auto prepared = Access::prepare(*context, both, attributes);
        REQUIRE(prepared);
        REQUIRE(*prepared);
        CHECK_FALSE(Access::serve(*context, both, attributes, prepared->getValue()).has_value());
        CHECK(Access::serve(*context, both, { "v" }, prepared->getValue()).has_value());
        REQUIRE(state->advanceWriteFloor(ordinal, isaacsim::usd::ovstage::SealedWrites::eWorldStateOnly));
        state.reset();
        CHECK_EQ(checkAgainstComposition(*context, both, attributes), TableWay::eServed);
        const auto sealed = context->readAttributes(both, attributes);
        REQUIRE(sealed);
        CHECK_EQ(rowNumbers(sealed.getValue(), 0, 0), std::vector<double>{ 7.0 });
        // The rows are copies on the CPU: a later write leaves them, and they outlive the table and the stage's use.
        CHECK_EQ(table.getValue().columns[1].rows[0]->device(), array::Device::Cpu());
        REQUIRE_UNARY(context->write(both, "v", Values(makeRows(2, 9.f))).hasValue());
        CHECK_EQ(rowNumbers(table.getValue(), 1, 0), std::vector<double>{ 1.0, 2.0, 3.0 });
        const auto kept = table.getValue().columns[1].rows[1];
        table = TableResult(interfaces::AttributeTable{});
        context.reset();
        isaacsim::usd::ovstage::closeStage(stageId);
        REQUIRE(kept.has_value());
        CHECK_EQ(kept->toDtype(array::Dtype::Float64()).flatten().get<std::vector<double>>(),
                 std::vector<double>{ 4.0, 5.0, 6.0 });
    }

    TEST_CASE(
        "The tables a context serves are the stored read's: rows of a dense column larger than 64 KiB each own theirs")
    {
        // The column reads copy a dense column into one array that its rows view, while the stored read copies such
        // large rows each alone: how rows share allocations is not promised, so it only tells which way served.
        std::string values;
        for (int element = 0; element < 20000; ++element)
        {
            values += (element == 0 ? "" : ", ") + std::to_string(element % 7);
        }
        const ImportedStage stage(ISAACSIM_TEST_STAGE_HEADER "def Xform \"A\" {\n float[] big = [" + values + "]\n}\n" +
                                  "def Xform \"B\" {\n float[] big = [" + values + "]\n}\n");
        const auto context = stage.borrow();
        const interfaces::Query both(std::vector<std::string>{ "/A", "/B" });
        const auto shared = [](const interfaces::AttributeTable& table)
        { return table.columns[0].rows[0]->buffer() == table.columns[0].rows[1]->buffer(); };
        const auto prepared = Access::prepare(*context, both, { "big" });
        REQUIRE(prepared);
        REQUIRE(*prepared);
        const auto served = Access::serve(*context, both, { "big" }, prepared->getValue());
        REQUIRE(served.has_value());
        const auto composed = Access::compose(*context, both, { "big" }, prepared->getValue());
        REQUIRE(composed);
        REQUIRE_FALSE(shared(*served));
        REQUIRE_UNARY(shared(composed.getValue()));
        const auto table = context->readAttributes(both, { "big" });
        REQUIRE(table);
        CHECK_FALSE(shared(table.getValue()));
    }

    TEST_CASE("Served tables that overlap writes, structure changes and close() neither deadlock nor mix up rows")
    {
        // Each cell holds values of its own: the tenths digit names the prim and the column, so a row read for another
        // prim or column fails, while a later write to the same cell may show.
        const ImportedStage stage(ISAACSIM_TEST_STAGE_HEADER
                                  "def Xform \"A\" {\n double m = 0.1\n double n = 0.3\n}\n"
                                  "def Xform \"B\" {\n double m = 0.2\n double n = 0.4\n}\n");
        auto reader = stage.borrow();
        auto writer = stage.borrow();
        const interfaces::Query both(std::vector<std::string>{ "/A", "/B" });
        std::atomic<bool> done{ false };
        // Set once the writes are done; the reader then reports its first table read wholly after them.
        std::atomic<bool> written{ false };
        std::promise<void> tableAfterWrites;
        auto tableAfterWritesRead = tableAfterWrites.get_future();
        std::vector<std::string> escaped;
        auto reads = std::async(
            std::launch::async,
            [&]
            {
                bool reported = false;
                while (!done)
                {
                    const bool afterWrites = written;
                    std::optional<TableResult> read;
                    try
                    {
                        read = reader->readAttributes(both, { "m", "n" });
                    }
                    catch (const interfaces::Status& status)
                    {
                        escaped.push_back(status.message);
                        continue;
                    }
                    const auto& table = *read;
                    if (!table)
                    {
                        continue;
                    }
                    // Each row holds a value one write wrote to that cell, or none for a value removed meanwhile.
                    for (size_t column = 0; column < 2; ++column)
                    {
                        const auto& rows = table.getValue().columns[column].rows;
                        for (size_t prim = 0; prim < rows.size(); ++prim)
                        {
                            if (rows[prim])
                            {
                                const auto value =
                                    rows[prim]->toDtype(array::Dtype::Float64()).flatten().get<std::vector<double>>();
                                REQUIRE_EQ(value.size(), 1u);
                                CHECK_EQ(
                                    std::lround(value.front() * 10.0) % 10, static_cast<long>(1 + 2 * column + prim));
                            }
                        }
                    }
                    if (afterWrites && !reported)
                    {
                        reported = true;
                        tableAfterWrites.set_value();
                    }
                }
            });
        // Stops the reader on every way out, also a failed check; a deadlock fails through the test runner's timeout.
        struct StopReader
        {
            std::atomic<bool>& done;
            std::future<void>& reads;
            ~StopReader()
            {
                done = true;
                if (reads.valid())
                {
                    reads.wait();
                }
            }
        } stop{ done, reads };
        for (int round = 0; round < 40; ++round)
        {
            const auto base = static_cast<double>(round + 1);
            static_cast<void>(
                writer->write(both, "m", Values(array::Array(std::vector<double>{ base + 0.1, base + 0.2 }))));
            static_cast<void>(
                reader->write(both, "n", Values(array::Array(std::vector<double>{ base + 0.3, base + 0.4 }))));
            static_cast<void>(writer->definePrim(std::string("/C"), "Xform"));
            static_cast<void>(writer->createPrimAttribute(std::string("/C"), "m", "double"));
            static_cast<void>(writer->removePrim(std::string("/C")));
            static_cast<void>(writer->removePrimAttribute(std::string("/B"), "n"));
            static_cast<void>(writer->createPrimAttribute(std::string("/B"), "n", "double"));
            static_cast<void>(
                writer->write(std::string("/B"), "n", Values(array::Array(std::vector<double>{ base + 0.4 }))));
        }
        // Reads that overlap a write may all be declined, so a table read after the writes is checked before the
        // contexts close.
        written = true;
        REQUIRE_EQ(tableAfterWritesRead.wait_for(std::chrono::seconds(60)), std::future_status::ready);
        // A close() of the other context, then of the reading one, while tables are read.
        REQUIRE_UNARY(writer->close().hasValue());
        REQUIRE_UNARY(reader->close().hasValue());
        done = true;
        reads.get();
        // The only status that leaves readAttributes() is the column reads' type lookup of a value written meanwhile,
        // which the table composed column by column lets escape on the baseline too; the served read declines on it.
        for (const auto& message : escaped)
        {
            CAPTURE(message);
            CHECK_UNARY(message.find("unsealed change") != std::string::npos ||
                        message.find("outstanding write") != std::string::npos);
        }
    }
}

TEST_SUITE("LocalContext over a simulation's stage")
{
    TEST_CASE("A batch the run takes takes its values as they were when it was called, though it waits for a publication")
    {
        // The write waits while a native participant's activation holds the stage; the hook changes the borrowed
        // buffer then, as another Python thread may while a caller that held the interpreter lock waits without it.
        using Write = std::function<interfaces::Result<void>(LocalContext&, const array::Array&)>;
        const std::vector<std::tuple<std::string, Write, std::string>> writes{
            // A batch that the run takes as one input once the step it waited for has ended.
            { "paused batch",
              [](LocalContext& context, const array::Array& buffer)
              {
                  return context.writeBatch(
                      { { interfaces::Query("/Body"), "value", Values(buffer) },
                        { interfaces::Query("/Body"), "other", Values(array::Array(std::vector<float>{ 1.0f })) } });
              },
              "value" },
        };
        for (const auto& [name, write, stored] : writes)
        {
            CAPTURE(name);
            const auto stageId = isaacsim::usd::ovstage::importStageFromString(
                ISAACSIM_TEST_STAGE_HEADER
                "def Cube \"Body\" (prepend apiSchemas = [\"PhysicsRigidBodyAPI\", \"PhysicsMassAPI\"])\n"
                "{\n    float physics:mass = 2\n}\n");
            REQUIRE(stageId >= 0);
            {
                auto context = makeLocalContext(stageId, usd::Backend::eOvStage).getValue();
                auto simulation = isaacsim::simulation::makeSimulation(stageId).getValue();
                REQUIRE(simulation->create());
                auto participant = std::make_shared<HeldNative>();
                std::promise<void> release;
                participant->released = release.get_future().share();
                auto executing = participant->executing.get_future();
                REQUIRE(simulation->attachParticipant("held", participant, 1));
                std::future<interfaces::Result<void>> stepping;
                // Declared after the step, so a failed check releases the activation before the step is joined, and
                // removes the hook for the tests that follow.
                struct Teardown
                {
                    std::promise<void>& release;
                    bool released = false;
                    void releaseOnce()
                    {
                        if (!std::exchange(released, true))
                        {
                            release.set_value();
                        }
                    }
                    ~Teardown()
                    {
                        g_beforeWait = nullptr;
                        isaacsim::usd::ovstage::exchangeBlockingWaitHook(&waitingHook, nullptr);
                        releaseOnce();
                    }
                } teardown{ release };
                stepping = std::async(std::launch::async, [&] { return simulation->stepTo(10); });
                REQUIRE(executing.wait_for(std::chrono::seconds(10)) == std::future_status::ready);
                auto buffer = array::Array(std::vector<float>{ 5.0f });
                REQUIRE(isaacsim::usd::ovstage::exchangeBlockingWaitHook(nullptr, &waitingHook));
                g_beforeWait = [&]
                {
                    *static_cast<float*>(buffer.data()) = 99.0f;
                    teardown.releaseOnce();
                };
                const auto written = write(*context, buffer);
                const bool waited = !g_beforeWait;
                teardown.releaseOnce();
                CHECK(waited);
                REQUIRE_MESSAGE(written.hasValue(), (written ? std::string() : written.getError().message));
                REQUIRE(stepping.get());
                REQUIRE(simulation->stepTo(30));
                const auto read = readStored(stageId, interfaces::Query("/Body"), stored);
                REQUIRE_MESSAGE(read.hasValue(), (read ? std::string() : read.getError().message));
                const auto& storage = read.getValue().getStorage();
                const auto* arrays = std::get_if<Values::ArrayList>(&storage);
                REQUIRE((arrays ? arrays->size() == 1 : std::holds_alternative<array::Array>(storage)));
                CHECK((arrays ? arrays->front() : std::get<array::Array>(storage))
                          .flatten()
                          .toDtype(array::Dtype::Float32())
                          .get<std::vector<float>>() == std::vector<float>{ 5.0f });
                REQUIRE(simulation->close());
            }
            isaacsim::usd::ovstage::closeStage(stageId);
        }
    }
}

namespace isaacsim
{
namespace context
{
namespace local
{
namespace details
{
/** @brief Test seam that LocalContext befriends: skips and counts its memo of published structure reads. */
struct StructureMemoAccess
{
    static void bypass(const LocalContext& context, bool skip)
    {
        context._bypassStructureMemo(skip);
    }

    static std::pair<size_t, size_t> counts(const LocalContext& context)
    {
        return context._structureMemoCounts();
    }
};
} // namespace details
} // namespace local
} // namespace context
} // namespace isaacsim

namespace
{

/** @brief A text description of a read's whole result: values, type name, timestamps, rows, or the failure. */
std::string describeValues(const Values& values)
{
    std::string text = "type=" + values.getTypeName().value_or("<none>") + " ";
    std::visit(
        [&](const auto& storage)
        {
            using Storage = std::decay_t<decltype(storage)>;
            if constexpr (std::is_same_v<Storage, array::Array>)
            {
                text += "array dtype=" + storage.dtype().toString() + " shape=";
                for (const auto extent : storage.shape().shape())
                {
                    text += std::to_string(extent) + ",";
                }
                text += " values=";
                for (const auto value :
                     storage.flatten().toDtype(array::Dtype::Float64()).template get<std::vector<double>>())
                {
                    text += std::to_string(value) + ",";
                }
            }
            else if constexpr (std::is_same_v<Storage, Values::StringList>)
            {
                text += "strings=";
                for (const auto& item : storage)
                {
                    text += item + ",";
                }
            }
            else if constexpr (std::is_same_v<Storage, Values::NestedStringList>)
            {
                text += "lists=";
                for (const auto& list : storage)
                {
                    text += "[";
                    for (const auto& item : list)
                    {
                        text += item + ",";
                    }
                    text += "]";
                }
            }
            else
            {
                text += "other";
            }
        },
        values.getStorage());
    return text;
}

std::string describeFailure(const interfaces::Status& status)
{
    std::string text = "failure code=" + std::to_string(static_cast<int>(status.code)) + " message=" + status.message;
    for (const auto& [key, detail] : status.details)
    {
        text += " " + key + "=";
        std::visit(
            [&](const auto& value)
            {
                using Detail = std::decay_t<decltype(value)>;
                if constexpr (std::is_same_v<Detail, std::string>)
                {
                    text += value;
                }
                else
                {
                    text += std::to_string(value);
                }
            },
            detail);
    }
    return text;
}

std::string describe(const interfaces::Result<Values>& read)
{
    return read ? describeValues(read.getValue()) : describeFailure(read.getError());
}

std::string describe(const interfaces::Result<interfaces::TimestampedValues>& read)
{
    if (!read)
    {
        return describeFailure(read.getError());
    }
    std::string text = describeValues(read.getValue().values) + " times=";
    for (const auto time : read.getValue().timestamps)
    {
        text += std::to_string(time) + ",";
    }
    return text;
}

std::string describeTable(const interfaces::Result<interfaces::AttributeTable>& read)
{
    if (!read)
    {
        return describeFailure(read.getError());
    }
    const auto& table = read.getValue();
    std::string text = "time=" + std::to_string(table.time) + " paths=";
    for (const auto& path : table.paths)
    {
        text += path + ",";
    }
    for (const auto& column : table.columns)
    {
        text += " column " + column.attribute + " type=" + column.typeName.value_or("<none>") + ":";
        for (const auto& row : column.rows)
        {
            text += row ? describeValues(Values(*row)) : std::string("<empty>");
            text += ";";
        }
    }
    return text;
}

/**
 * @brief A running context over DomeLight prims, two with a guide radius and two without, a cube, an Xform and a prim
 * without a type, which publishes as RunningContext does.
 */
std::shared_ptr<LocalContext> makeStructureContext()
{
    auto authored = makeAuthoredContext(false);
    for (const auto* light : { "/A1", "/A2", "/U1", "/U2" })
    {
        REQUIRE_UNARY(authored->definePrim(std::string(light), "DomeLight").hasValue());
    }
    for (const auto* light : { "/A1", "/A2" })
    {
        REQUIRE_UNARY(
            authored->write(std::string(light), "guideRadius", Values(array::Array(std::vector<float>{ 4.f }))).hasValue());
    }
    REQUIRE_UNARY(authored->definePrim(std::string("/C"), "Cube").hasValue());
    REQUIRE_UNARY(authored->definePrim(std::string("/X"), "Xform").hasValue());
    REQUIRE_UNARY(authored->definePrim(std::string("/T"), "").hasValue());
    REQUIRE_UNARY(authored->finalize().hasValue());
    return authored;
}

} // namespace

TEST_SUITE("LocalContext structure memo")
{
    using MemoAccess = isaacsim::context::local::details::StructureMemoAccess;

    TEST_CASE("Published reads of a prim's structure are read once per published state")
    {
        RunningContext simulated(makeStructureContext());
        simulated.access->running = true;
        auto& context = *simulated.context;
        const interfaces::Query light(std::vector<std::string>{ "/U1" });
        const auto counted = [&](const auto& read, size_t hits, size_t misses)
        {
            const auto before = MemoAccess::counts(context);
            read();
            const auto after = MemoAccess::counts(context);
            CHECK_EQ(after.first - before.first, hits);
            CHECK_EQ(after.second - before.second, misses);
        };
        // A fallback reads the prim's type and applied schemas, once.
        const auto fallback = [&]() { REQUIRE_UNARY(context.read(light, "guideRadius").hasValue()); };
        counted(fallback, 0, 2);
        counted(fallback, 2, 0);
        counted([&]() { REQUIRE_UNARY(context.readWithTimestamps(light, "guideRadius").hasValue()); }, 2, 0);
        // Another attribute of the prim reads the same structure.
        counted([&]() { CHECK_FALSE(context.read(light, "nope").hasValue()); }, 2, 0);
        // At the latest time the state is the same; a later publication seals another state, read again.
        counted([&]() { REQUIRE_UNARY(context.read(light, "guideRadius", RunningContext::s_kPublishedTime).hasValue()); },
                2, 0);
        simulated.publish(Paths{ "/A1" }, "guideRadius", Values(array::Array(std::vector<float>{ 5.f })),
                          RunningContext::s_kPublishedTime + 1);
        counted(fallback, 0, 2);
        counted(fallback, 2, 0);
        // An older time is not the latest published state; nothing is kept for it.
        counted([&]() { context.read(light, "guideRadius", RunningContext::s_kPublishedTime); }, 0, 2);
        counted([&]() { context.read(light, "guideRadius", RunningContext::s_kPublishedTime); }, 0, 2);
        // A structural change sealed at its own ordinal, before the run starts, leaves the latest state answerable.
        REQUIRE_UNARY(context.applyApi(interfaces::Query(std::vector<std::string>{ "/U2" }), "PhysicsMassAPI").hasValue());
        counted(fallback, 0, 2);
        counted(fallback, 2, 0);
        // Skipped, the memo neither answers nor reads.
        MemoAccess::bypass(context, true);
        counted(fallback, 0, 0);
        MemoAccess::bypass(context, false);
        counted(fallback, 2, 0);
    }

    TEST_CASE("A selection's type and applied schemas are kept together up to the memo's bound of 65536 paths")
    {
        RunningContext simulated(makeStructureContext());
        simulated.access->running = true;
        auto& context = *simulated.context;
        // A path list counts once toward the bound, so both reads of a list of more than half of it stay kept.
        for (const size_t count : { size_t(40000), size_t(65536), size_t(65537) })
        {
            CAPTURE(count);
            const interfaces::Query many(std::vector<std::string>(count, "/U1"));
            const auto fallback = [&]() { REQUIRE_UNARY(context.read(many, "guideRadius").hasValue()); };
            const auto before = MemoAccess::counts(context);
            fallback();
            fallback();
            const auto after = MemoAccess::counts(context);
            const bool kept = count <= 65536;
            CHECK_EQ(after.first - before.first, kept ? 2 : 0);
            CHECK_EQ(after.second - before.second, kept ? 2 : 0);
        }
    }

    TEST_CASE("A kept structure read is not answered for an older time or while a structural change is unsealed")
    {
        RunningContext simulated(makeStructureContext());
        simulated.access->running = true;
        auto& context = *simulated.context;
        const interfaces::Query light(std::vector<std::string>{ "/U1" });
        const auto same = [&](const auto& read)
        {
            const auto kept = describe(read());
            MemoAccess::bypass(context, true);
            const auto fresh = describe(read());
            MemoAccess::bypass(context, false);
            CHECK_EQ(kept, fresh);
            return kept;
        };
        // A schema applied to the prim before the run starts declares a fallback only that prim's schemas declare.
        REQUIRE_UNARY(context.applyApi(light, "PhysicsMassAPI").hasValue());
        const auto applied =
            static_cast<interfaces::Timestamp>(simulated.state->getWriteFloor().getValue() - simulated.timeZeroOrdinal);
        REQUIRE_UNARY(context.read(light, "physics:density", applied).hasValue());
        // Removing it seals a newer state; the older time reads its own state, which no longer holds the schema.
        REQUIRE_UNARY(context.removeApi(light, "PhysicsMassAPI").hasValue());
        same([&]() { return context.read(light, "physics:density", applied); });
        same([&]() { return context.read(light, "physics:density"); });
        // A removal through the run's world state, before its seal, makes the kept structure unread.
        REQUIRE_UNARY(context.read(light, "guideRadius").hasValue());
        const auto removal = simulated.state->getWriteFloor().getValue() + 1;
        REQUIRE_UNARY(simulated.state->removePrims({ "/U1" }, removal).hasValue());
        same([&]() { return context.read(light, "guideRadius"); });
        same([&]() { return context.readWithTimestamps(light, "guideRadius"); });
        REQUIRE_UNARY(simulated.state->advanceWriteFloor(removal).hasValue());
        same([&]() { return context.read(light, "guideRadius"); });
        // So does a write of a prim's applied schemas that the run's world state has not sealed yet.
        const interfaces::Query other(std::vector<std::string>{ "/U2" });
        REQUIRE_UNARY(context.read(other, "guideRadius").hasValue());
        const auto schemas = simulated.state->getWriteFloor().getValue() + 1;
        REQUIRE_UNARY(simulated.state
                          ->write(Paths{ "/U2" }, "usd-metadata:apiSchemas",
                                  Values(Values::NestedStringList{ { "PhysicsMassAPI" } }), schemas)
                          .hasValue());
        const auto before = MemoAccess::counts(context);
        same([&]() { return context.read(other, "physics:density"); });
        same([&]() { return context.read(other, "guideRadius"); });
        CHECK_EQ(MemoAccess::counts(context).first, before.first);
        REQUIRE_UNARY(simulated.state->advanceWriteFloor(schemas).hasValue());
        same([&]() { return context.read(other, "physics:density"); });
    }

    TEST_CASE("Kept structure reads answer tables and the pseudo-root as reads without them do")
    {
        RunningContext simulated(makeStructureContext());
        simulated.access->running = true;
        auto& context = *simulated.context;
        const interfaces::Query lights(std::vector<std::string>{ "/U1", "/A1", "/C", "/U1" });
        const interfaces::Query root(std::vector<std::string>{ "/" });
        for (int pass = 0; pass < 2; ++pass)
        {
            CAPTURE(pass);
            for (const auto& attributes : std::vector<std::vector<std::string>>{
                     {}, { "guideRadius" }, { "guideRadius", "size", "physics:density" } })
            {
                CAPTURE(attributes.size());
                const interfaces::Query distinct(std::vector<std::string>{ "/U1", "/A1", "/C" });
                const auto kept = describeTable(context.readAttributes(distinct, attributes));
                MemoAccess::bypass(context, true);
                CHECK_EQ(kept, describeTable(context.readAttributes(distinct, attributes)));
                MemoAccess::bypass(context, false);
            }
            for (const auto* attribute : { "guideRadius", "nope", "usd-prim-type" })
            {
                CAPTURE(attribute);
                for (const auto* query : { &lights, &root })
                {
                    const auto kept = describe(context.read(*query, attribute));
                    MemoAccess::bypass(context, true);
                    CHECK_EQ(kept, describe(context.read(*query, attribute)));
                    MemoAccess::bypass(context, false);
                }
            }
        }
    }

    TEST_CASE("Selections of the progression prim or its descendants keep no structure read")
    {
        auto authored = makeStructureContext();
        REQUIRE_UNARY(authored->definePrim(std::string("/__sp"), "Xform").hasValue());
        REQUIRE_UNARY(authored->definePrim(std::string("/__sp/child"), "DomeLight").hasValue());
        RunningContext simulated(authored);
        simulated.access->running = true;
        auto& context = *simulated.context;
        for (const auto& paths : std::vector<std::vector<std::string>>{
                 { "/__sp/child" }, { "/U1", "/__sp/child" }, { "/__sp/child", "/U1" }, { "/__sp" } })
        {
            CAPTURE(paths.front());
            CAPTURE(paths.size());
            const interfaces::Query query(paths);
            const auto before = MemoAccess::counts(context);
            const auto kept = describe(context.read(query, "guideRadius"));
            // Only the reserved prims alone are certain to make no read of their own; the fallbacks of a selection
            // with other prims may still read those prims alone.
            if (paths.size() == 1)
            {
                CHECK_EQ(MemoAccess::counts(context), before);
            }
            MemoAccess::bypass(context, true);
            CHECK_EQ(kept, describe(context.read(query, "guideRadius")));
            MemoAccess::bypass(context, false);
        }
        // Paths that only resemble it are ordinary prims.
        const auto before = MemoAccess::counts(context);
        static_cast<void>(context.read(interfaces::Query(std::vector<std::string>{ "/__spare" }), "guideRadius"));
        static_cast<void>(context.read(interfaces::Query(std::vector<std::string>{ "/U1" }), "guideRadius"));
        CHECK_GT(MemoAccess::counts(context).second, before.second);
    }

    TEST_CASE("A write map held open on the stage outside the writer contract does not hide a kept structure read")
    {
        // The documented limit: raw native use of the stage is not tracked, so a kept read keeps answering with the
        // last sealed structure while a read without it finds the type unreadable.
        RunningContext simulated(makeStructureContext());
        simulated.access->running = true;
        auto& context = *simulated.context;
        const interfaces::Query light(std::vector<std::string>{ "/U1" });
        const auto warm = describe(context.read(light, "guideRadius"));
        REQUIRE_UNARY(context.read(light, "guideRadius").hasValue());
        auto* instance = static_cast<ovstage_instance_t*>(isaacsim::usd::ovstage::getStagePtr(context.getStageId()));
        auto* dictionary = ovstage_get_path_dictionary(instance);
        const std::string path = "/U1";
        const ovx_string_t pathString{ path.data(), path.size() };
        ovx_primpath_list_t list = OVX_INVALID_PRIMPATH_LIST;
        // Each native resource is released on every exit, newest first, before the stage closes.
        struct Release
        {
            std::function<void()> release;
            ~Release()
            {
                release();
            }
        };
        REQUIRE(path_dictionary_create_path_list_from_strings(dictionary, &pathString, 1, &list).status ==
                OVX_API_SUCCESS);
        const Release listed{ [&]() { path_dictionary_release_path_list_reference(dictionary, list); } };
        ovstage_query_handle_t query = OVSTAGE_INVALID_QUERY_HANDLE;
        REQUIRE(ovstage_query_from_path_list(instance, list, &query) == OVSTAGE_OK);
        const auto wait = [&](const ovstage_enqueue_result_t& operation)
        {
            ovstage_wait_op(instance, operation.op_index, OVSTAGE_TIMEOUT_INFINITE, nullptr);
            ovstage_release_op(instance, operation.op_index);
        };
        const Release queried{ [&]() { wait(ovstage_release_query(instance, query)); } };
        const std::string name = "usd-prim-type";
        ovstage_map_desc_t description{};
        description.attribute = { OVX_INVALID_TOKEN, { name.data(), name.size() } };
        description.dtype = { kDLUInt, 64, 1 };
        description.prim_mode = OVSTAGE_PRIM_MODE_UPSERT;
        ovstage_map_handle_t map{};
        const auto ordinal = static_cast<ovstage_ordinal_t>(simulated.state->getWriteFloor().getValue() + 1);
        const auto mapped = ovstage_map_attribute(instance, query, &description, ordinal, nullptr, 0, &map);
        REQUIRE(mapped.status == OVSTAGE_OK);
        wait(mapped);
        const Release session{ [&]() { wait(ovstage_unmap_attribute(instance, map, ovstage_cuda_sync_t{})); } };
        CHECK_EQ(describe(context.read(light, "guideRadius")), warm);
        MemoAccess::bypass(context, true);
        CHECK_NE(describe(context.read(light, "guideRadius")), warm);
        MemoAccess::bypass(context, false);
    }

    TEST_CASE("Kept structure reads give what reads without them give, over seeded sequences of changes and reads")
    {
        const std::vector<std::string> prims{ "/A1", "/A2", "/U1", "/U2", "/C", "/X", "/T", "/Missing" };
        const std::vector<std::string> attributes{ "guideRadius", "size", "extent",
                                                   "visibility",  "nope", "physics:density" };
        for (const unsigned seed : { 3U, 17U, 2026U })
        {
            CAPTURE(seed);
            RunningContext simulated(makeStructureContext());
            auto& context = *simulated.context;
            std::mt19937 random(seed);
            const auto pick = [&](size_t count) { return std::uniform_int_distribution<size_t>(0, count - 1)(random); };
            const auto latest = [&]() {
                return static_cast<interfaces::Timestamp>(simulated.state->getWriteFloor().getValue() -
                                                          simulated.timeZeroOrdinal);
            };
            std::vector<interfaces::Timestamp> published{ RunningContext::s_kPublishedTime };
            std::optional<uint64_t> unsealed;
            for (int step = 0; step < 120; ++step)
            {
                CAPTURE(step);
                const auto operation = pick(10);
                if (operation == 0)
                {
                    // A value publication at the next time.
                    const auto time = latest() + 1;
                    simulated.publish(Paths{ prims[pick(2)] }, "guideRadius",
                                      Values(array::Array(std::vector<float>{ static_cast<float>(step) })), time);
                    published.push_back(time);
                    unsealed.reset();
                }
                else if (operation == 1)
                {
                    // A schema change through the context, as before the run starts; its seal is a newer state.
                    const interfaces::Query prim(std::vector<std::string>{ prims[pick(6)] });
                    static_cast<void>(pick(2) == 0 ? context.applyApi(prim, "PhysicsMassAPI") :
                                                     context.removeApi(prim, "PhysicsMassAPI"));
                    unsealed.reset();
                }
                else if (operation == 2 && !unsealed)
                {
                    // A removal through the run's world state, sealed later or by the next publication.
                    unsealed = simulated.state->getWriteFloor().getValue() + 1;
                    static_cast<void>(simulated.state->removePrims({ prims[2 + pick(2)] }, *unsealed));
                }
                else if (operation == 3 && unsealed)
                {
                    REQUIRE_UNARY(simulated.state->advanceWriteFloor(*unsealed).hasValue());
                    published.push_back(latest());
                    unsealed.reset();
                }
                else if (operation == 4)
                {
                    simulated.access->running = !simulated.access->running;
                }
                else
                {
                    std::vector<std::string> paths;
                    const auto count = 1 + pick(3);
                    for (size_t i = 0; i < count; ++i)
                    {
                        paths.push_back(prims[pick(prims.size())]);
                    }
                    const interfaces::Query query(paths);
                    const auto& attribute = attributes[pick(attributes.size())];
                    const auto times =
                        std::vector<std::optional<interfaces::Timestamp>>{ std::nullopt, latest(),
                                                                           published[pick(published.size())] };
                    const auto time = times[pick(times.size())];
                    const auto kind = pick(3);
                    const auto read = [&]() -> std::string
                    {
                        if (kind == 0)
                        {
                            return describe(context.read(query, attribute, time));
                        }
                        if (kind == 1)
                        {
                            return describe(context.readWithTimestamps(query, attribute, time));
                        }
                        return describeTable(context.readAttributes(query, { attribute }, time));
                    };
                    CAPTURE(paths.front());
                    CAPTURE(paths.size());
                    CAPTURE(attribute);
                    CAPTURE(kind);
                    CAPTURE(time.value_or(-1));
                    const auto kept = read();
                    const auto again = read();
                    MemoAccess::bypass(context, true);
                    const auto fresh = read();
                    MemoAccess::bypass(context, false);
                    CHECK_EQ(kept, fresh);
                    CHECK_EQ(again, fresh);
                }
            }
            // The sequence reached the memo.
            CHECK_GT(MemoAccess::counts(context).first, size_t{ 0 });
        }
    }
}

namespace
{

/**
 * @brief A physics participant of the mock engine attached to a stage, as one that simulates the stage in this process
 * records it (manager::details::simulatesInProcess()), until destroyed.
 */
struct AttachedPhysics
{
    explicit AttachedPhysics(int64_t stageId)
    {
        manager::PhysicsConfig config;
        config.engine = g_kEngine;
        auto created = manager::makePhysics(config);
        REQUIRE_MESSAGE(created.hasValue(), (created ? std::string() : created.getError().message));
        physics = created.getValue();
        static int s_stage = 0;
        REQUIRE_UNARY(
            physics->initializeNative(isaacsim::common::ovstage::NativeInitialization{ { &s_stage, stageId }, 1, 2 })
                .hasValue());
        // The test process keeps no other participant of the engine on this stage.
        REQUIRE_EQ(manager::details::participantEngines(stageId), std::vector<std::string>{ g_kEngine });
    }

    ~AttachedPhysics()
    {
        CHECK_UNARY(physics->close().hasValue());
    }

    AttachedPhysics(const AttachedPhysics&) = delete;
    AttachedPhysics& operator=(const AttachedPhysics&) = delete;

    std::shared_ptr<manager::PhysicsParticipant> physics;
};

/** @brief A finalized context with rigid bodies "/World" and "/Other", whose "weight" is 8, and a plain "/NoPhysics".
 */
std::shared_ptr<LocalContext> makeBodiesContext()
{
    auto context = makeAuthoredContext(false);
    REQUIRE_UNARY(context->definePrim(std::vector<std::string>{ "/Other" }, "Xform").hasValue());
    REQUIRE_UNARY(context->definePrim(std::vector<std::string>{ "/NoPhysics" }, "Xform").hasValue());
    const interfaces::Query bodies(std::vector<std::string>{ "/World", "/Other" });
    REQUIRE_UNARY(context->applyApi(bodies, "PhysicsRigidBodyAPI").hasValue());
    REQUIRE_UNARY(context->createPrimAttribute(g_kWorld, "weight", "double").hasValue());
    REQUIRE_UNARY(context->write(g_kWorld, "weight", Values(array::Array(std::vector<double>{ 8.0 }))).hasValue());
    REQUIRE_UNARY(context->finalize().hasValue());
    return context;
}

/** @brief Whether the calling thread holds a lease of a CountingRunAccess. */
bool holdsLease()
{
    return CountingRunAccess::s_outstanding > 0;
}

} // namespace

TEST_SUITE("LocalContext writing engine data during a run")
{
    TEST_CASE("Engine writes outside a participant with no run journal go to the engine at once, under the call's lease")
    {
        MockEngine engine;
        RunningContext simulated(makeBodiesContext());
        auto& context = *simulated.context;
        auto& access = *simulated.access;
        access.running = true;
        AttachedPhysics attached(context.getStageId());
        const interfaces::Query world(std::vector<std::string>{ "/World" });
        const interfaces::Query bodies(std::vector<std::string>{ "/World", "/Other" });

        // A single write reaches the engine's setter while the call holds its lease, and is no input to the run.
        bool leased = false;
        g_onTransformsWrite = [&] { leased = holdsLease(); };
        const auto single = context.write(world, "transforms", Values(makeRows(1, 5.f)));
        REQUIRE_MESSAGE(single.hasValue(), (single ? std::string() : single.getError().message));
        CHECK_UNARY(leased);
        CHECK_EQ(g_writtenTransforms, std::vector<float>(3, 5.f));
        CHECK_FALSE(holdsLease());

        // A batch of engine columns is one engine write: one setter call takes the rows of both columns.
        g_writtenTransforms.clear();
        leased = false;
        g_onTransformsWrite = [&] { leased = holdsLease(); };
        const auto batch = context.writeBatch(
            { { world, "transforms", Values(makeRows(1, 6.f)) },
              { interfaces::Query(std::vector<std::string>{ "/Other" }), "transforms", Values(makeRows(1, 7.f)) } });
        REQUIRE_MESSAGE(batch.hasValue(), (batch ? std::string() : batch.getError().message));
        CHECK_UNARY(leased);
        CHECK_EQ(g_writtenTransforms, std::vector<float>{ 6.f, 6.f, 6.f, 7.f, 7.f, 7.f });
        CHECK_FALSE(holdsLease());

        // A setter that fails does so under the lease too, which the call then releases; its failure belongs to
        // physics.
        for (const bool batched : { false, true })
        {
            CAPTURE(batched);
            leased = false;
            g_onVelocitiesWrite = [&] { leased = holdsLease(); };
            const Values velocities(array::Array(std::vector<float>(12, 1.f)).reshape(array::Shape({ 2, 6 })));
            const auto failed = batched ? context.writeBatch({ { bodies, "velocities", velocities } }) :
                                          context.write(bodies, "velocities", velocities);
            REQUIRE_FALSE(failed.hasValue());
            CHECK_UNARY(leased);
            CHECK_UNARY_FALSE(isRunningRefusal(failed.getError()));
            CHECK_EQ(failed.getError().details.count("physics_owned"), 1u);
            CHECK_FALSE(holdsLease());
        }
        CHECK_EQ(access.inputs + access.batches, 0);
    }

    TEST_CASE("With a refused binding, engine data is refused while paused, and a stage attribute keeps its route")
    {
        MockEngine engine;
        RunningContext simulated(makeBodiesContext());
        auto& context = *simulated.context;
        auto& access = *simulated.access;
        // Paused: no step is in progress, so a write outside an activation is not routed to a running step.
        access.running = false;
        const interfaces::Query world(std::vector<std::string>{ "/World" });
        const Values weight(array::Array(std::vector<double>{ 9.0 }));
        // The route of a stage attribute without a run journal.
        const auto before = access.inputs;
        const auto unjournaled = context.write(world, "weight", weight);
        const auto inputs = access.inputs;
        // Physics attached without a binding: engine writes are refused for the run.
        auto journal = std::make_shared<isaacsim::usd::ovstage::details::RunCommands>();
        journal->refuseBinding();
        access.journal = journal;
        const auto refused = context.write(world, "transforms", Values(makeRows(1, 5.f)));
        REQUIRE_FALSE(refused.hasValue());
        CHECK_UNARY(interfaces::details::isSimulationRunning(refused.getError()));
        CHECK_UNARY(g_writtenTransforms.empty());
        // A stage attribute is not engine data, so it takes the same route as without a journal.
        const auto staged = context.write(world, "weight", weight);
        REQUIRE_MESSAGE(unjournaled.hasValue(), (unjournaled ? std::string() : unjournaled.getError().message));
        CHECK_MESSAGE(staged.hasValue(), (staged ? std::string() : staged.getError().message));
        CHECK_EQ(access.inputs - inputs, inputs - before);
        CHECK_EQ(journal->statistics().filed, 0u);
        access.journal.reset();
    }

    TEST_CASE("Engine data written outside a participant during a run is filed, and physics applies it before its step")
    {
        MockEngine engine;
        RunningContext simulated(makeBodiesContext());
        auto& context = *simulated.context;
        auto& access = *simulated.access;
        access.running = true;
        const auto stageId = context.getStageId();
        // The run's journal, which a simulation's run access serves from the run's first start.
        auto journal = std::make_shared<isaacsim::usd::ovstage::details::RunCommands>();
        access.journal = journal;
        {
            AttachedPhysics attached(stageId);
            REQUIRE_UNARY(journal->binding().bound);
            CHECK_EQ(journal->binding().engine, std::string(g_kEngine));
            const interfaces::Query world(std::vector<std::string>{ "/World" });
            const interfaces::Query bodies(std::vector<std::string>{ "/World", "/Other" });
            const auto statistics = [&]
            { return isaacsim::usd::ovstage::details::findRunCommands(stageId)->statistics(); };
            uint64_t ordinal = 2;
            const auto step = [&]() -> interfaces::Result<void>
            {
                ++ordinal;
                const auto time = static_cast<interfaces::Timestamp>(10 * (ordinal - 3));
                auto stepped = attached.physics->executeNative(isaacsim::common::ovstage::NativeActivation{
                    ordinal, ordinal - 1, ordinal, time, interfaces::Duration{ ordinal == 3 ? 0 : 10 } });
                if (!stepped)
                {
                    return interfaces::Unexpected(stepped.getError());
                }
                return {};
            };

            // A single write is filed, not applied; physics applies it before its step, under its engine access.
            const auto single = context.write(world, "transforms", Values(makeRows(1, 5.f)));
            REQUIRE_MESSAGE(single.hasValue(), (single ? std::string() : single.getError().message));
            CHECK_UNARY(g_writtenTransforms.empty());
            CHECK_EQ(statistics().pending, 1u);
            bool leased = true;
            g_onTransformsWrite = [&] { leased = holdsLease(); };
            REQUIRE_UNARY(step().hasValue());
            CHECK_EQ(g_writtenTransforms, std::vector<float>(3, 5.f));
            // Physics' thread holds no context call's lease.
            CHECK_UNARY_FALSE(leased);
            CHECK_EQ(statistics().applied, 1u);

            // A batch of engine columns is one filed command, applied with one setter call.
            g_writtenTransforms.clear();
            const auto batch = context.writeBatch(
                { { world, "transforms", Values(makeRows(1, 6.f)) },
                  { interfaces::Query(std::vector<std::string>{ "/Other" }), "transforms", Values(makeRows(1, 7.f)) } });
            REQUIRE_MESSAGE(batch.hasValue(), (batch ? std::string() : batch.getError().message));
            CHECK_UNARY(g_writtenTransforms.empty());
            REQUIRE_UNARY(step().hasValue());
            CHECK_EQ(g_writtenTransforms, std::vector<float>{ 6.f, 6.f, 6.f, 7.f, 7.f, 7.f });
            CHECK_EQ(statistics().applied, 2u);

            // A setter that fails when physics applies the write fails that write only, counted at apply time: a batch
            // as possibly partial. The step itself succeeds.
            const Values velocities(array::Array(std::vector<float>(12, 1.f)).reshape(array::Shape({ 2, 6 })));
            REQUIRE_UNARY(context.write(bodies, "velocities", velocities).hasValue());
            REQUIRE_UNARY(
                context
                    .writeBatch({ { world, "velocities",
                                    Values(array::Array(std::vector<float>(6, 1.f)).reshape(array::Shape({ 1, 6 }))) },
                                  { interfaces::Query(std::vector<std::string>{ "/Other" }), "velocities",
                                    Values(array::Array(std::vector<float>(6, 1.f)).reshape(array::Shape({ 1, 6 }))) } })
                    .hasValue());
            REQUIRE_UNARY(step().hasValue());
            CHECK_EQ(statistics().failed, 2u);
            CHECK_EQ(statistics().failedPossiblyPartial, 1u);
            CHECK_EQ(statistics().pending, 0u);
            CHECK_EQ(access.inputs + access.batches, 0);
            // A write filed while physics is attached and then detached is dropped and counted.
            REQUIRE_UNARY(context.write(world, "transforms", Values(makeRows(1, 8.f))).hasValue());
        }
        CHECK_EQ(isaacsim::usd::ovstage::details::findRunCommands(stageId)->statistics().droppedAtDetach, 1u);
        // Physics left, and does not bind again during the run: engine data is refused, as without physics here.
        CHECK_UNARY(refusedRunning(context.write(
            interfaces::Query(std::vector<std::string>{ "/World" }), "transforms", Values(makeRows(1, 9.f)))));
        access.journal.reset();
    }

    TEST_CASE("A batch of engine data filed while paused keeps the values it was called with, though it waits")
    {
        MockEngine engine;
        RunningContext simulated(makeBodiesContext());
        auto& context = *simulated.context;
        auto& access = *simulated.access;
        access.running = false;
        auto journal = std::make_shared<isaacsim::usd::ovstage::details::RunCommands>();
        access.journal = journal;
        {
            AttachedPhysics attached(context.getStageId());
            REQUIRE_UNARY(journal->binding().bound);
            // The caller's buffers, as a Python array lends them, which another thread changes while the call waits
            // for the run's lease.
            constexpr size_t kBytes = 3 * sizeof(float);
            const std::shared_ptr<std::byte[]> world(new std::byte[kBytes]);
            const std::shared_ptr<std::byte[]> other(new std::byte[kBytes]);
            auto* worldLanes = reinterpret_cast<float*>(world.get());
            auto* otherLanes = reinterpret_cast<float*>(other.get());
            std::fill(worldLanes, worldLanes + 3, 6.f);
            std::fill(otherLanes, otherLanes + 3, 7.f);
            const auto lent = [&](const std::shared_ptr<std::byte[]>& buffer) {
                return Values(array::Array::fromBuffer(buffer, kBytes, array::Shape({ 1, 3 }), array::Dtype::Float32()));
            };
            access.onGrant = [&]
            {
                std::fill(worldLanes, worldLanes + 3, 9.f);
                std::fill(otherLanes, otherLanes + 3, 9.f);
            };
            g_writtenTransforms.clear();
            const auto batch = context.writeBatch(
                { { interfaces::Query(std::vector<std::string>{ "/World" }), "transforms", lent(world) },
                  { interfaces::Query(std::vector<std::string>{ "/Other" }), "transforms", lent(other) } });
            access.onGrant = nullptr;
            REQUIRE_MESSAGE(batch.hasValue(), (batch ? std::string() : batch.getError().message));
            CHECK_UNARY(g_writtenTransforms.empty());
            REQUIRE_UNARY(attached.physics
                              ->executeNative(isaacsim::common::ovstage::NativeActivation{
                                  3, 2, 3, interfaces::Timestamp{ 0 }, interfaces::Duration{ 0 } })
                              .hasValue());
            CHECK_EQ(g_writtenTransforms, std::vector<float>{ 6.f, 6.f, 6.f, 7.f, 7.f, 7.f });
        }
        access.journal.reset();
    }

    TEST_CASE("A batch of stage attributes and engine data during a run is refused whole, with nothing applied")
    {
        MockEngine engine;
        RunningContext simulated(makeBodiesContext());
        auto& context = *simulated.context;
        auto& access = *simulated.access;
        access.running = true;
        AttachedPhysics attached(context.getStageId());
        const interfaces::Query world(std::vector<std::string>{ "/World" });
        const interfaces::AttributeWrite stage{ world, "weight", Values(array::Array(std::vector<double>{ 3.0 })) };
        const interfaces::AttributeWrite body{ world, "transforms", Values(makeRows(1, 4.f)) };
        for (const auto& refused : { context.writeBatch({ stage, body }), context.writeBatch({ body, stage }) })
        {
            REQUIRE_FALSE(refused.hasValue());
            CHECK_UNARY(isRunningRefusal(refused.getError()));
            CHECK_UNARY_FALSE(allowsScalarFallback(refused.getError()));
            CHECK_NE(refused.getError().message.find("separately"), std::string::npos);
        }
        CHECK_UNARY(g_writtenTransforms.empty());
        CHECK_EQ(access.inputs + access.batches, 0);

        // A stage column that would invite separate writes does not, ahead of an engine column.
        const interfaces::AttributeWrite raggedColumn{
            world, "samples", Values(Values::ArrayList{ array::Array(std::vector<float>{ 1.f, 2.f }) })
        };
        const auto raggedFirst = context.writeBatch({ raggedColumn, body });
        REQUIRE_FALSE(raggedFirst.hasValue());
        CHECK_UNARY(isRunningRefusal(raggedFirst.getError()));
        CHECK_UNARY_FALSE(allowsScalarFallback(raggedFirst.getError()));
        CHECK_UNARY(g_writtenTransforms.empty());
        CHECK_EQ(access.inputs + access.batches, 0);
        // The columns are still checked in order: a structural column before them decides the refusal.
        CHECK_EQ(getStatusCode(context.writeBatch(
                     { { world, "usd-prim-type", Values(Values::StringList{ "Cube" }) }, stage, body })),
                 StatusCode::eInvalidArgument);
        // A batch of stage attributes alone is checked as without an engine here: the first column refused decides.
        const auto ragged = context.writeBatch(
            { { world, "samples", Values(Values::ArrayList{ array::Array(std::vector<float>{ 1.f, 2.f }) }) },
              { world, "usd-prim-type", Values(Values::StringList{ "Cube" }) } });
        REQUIRE_FALSE(ragged.hasValue());
        CHECK_EQ(ragged.getError().code, StatusCode::eNotSupported);
        CHECK_UNARY(allowsScalarFallback(ragged.getError()));
        const Values translation(
            array::Array(std::vector<double>{ 1.0, 2.0, 3.0 }).reshape(array::Shape(std::vector<int64_t>{ 1, 3 })));
        // An articulation property is converted as its single write converts it, which refuses a prim that is no
        // articulation before the generated transform is checked.
        const auto converted =
            context.writeBatch({ { world, "articulation:dof-limits", Values(array::Array(std::vector<float>{ 2.f })) },
                                 { world, "xform:local:translation", translation } });
        REQUIRE_FALSE(converted.hasValue());
        CHECK_EQ(converted.getError().code, StatusCode::eInvalidArgument);
        CHECK_UNARY_FALSE(allowsScalarFallback(converted.getError()));
        CHECK_UNARY(g_writtenTransforms.empty());
        CHECK_EQ(access.inputs + access.batches, 0);
    }

    TEST_CASE("Engine data the engine does not take during a run is refused, and other failures are returned as they are")
    {
        MockEngine engine;
        RunningContext simulated(makeBodiesContext());
        auto& context = *simulated.context;
        auto& access = *simulated.access;
        access.running = true;
        AttachedPhysics attached(context.getStageId());
        // An unscoped name physics does not find on the prims, which the stage does not take during a run either.
        const interfaces::Query plain(std::vector<std::string>{ "/NoPhysics" });
        CHECK_UNARY(refusedRunning(context.write(plain, "transforms", Values(makeRows(1, 1.f)))));
        // A batch physics does not take as one write is refused without inviting separate writes.
        const auto unserved = context.writeBatch({ { plain, "transforms", Values(makeRows(1, 1.f)) } });
        REQUIRE_FALSE(unserved.hasValue());
        CHECK_UNARY(isRunningRefusal(unserved.getError()));
        CHECK_UNARY_FALSE(allowsScalarFallback(unserved.getError()));
        // Setters that cannot commit together fail as while nothing runs, before either is called, without inviting
        // separate writes.
        const auto independent = context.writeBatch(
            { { interfaces::Query(std::vector<std::string>{ "/World" }), "transforms", Values(makeRows(1, 1.f)) },
              { interfaces::Query(std::vector<std::string>{ "/Other" }), "velocities",
                Values(array::Array(std::vector<float>(6, 1.f)).reshape(array::Shape({ 1, 6 }))) } });
        REQUIRE_FALSE(independent.hasValue());
        CHECK_EQ(independent.getError().code, StatusCode::eNotSupported);
        CHECK_UNARY_FALSE(allowsScalarFallback(independent.getError()));
        CHECK_UNARY(g_writtenTransforms.empty());
        // A prim named twice fails as physics refuses it.
        CHECK_EQ(getStatusCode(context.write(interfaces::Query(std::vector<std::string>{ "/World", "/World" }),
                                             "transforms", Values(makeRows(2, 1.f)))),
                 StatusCode::eWriteConflict);
        CHECK_UNARY(g_writtenTransforms.empty());
    }

    TEST_CASE("Engine data is refused during a run where no participant of the active engine simulates the stage here")
    {
        MockEngine engine;
        RunningContext simulated(makeBodiesContext());
        auto& context = *simulated.context;
        auto& access = *simulated.access;
        access.running = true;
        const interfaces::Query world(std::vector<std::string>{ "/World" });
        const auto refusedEverywhere = [&]
        {
            CHECK_UNARY(refusedRunning(context.write(world, "transforms", Values(makeRows(1, 1.f)))));
            CHECK_UNARY(refusedRunning(context.writeBatch({ { world, "transforms", Values(makeRows(1, 1.f)) } })));
            CHECK_UNARY(g_writtenTransforms.empty());
            CHECK_EQ(access.inputs + access.batches, 0);
        };
        {
            // No participant: physics runs in another process, or not at all.
            CAPTURE("none");
            refusedEverywhere();
        }
        {
            // A participant of the engine on another stage.
            CAPTURE("another stage");
            AttachedPhysics elsewhere(context.getStageId() + 1000);
            refusedEverywhere();
        }
    }
}

namespace
{

/** @brief The outcome of a call, as a test compares two routes' outcomes: code, message and details, or success. */
template <class Value>
std::string outcomeOf(const interfaces::Result<Value>& result)
{
    if (result)
    {
        return "ok";
    }
    std::string outcome = std::to_string(static_cast<int>(result.getError().code)) + " " + result.getError().message;
    for (const auto& [name, value] : result.getError().details)
    {
        outcome += " [" + name + "]";
    }
    return outcome;
}

} // namespace

TEST_SUITE("LocalContext reading engine data during a run")
{
    TEST_CASE("Engine data read outside a participant comes from the engine at once, under the call's lease, as a copy")
    {
        MockEngine engine;
        // Physics serves "hooked", which no prim declares or holds, so it is engine data.
        const Uncataloged uncataloged;
        RunningContext simulated(makeBodiesContext());
        auto& context = *simulated.context;
        simulated.access->running = true;
        AttachedPhysics attached(context.getStageId());
        const interfaces::Query world(std::vector<std::string>{ "/World" });

        // The engine reads "hooked" into one buffer, which its next step or call changes in place.
        g_hookedBuffer = makeRows(1, 1.f);
        bool leased = false;
        g_onHookedRead = [&] { leased = holdsLease(); };
        const auto read = context.read(world, "hooked");
        REQUIRE_MESSAGE(read.hasValue(), (read ? std::string() : read.getError().message));
        CHECK_UNARY(leased);
        CHECK_FALSE(holdsLease());
        CHECK_EQ(std::get<array::Array>(read.getValue().getStorage()).device(), array::Device::Cpu());
        CHECK_EQ(numbersOf(read), std::vector<double>{ 1.0, 1.0, 1.0 });
        // A later engine call changes the engine's buffer, not the value the caller holds.
        g_hookedBuffer->set(makeRows(1, 2.f));
        CHECK_EQ(numbersOf(context.read(world, "hooked")), std::vector<double>{ 2.0, 2.0, 2.0 });
        CHECK_EQ(numbersOf(read), std::vector<double>{ 1.0, 1.0, 1.0 });
        // Columns are gathered from that copy.
        CHECK_EQ(numbersOf(context.readColumns(world, "hooked", { 1 })), std::vector<double>{ 2.0 });

        // A group of engine data is one engine read, which a table reports at the engine's data time.
        const interfaces::Query bodies(std::vector<std::string>{ "/World", "/Other" });
        g_hookedReads = 0;
        const auto batch = context.readBatch(bodies, { "transforms", "speeds", "hooked" });
        REQUIRE_MESSAGE(batch.hasValue(), (batch ? std::string() : batch.getError().message));
        CHECK_EQ(numbersOf(batch.getValue()[1]), std::vector<double>(6, 2.0));
        CHECK_EQ(g_hookedReads.load(), 1);
        const auto table = context.readAttributes(bodies, { "speeds", "transforms" });
        REQUIRE_MESSAGE(table.hasValue(), (table ? std::string() : table.getError().message));
        CHECK_EQ(table.getValue().time, manager::PhysicsManager::getInstance().getDataTimestamp(g_kEngine));
        REQUIRE_UNARY(table.getValue().columns.front().rows.front().has_value());
        CHECK_EQ(table.getValue().columns.front().rows.front()->device(), array::Device::Cpu());
        // Nothing is input to the run.
        CHECK_EQ(simulated.access->inputs + simulated.access->batches, 0);
    }

    TEST_CASE("A read of engine data that physics does not find during a run is refused, never read from the stage")
    {
        MockEngine engine;
        RunningContext simulated(makeBodiesContext());
        auto& context = *simulated.context;
        simulated.access->running = true;
        AttachedPhysics attached(context.getStageId());
        const interfaces::Query plain(std::vector<std::string>{ "/NoPhysics" });
        const interfaces::Query mixed(std::vector<std::string>{ "/World", "/NoPhysics" });
        // Not found, alone and in a group, which physics would not read as one either.
        for (const auto& refused :
             { outcomeOf(context.read(plain, "transforms")), outcomeOf(context.read(mixed, "transforms")) })
        {
            CAPTURE(refused);
            CHECK_NE(refused.find("[simulation_running]"), std::string::npos);
        }
        const auto unserved = context.readBatch(plain, { "speeds" });
        REQUIRE_FALSE(unserved.hasValue());
        CHECK_UNARY(isRunningRefusal(unserved.getError()));
        CHECK_UNARY_FALSE(allowsScalarFallback(unserved.getError()));
        // A group physics serves for part of the selection is refused as the published state refuses engine data,
        // naming the coverage, without inviting separate reads.
        const auto batch = context.readBatch(mixed, { "transforms" });
        const auto table = context.readAttributes(mixed, { "transforms" });
        REQUIRE_FALSE(batch.hasValue());
        REQUIRE_FALSE(table.hasValue());
        for (const auto& partial : { batch.getError(), table.getError() })
        {
            CAPTURE(partial.message);
            CHECK_UNARY(isRunningRefusal(partial));
            CHECK_NE(partial.message.find("only part of the selection"), std::string::npos);
            CHECK_UNARY_FALSE(allowsScalarFallback(partial));
        }
        // Other failures of physics are its own.
        const interfaces::Query world(std::vector<std::string>{ "/World" });
        for (const auto& failed : { context.read(world, "broken"), context.read(world, "velocities") })
        {
            REQUIRE_FALSE(failed.hasValue());
            CHECK_UNARY_FALSE(isRunningRefusal(failed.getError()));
            CHECK_EQ(failed.getError().details.count("physics_owned"), 1u);
        }
    }

    TEST_CASE("A group of engine data that physics does not read as one during a run is refused, unless for its form")
    {
        MockEngine engine;
        RunningContext simulated(makeBodiesContext());
        auto& context = *simulated.context;
        simulated.access->running = true;
        AttachedPhysics attached(context.getStageId());
        const auto refusedForRun = [](const auto& result)
        {
            REQUIRE_FALSE(result.hasValue());
            CAPTURE(result.getError().message);
            CHECK_UNARY_FALSE(interfaces::details::allowsScalarFallback(result.getError()));
            return isRunningRefusal(result.getError());
        };
        {
            // Engine data whose rows the engine does not identify by prim path, which a stage would answer otherwise.
            UnmappedRows unmapped;
            const interfaces::Query bodies(std::vector<std::string>{ "/World", "/Other" });
            CHECK_UNARY(refusedForRun(context.readBatch(bodies, { "transforms" })));
            CHECK_UNARY(refusedForRun(context.readAttributes(bodies, { "transforms" })));
        }
        // Physics serves part of the selection: refused whatever else the group names.
        const interfaces::Query mixed(std::vector<std::string>{ "/World", "/NoPhysics" });
        CHECK_UNARY(refusedForRun(context.readBatch(mixed, { "transforms", "physics-entity-types" })));
        CHECK_UNARY(refusedForRun(context.readAttributes(mixed, { "transforms", "physics-entity-types" })));
        // A table cannot hold text, in any state: its refusal stands, so the columns can be read one at a time.
        const interfaces::Query world(std::vector<std::string>{ "/World" });
        for (const auto* text : { "physics-entity-types", "rigid-body:prim-paths" })
        {
            CAPTURE(text);
            const auto table = context.readAttributes(world, { "transforms", text });
            REQUIRE_FALSE(table.hasValue());
            CHECK_EQ(table.getError().code, StatusCode::eNotSupported);
            CHECK_UNARY_FALSE(isRunningRefusal(table.getError()));
            CHECK_UNARY(context.readBatch(world, { "transforms", text }).hasValue());
        }
    }

    TEST_CASE("Reads that are not of engine data alone, untimed and listed take the published route, as without physics")
    {
        MockEngine engine;
        RunningContext simulated(makeBodiesContext());
        auto& context = *simulated.context;
        simulated.access->running = true;
        const interfaces::Query world(std::vector<std::string>{ "/World" });
        namespace calls = isaacsim::common::exceptions::details;
        // Each read, with what it gives where no physics participant simulates the stage here.
        const std::vector<std::pair<std::string, std::function<std::string()>>> reads{
            { "at a time",
              [&] { return outcomeOf(context.read(world, "transforms", RunningContext::s_kPublishedTime)); } },
            { "timestamped", [&] { return outcomeOf(context.readWithTimestamps(world, "transforms")); } },
            { "filtered",
              [&]
              {
                  interfaces::Query holding;
                  holding.has("weight");
                  return outcomeOf(context.read(holding, "transforms"));
              } },
            { "stage then engine",
              [&] {
                  return outcomeOf(context.readBatch(world, { "weight", "transforms" }));
              } },
            { "engine then stage",
              [&] {
                  return outcomeOf(context.readBatch(world, { "transforms", "weight" }));
              } },
            { "table stage then engine",
              [&] {
                  return outcomeOf(context.readAttributes(world, { "weight", "transforms" }));
              } },
            { "table engine then stage",
              [&] {
                  return outcomeOf(context.readAttributes(world, { "transforms", "weight" }));
              } },
            { "engine then generated",
              [&] {
                  return outcomeOf(context.readBatch(world, { "transforms", "xform:local:translation" }));
              } },
            { "no column", [&] { return outcomeOf(context.readAttributes(world, {})); } },
            { "published scope",
              [&]
              {
                  const auto scope = calls::enterCallScope(
                      std::nullopt, nullptr, std::nullopt, calls::CallScopeReads{ false, false, /*published=*/true });
                  return outcomeOf(context.read(world, "transforms"));
              } },
        };
        std::vector<std::string> absent;
        for (const auto& [name, read] : reads)
        {
            absent.push_back(read());
        }
        AttachedPhysics attached(context.getStageId());
        for (size_t index = 0; index < reads.size(); ++index)
        {
            CAPTURE(reads[index].first);
            CHECK_EQ(reads[index].second(), absent[index]);
        }
        // The engine read, for contrast.
        CHECK_EQ(outcomeOf(context.read(world, "transforms")), "ok");
    }

    TEST_CASE("Engine data is read from the engine during a run only where a participant of the engine simulates the stage")
    {
        MockEngine engine;
        RunningContext simulated(makeBodiesContext());
        auto& context = *simulated.context;
        simulated.access->running = true;
        const interfaces::Query world(std::vector<std::string>{ "/World" });
        CHECK_UNARY(refusedRunning(context.read(world, "transforms")));
        {
            AttachedPhysics elsewhere(context.getStageId() + 1000);
            CHECK_UNARY(refusedRunning(context.read(world, "transforms")));
            CHECK_UNARY(refusedRunning(context.readBatch(world, { "transforms" })));
        }
        AttachedPhysics attached(context.getStageId());
        CHECK_EQ(numbersOf(context.read(world, "transforms")), std::vector<double>{ 1.0, 1.0, 1.0 });
    }

    TEST_CASE("A call scope learns which reads came from the running engine, and one that asks for published state gets it")
    {
        MockEngine engine;
        RunningContext simulated(makeBodiesContext());
        auto& context = *simulated.context;
        AttachedPhysics attached(context.getStageId());
        const interfaces::Query world(std::vector<std::string>{ "/World" });
        namespace calls = isaacsim::common::exceptions::details;
        simulated.access->running = true;
        const auto servedLive = [&](const char* attribute)
        {
            const auto scope = calls::enterCallScope(std::nullopt, nullptr, std::nullopt, calls::CallScopeReads{});
            REQUIRE_UNARY(context.read(world, attribute).hasValue());
            return calls::currentCallScope()->reads.servedLive;
        };
        CHECK_UNARY(servedLive("transforms"));
        CHECK_UNARY_FALSE(servedLive("weight"));
        // While paused, a read without a time reads the stage, unless its scope asks for the published state, as a
        // request for the initial world does before time zero is readable.
        simulated.access->running = false;
        CHECK_UNARY_FALSE(simulated.readsPublished());
        const auto scope = calls::enterCallScope(
            std::nullopt, nullptr, std::nullopt, calls::CallScopeReads{ false, false, /*published=*/true });
        CHECK_UNARY(simulated.readsPublished());
        CHECK_EQ(codeOf(context.read(world, "transforms")), StatusCode::eNotSupported);
    }
}

TEST_SUITE("LocalContext while a native step waits")
{
    TEST_CASE("A call on a thread that holds a lease of the run does not wait for a native step that waits for it")
    {
        // A waiting step goes before new callers' leases, but not before a thread that already holds one: the step
        // waits for that lease, so the thread's call would never return.
        const auto stageId = isaacsim::usd::ovstage::importStageFromString(
            ISAACSIM_TEST_STAGE_HEADER "def Xform \"A\"\n{\n    float weight = 1\n}\n");
        REQUIRE(stageId >= 0);
        {
            auto context = makeLocalContext(stageId, usd::Backend::eOvStage).getValue();
            auto simulation = isaacsim::simulation::makeSimulation(stageId).getValue();
            REQUIRE(simulation->create());
            auto participant = std::make_shared<HeldNative>();
            std::promise<void> released;
            released.set_value();
            participant->released = released.get_future().share();
            REQUIRE(simulation->attachParticipant("native", participant, 1));
            REQUIRE(simulation->play());
            const auto access = isaacsim::usd::ovstage::lookupRunAccess(stageId).access;
            REQUIRE(access != nullptr);
            std::promise<void> leased;
            std::promise<void> go;
            auto proceed = go.get_future().share();
            auto holder =
                std::async(std::launch::async,
                           [&]
                           {
                               const auto lease = access->acquire();
                               leased.set_value();
                               proceed.wait();
                               return lease.hasValue() && context->read(interfaces::Query("/A"), "weight").hasValue();
                           });
            leased.get_future().wait();
            // Once the step waits for the held lease, a lease on a thread without one waits for the step.
            bool waiting = false;
            for (int attempt = 0; attempt < 250 && !waiting; ++attempt)
            {
                waiting = std::async(std::launch::async,
                                     [&]
                                     {
                                         const auto scope = isaacsim::common::exceptions::details::enterCallScope(
                                             std::chrono::steady_clock::now() + std::chrono::milliseconds(20), {},
                                             std::nullopt);
                                         const auto lease = access->acquire();
                                         return !lease && lease.getError().code == StatusCode::eTimeout;
                                     })
                              .get();
            }
            go.set_value();
            const bool timely = holder.wait_for(std::chrono::seconds(5)) == std::future_status::ready;
            if (!timely)
            {
                // Ending the run closes the gate, which ends the wait that would otherwise last forever.
                simulation->stop();
            }
            CHECK(waiting);
            REQUIRE(timely);
            CHECK(holder.get());
            simulation->stop();
            REQUIRE(simulation->close());
        }
        isaacsim::usd::ovstage::closeStage(stageId);
    }
}

namespace
{

/** @brief A finalized context and a created simulation over a stage of Xforms "/P0".."/P<count - 1>", each with a
 * double "weight" of 1, a plain Xform "/X", and the prims @p extra defines. */
struct PreStart
{
    explicit PreStart(int count = 2, const std::string& extra = {})
    {
        std::string usda = ISAACSIM_TEST_STAGE_HEADER "def Xform \"X\"\n{\n}\n" + extra;
        for (int index = 0; index < count; ++index)
        {
            usda += "def Xform \"P" + std::to_string(index) + "\"\n{\n    double weight = 1\n}\n";
        }
        stageId = isaacsim::usd::ovstage::importStageFromString(usda);
        REQUIRE(stageId >= 0);
        context = makeLocalContext(stageId, usd::Backend::eOvStage).getValue();
        simulation = isaacsim::simulation::makeSimulation(stageId).getValue();
        REQUIRE(simulation->create());
        std::promise<void> released;
        released.set_value();
        participant->released = released.get_future().share();
    }
    ~PreStart()
    {
        CHECK(simulation->close());
        simulation.reset();
        CHECK(context->close());
        context.reset();
        isaacsim::usd::ovstage::closeStage(stageId);
    }
    PreStart(const PreStart&) = delete;
    PreStart& operator=(const PreStart&) = delete;

    /** @brief The prim "/P<index>". */
    static interfaces::Query prim(int index)
    {
        return interfaces::Query(std::vector<std::string>{ "/P" + std::to_string(index) });
    }

    int64_t stageId = -1;
    std::shared_ptr<LocalContext> context;
    std::shared_ptr<isaacsim::simulation::Simulation> simulation;
    /// A participant that holds nothing; attach it, with its initialized hook, before the run starts.
    std::shared_ptr<HeldNative> participant = std::make_shared<HeldNative>();
};

Values number(double value)
{
    return Values(array::Array(std::vector<double>{ value }));
}

/** @brief Several arrays for one prim, which the stage stores without a type name. */
Values twoArrays()
{
    return Values(Values::ArrayList{ array::Array(std::vector<float>{ 1, 2 }).reshape(array::Shape({ 1, 2 })),
                                     array::Array(std::vector<float>{ 3 }).reshape(array::Shape({ 1, 1 })) });
}

} // namespace

TEST_SUITE("LocalContext writes without a time before the first start")
{
    TEST_CASE("Before the first start an untimed write authors the stage at once, as with no simulation")
    {
        PreStart run;
        auto& context = *run.context;
        const auto a = PreStart::prim(0);
        std::vector<double> initial;
        run.participant->initialized = [&] { initial = numbersOf(context.read(a, "weight")); };
        REQUIRE(run.simulation->attachParticipant("native", run.participant, 1));
        REQUIRE(context.write(a, "weight", number(5)));
        CHECK_EQ(numbersOf(context.read(a, "weight")), std::vector<double>{ 5 });
        REQUIRE(context.write(a, "weight", number(6)));
        CHECK_EQ(numbersOf(context.read(a, "weight")), std::vector<double>{ 6 });
        // A batch of attributes the prims have is refused as with no simulation, so its columns are written one by one
        // and authored as above; it changes nothing.
        const auto batch = context.writeBatch({ { a, "weight", number(7) }, { PreStart::prim(1), "weight", number(8) } });
        REQUIRE_FALSE(batch.hasValue());
        CHECK_UNARY(interfaces::details::allowsScalarFallback(batch.getError()));
        CHECK_EQ(numbersOf(context.read(PreStart::prim(1), "weight")), std::vector<double>{ 1 });
        REQUIRE(run.simulation->stepTo(20));
        // The run initializes from the stage the write authored.
        CHECK_EQ(initial, std::vector<double>{ 6 });
        CHECK_EQ(numbersOf(context.read(a, "weight")), std::vector<double>{ 6 });
    }

    TEST_CASE("Before the first start engine data is refused as host code's untyped write, of any type or kind")
    {
        PreStart run;
        auto& context = *run.context;
        const interfaces::Query x(std::vector<std::string>{ "/X" });
        const auto floats = [](std::vector<float> data, std::vector<int64_t> shape, std::optional<std::string> type)
        {
            Values values(array::Array(std::move(data)).reshape(array::Shape(std::move(shape))));
            values.setTypeName(std::move(type));
            return values;
        };
        // A write-only masked field, the engine's by its name; a rigid-body field on a prim that does not declare it.
        const std::vector<std::tuple<std::string, std::vector<float>, std::vector<int64_t>>> engineData{
            { "articulation:dof-positions:masked", { 0.1F, 1, 0, 0 }, { 1, 2, 2 } },
            { "physics:velocity", { 1, 0, 0 }, { 1, 3 } },
        };
        for (const auto& [attribute, data, shape] : engineData)
        {
            CAPTURE(attribute);
            for (const std::optional<std::string>& type :
                 { std::optional<std::string>(), std::optional<std::string>("float[]"),
                   std::optional<std::string>("float3[]") })
            {
                CAPTURE(type.value_or("untyped"));
                const auto written = context.write(x, attribute, floats(data, shape, type));
                REQUIRE_FALSE(written.hasValue());
                CHECK_EQ(written.getError().code, StatusCode::ePreconditionFailed);
                CHECK_EQ(written.getError().message, "No physics engine is active");
                // The type name created nothing on the stage.
                CHECK_FALSE(context.read(x, attribute).hasValue());
            }
        }
        // Nor do text or several arrays, which the stage stores without a type name.
        const std::vector<Values> otherKinds{ Values(Values::StringList{ "hello" }), twoArrays() };
        for (const auto& [attribute, data, shape] : engineData)
        {
            CAPTURE(attribute);
            for (const auto& values : otherKinds)
            {
                const auto written = context.write(x, attribute, values);
                REQUIRE_FALSE(written.hasValue());
                CHECK_EQ(written.getError().code, StatusCode::ePreconditionFailed);
                CHECK_EQ(written.getError().message, "No physics engine is active");
                CHECK_FALSE(context.read(x, attribute).hasValue());
            }
        }
    }

    TEST_CASE("Before the first start a write is decided on the whole selection, whatever the order of its prims")
    {
        PreStart run;
        auto& context = *run.context;
        // An attribute only some selected prims have is refused whole, as host code refuses a missing attribute with
        // no engine registered, typed or not; nothing changes.
        for (const auto& order : { std::vector<std::string>{ "/X", "/P0" }, std::vector<std::string>{ "/P0", "/X" } })
        {
            CAPTURE(order.front());
            for (const std::optional<std::string>& type :
                 { std::optional<std::string>(), std::optional<std::string>("double") })
            {
                CAPTURE(type.value_or("untyped"));
                const interfaces::Query paths(order);
                Values values(array::Array(std::vector<double>{ 7, 8 }));
                values.setTypeName(type);
                const auto written = context.write(paths, "weight", values);
                REQUIRE_FALSE(written.hasValue());
                CHECK_EQ(written.getError().code, StatusCode::ePreconditionFailed);
                CHECK_EQ(written.getError().message, "No physics engine is active");
                CHECK_EQ(numbersOf(context.read(PreStart::prim(0), "weight")), std::vector<double>{ 1 });
                CHECK_FALSE(context.read(interfaces::Query(std::vector<std::string>{ "/X" }), "weight").hasValue());
            }
        }
        // Text and several arrays that no selected prim has are the run's input at time zero, as numbers are: the stage
        // still lacks them, and a second write at time zero is refused.
        const auto x = interfaces::Query(std::vector<std::string>{ "/X" });
        const std::vector<std::pair<std::string, Values>> created{
            { "label", Values(Values::StringList{ "x" }) },
            { "samples", twoArrays() },
        };
        for (const auto& [attribute, values] : created)
        {
            CAPTURE(attribute);
            const auto written = context.write(x, attribute, values);
            REQUIRE_MESSAGE(written.hasValue(), (written ? std::string() : written.getError().message));
            CHECK_FALSE(context.read(x, attribute).hasValue());
            CHECK_EQ(getStatusCode(context.write(x, attribute, values)), StatusCode::eWriteConflict);
        }
    }

    TEST_CASE("After a stop before any start a write authors the stage as after any stop")
    {
        PreStart run;
        auto& context = *run.context;
        const auto a = PreStart::prim(0);
        run.simulation->stop();
        // A type name creates the attribute, and a read gives the later of two writes, as with no simulation.
        auto typed = number(4);
        typed.setTypeName(std::string("double"));
        REQUIRE(context.write(a, "fresh", typed));
        CHECK_EQ(numbersOf(context.read(a, "fresh")), std::vector<double>{ 4 });
        REQUIRE(context.write(a, "fresh", number(5)));
        CHECK_EQ(numbersOf(context.read(a, "fresh")), std::vector<double>{ 5 });
        // Without one, a missing attribute is refused as host code refuses it, not by the ended run.
        const auto untyped = context.write(a, "other", number(6));
        REQUIRE_FALSE(untyped.hasValue());
        CHECK_EQ(untyped.getError().code, StatusCode::ePreconditionFailed);
        CHECK_EQ(untyped.getError().message, "No physics engine is active");
    }

    TEST_CASE("Before the first start with no engine registered an unscoped catalog name is a stage attribute")
    {
        // Without an engine's catalog, host code takes `velocities` as a stage name on every prim; on points, which
        // declare it, a write authors the stage at once, typed or not. (With PhysX loaded, the physx parity tests
        // check that it is engine data on a rigid body.)
        PreStart run(0, "def Points \"Cloud\"\n{\n    point3f[] points = [(0, 0, 0)]\n}\n");
        auto& context = *run.context;
        const interfaces::Query cloud(std::vector<std::string>{ "/Cloud" });
        for (const std::optional<std::string>& type :
             { std::optional<std::string>(), std::optional<std::string>("vector3f[]") })
        {
            CAPTURE(type.value_or("untyped"));
            const float base = type ? 4.0F : 1.0F;
            Values onCloud(
                array::Array(std::vector<float>{ base, base + 1, base + 2 }).reshape(array::Shape({ 1, 1, 3 })));
            onCloud.setTypeName(type);
            const auto authored = context.write(cloud, "velocities", onCloud);
            CHECK_MESSAGE(authored.hasValue(), (authored ? std::string() : authored.getError().message));
            CHECK_EQ(numbersOf(context.read(cloud, "velocities")), (std::vector<double>{ base, base + 1, base + 2 }));
        }
    }

    TEST_CASE(
        "Before the first start an attribute the stage lacks that is not engine data is the run's input at time "
        "zero")
    {
        PreStart run;
        auto& context = *run.context;
        const auto a = PreStart::prim(0);
        // Without a simulation over the stage, host code's write of it is refused.
        {
            const auto stageId = isaacsim::usd::ovstage::importStageFromString(
                ISAACSIM_TEST_STAGE_HEADER "def Xform \"P0\"\n{\n    double weight = 1\n}\n");
            REQUIRE(stageId >= 0);
            auto alone = makeLocalContext(stageId, usd::Backend::eOvStage).getValue();
            CHECK_EQ(getStatusCode(alone->write(a, "fresh", number(4))), StatusCode::ePreconditionFailed);
            CHECK(alone->close());
            isaacsim::usd::ovstage::closeStage(stageId);
        }
        REQUIRE(run.simulation->attachParticipant("native", run.participant, 1));
        // A type name does not create it on the stage either: the typed write is time-zero input too.
        auto typed = number(6);
        typed.setTypeName(std::string("double"));
        REQUIRE(context.write(a, "fresh", number(4)));
        REQUIRE(context.write(a, "typed", typed));
        // The stage still lacks them, and a second write of either at time zero is refused.
        for (const auto* attribute : { "fresh", "typed" })
        {
            CAPTURE(attribute);
            CHECK_FALSE(context.read(a, attribute).hasValue());
            CHECK_EQ(getStatusCode(context.write(a, attribute, number(5))), StatusCode::eWriteConflict);
        }
        REQUIRE(run.simulation->stepTo(20));
        CHECK_EQ(numbersOf(context.read(a, "fresh", 10)), std::vector<double>{ 4 });
        CHECK_EQ(numbersOf(context.read(a, "typed", 10)), std::vector<double>{ 6 });
    }

    TEST_CASE("Two threads author the stage at once before the first start, and each reads its own writes")
    {
        PreStart run;
        auto& context = *run.context;
        constexpr int kWrites = 200;
        std::vector<double> initial;
        const interfaces::Query both(std::vector<std::string>{ "/P0", "/P1" });
        run.participant->initialized = [&] { initial = numbersOf(context.read(both, "weight")); };
        REQUIRE(run.simulation->attachParticipant("native", run.participant, 1));
        std::atomic<int> failures{ 0 };
        const auto author = [&](int index)
        {
            const auto prim = PreStart::prim(index);
            for (int value = 1; value <= kWrites; ++value)
            {
                const auto written = context.write(prim, "weight", number(value));
                const auto read = context.read(prim, "weight");
                if (!written || !read ||
                    std::get<array::Array>(read.getValue().getStorage()).flatten().get<std::vector<double>>() !=
                        std::vector<double>{ static_cast<double>(value) })
                {
                    ++failures;
                }
            }
        };
        std::thread first(author, 0);
        std::thread second(author, 1);
        first.join();
        second.join();
        CHECK_EQ(failures.load(), 0);
        CHECK_EQ(numbersOf(context.read(both, "weight")), std::vector<double>(2, kWrites));
        REQUIRE(run.simulation->stepTo(20));
        CHECK_EQ(initial, std::vector<double>(2, kWrites));
    }

    TEST_CASE(
        "A write before the first start is on the stage the run initializes from, and one made while the start "
        "waits is the run's input")
    {
        PreStart run;
        auto& context = *run.context;
        const interfaces::Query both(std::vector<std::string>{ "/P0", "/P1" });
        std::atomic<bool> initializing{ false };
        std::promise<std::vector<double>> initialized;
        run.participant->initialized = [&]
        {
            initializing = true;
            initialized.set_value(numbersOf(context.read(both, "weight")));
        };
        auto initial = initialized.get_future();
        REQUIRE(run.simulation->attachParticipant("native", run.participant, 1));
        // An idle lease holds the first start off, as a write in progress does.
        std::optional<isaacsim::usd::ovstage::RunLease> lease =
            isaacsim::usd::ovstage::lookupRunAccess(run.stageId).access->acquire().getValue();
        REQUIRE(context.write(PreStart::prim(0), "weight", number(10)));
        CHECK_EQ(numbersOf(context.read(PreStart::prim(0), "weight")), std::vector<double>{ 10 });
        auto starting = std::async(std::launch::async, [&] { return run.simulation->stepTo(20); });
        // The start waits for the lease: the run does not initialize while it is held.
        CHECK(starting.wait_for(std::chrono::seconds(2)) == std::future_status::timeout);
        CHECK_FALSE(initializing.load());
        // A write made while the start waits does not author the stage the run initializes from.
        auto writing =
            std::async(std::launch::async, [&] { return context.write(PreStart::prim(1), "weight", number(11)); });
        CHECK(writing.wait_for(std::chrono::milliseconds(200)) == std::future_status::timeout);
        lease.reset();
        REQUIRE(starting.wait_for(std::chrono::seconds(30)) == std::future_status::ready);
        REQUIRE(starting.get());
        REQUIRE(writing.wait_for(std::chrono::seconds(30)) == std::future_status::ready);
        CHECK(writing.get());
        REQUIRE(initial.wait_for(std::chrono::seconds(0)) == std::future_status::ready);
        CHECK_EQ(initial.get(), (std::vector<double>{ 10, 1 }));
        // That write is the run's input, taken at its next step.
        REQUIRE(run.simulation->stepTo(40));
        CHECK_EQ(numbersOf(context.read(both, "weight")), (std::vector<double>{ 10, 11 }));
    }
}

namespace
{

/** @brief The scene of the row type tests: prims that store or declare `inputs:angle` and other names in several types.
 */
constexpr const char* g_kRowTypesScene = ISAACSIM_TEST_STAGE_HEADER R"usda(def Xform "X"
{
    int inputs:angle = 3
}
def Xform "X9"
{
    int inputs:angle = 9
}
def Xform "F"
{
    double inputs:angle = 7
}
def Xform "G"
{
    double inputs:angle = 0.1
}
def Xform "F0"
{
    float inputs:angle = 2
}
def DistantLight "L"
{
}
def DistantLight "LA"
{
    int inputs:angle = 5
}
def Xform "T"
{
    token size = "hey"
}
def Cube "C"
{
}
def Xform "A1"
{
    float[] inputs:angle = [5]
}
def Xform "A2"
{
    float[] inputs:angle = [6]
}
def SphereLight "SL" (prepend apiSchemas = ["ShapingAPI"])
{
}
def Xform "XS"
{
    int inputs:shaping:focus = 3
}
def Xform "DR" (prepend apiSchemas = ["PhysicsDriveAPI:a:b"])
{
}
def Xform "I"
{
    int drive:a:b:physics:stiffness = 4
}
def Sphere "SR"
{
    double radius = 2
}
def IsaacContactSensor "CS"
{
    float radius = 0.5
}
def IsaacContactSensor "CS0"
{
}
def Sphere "S1"
{
}
def Sphere "S2"
{
}
def Camera "K1"
{
    float4[] clippingPlanes = [(1, 2, 3, 4)]
}
def Camera "K3"
{
    float4[] clippingPlanes = [(1, 2, 3, 4), (5, 6, 7, 8)]
}
def Xform "Z"
{
}
def Xform "UT"
{
    token includedPurposes = "abc"
}
def Xform "US"
{
    string includedPurposes = "abc"
}
def Xform "US2"
{
    string includedPurposes = "def"
}
def RenderSettings "R"
{
}
def RenderSettings "R2"
{
}
)usda";

/** @brief A finalized context over g_kRowTypesScene, with the prims defined after finalize. */
std::shared_ptr<LocalContext> makeRowTypesContext()
{
    auto context = makeLocalContext();
    REQUIRE_UNARY(context->create(interfaces::SerializedUsd{ g_kRowTypesScene }).hasValue());
    REQUIRE_UNARY(context->finalize().hasValue());
    const auto stageId = context->getStageId();
    for (const auto* light : { "/D", "/LI", "/LD1", "/LD2" })
    {
        isaacsim::usd::ovstage::definePrim(stageId, light, "DistantLight");
    }
    REQUIRE_UNARY(context->createPrimAttribute(std::string("/LI"), "inputs:angle", "int").hasValue());
    REQUIRE_UNARY(
        context->write(std::string("/LI"), "inputs:angle", Values(array::Array(std::vector<int32_t>{ 13 }))).hasValue());
    for (const auto* light : { "/LD1", "/LD2" })
    {
        REQUIRE_UNARY(context->createPrimAttribute(std::string(light), "inputs:angle", "double").hasValue());
        REQUIRE_UNARY(
            context->write(std::string(light), "inputs:angle", Values(array::Array(std::vector<double>{ 0.25 }))).hasValue());
    }
    isaacsim::usd::ovstage::definePrim(stageId, "/K2", "Camera");
    // Text: a token beside a string fallback, and an asset array beside a token array fallback.
    for (const auto* prim : { "/RT", "/RV" })
    {
        isaacsim::usd::ovstage::definePrim(stageId, prim, "RenderVar");
    }
    REQUIRE_UNARY(context->createPrimAttribute(std::string("/RT"), "sourceName", "token").hasValue());
    Values hello(Values::StringList{ "hello" });
    hello.setTypeName("token");
    REQUIRE_UNARY(context->write(std::string("/RT"), "sourceName", hello).hasValue());
    for (const auto* prim : { "/PA", "/PB" })
    {
        isaacsim::usd::ovstage::definePrim(stageId, prim, "RenderSettings");
    }
    // A token[] stored where RenderVar declares a string.
    for (const auto* prim : { "/VA1", "/VA2" })
    {
        isaacsim::usd::ovstage::definePrim(stageId, prim, "RenderVar");
        REQUIRE_UNARY(context->createPrimAttribute(std::string(prim), "sourceName", "token[]").hasValue());
        Values tokens(Values::NestedStringList{ { prim } });
        tokens.setTypeName("token_array");
        REQUIRE_UNARY(context->write(std::string(prim), "sourceName", tokens).hasValue());
    }
    REQUIRE_UNARY(context->createPrimAttribute(std::string("/PA"), "includedPurposes", "asset[]").hasValue());
    Values assets(Values::NestedStringList{ { "/a.usd" } });
    assets.setTypeName("asset_array");
    REQUIRE_UNARY(context->write(std::string("/PA"), "includedPurposes", assets).hasValue());
    return context;
}

/** @brief A read's rows: their element type, their numbers as doubles, and their type name. */
struct ReadRows
{
    array::Dtype dtype = array::Dtype::UInt8();
    std::vector<double> numbers;
    std::optional<std::string> typeName;
};

/** @brief The rows of a read that must succeed with numbers. */
ReadRows readRows(const interfaces::Result<Values>& read)
{
    REQUIRE_MESSAGE(read.hasValue(), (read ? std::string() : read.getError().message));
    const auto* numbers = std::get_if<array::Array>(&read.getValue().getStorage());
    REQUIRE(numbers != nullptr);
    return { numbers->dtype(), numbers->flatten().toDtype(array::Dtype::Float64()).get<std::vector<double>>(),
             read.getValue().getTypeName() };
}

/** @brief Whether a failure is the refusal of rows of different types, naming the attribute. */
template <typename Value>
bool refusesRowTypes(const interfaces::Result<Value>& result, const std::string& attribute)
{
    if (result)
    {
        return false;
    }
    const auto& status = result.getError();
    const auto named = status.details.find("attribute");
    return interfaces::details::isIncompatibleRows(status) && named != status.details.end() &&
           named->second == interfaces::DetailValue(attribute);
}

/**
 * @brief Whether a failure refuses values of different types, naming the attribute: the context's refusal, or the
 * OVStage stage's own of stored values of different types, which carries no `incompatible_rows` detail.
 */
template <typename Value>
bool refusesMixedTypes(const interfaces::Result<Value>& result, const std::string& attribute)
{
    if (result || result.getError().code != StatusCode::eInvalidArgument)
    {
        return false;
    }
    const auto named = result.getError().details.find("attribute");
    return named != result.getError().details.end() && named->second == interfaces::DetailValue(attribute);
}

/** @brief A table's rows of its only column, each as its element type and numbers; no value for an empty row. */
std::vector<std::optional<ReadRows>> tableRows(const interfaces::Result<interfaces::AttributeTable>& table)
{
    REQUIRE_MESSAGE(table.hasValue(), (table ? std::string() : table.getError().message));
    REQUIRE_EQ(table.getValue().columns.size(), 1u);
    std::vector<std::optional<ReadRows>> rows;
    for (const auto& row : table.getValue().columns.front().rows)
    {
        rows.push_back(row ? std::optional<ReadRows>(ReadRows{
                                 row->dtype(), row->flatten().toDtype(array::Dtype::Float64()).get<std::vector<double>>(),
                                 std::nullopt }) :
                             std::nullopt);
    }
    return rows;
}

/**
 * @brief Checks that text of one kind beside a declaration of the other kind refuses in either order, and that prims
 * of one declaration, or of none, pass.
 */
void checkTextKinds(const LocalContext& context, std::optional<interfaces::Timestamp> time)
{
    using Paths = std::vector<std::string>;
    const std::string purposes = "includedPurposes";
    // A scalar token or string beside a RenderSettings' token[] fallback; a token[] stored where RenderVar declares a
    // string. test_text_row_types.py covers strings that the stage reads as dictionary ids.
    for (const auto& [paths, attribute] :
         std::vector<std::pair<Paths, std::string>>{ { { "/UT", "/R" }, purposes },
                                                     { { "/R", "/UT" }, purposes },
                                                     { { "/US", "/R" }, purposes },
                                                     { { "/R", "/US" }, purposes },
                                                     { { "/VA1", "/VA2" }, "sourceName" } })
    {
        CAPTURE(paths.front());
        CAPTURE(paths.back());
        const auto read = context.read(interfaces::Query(paths), attribute, time);
        CHECK_MESSAGE(refusesRowTypes(read, attribute), (read ? std::string() : read.getError().message));
    }
    const auto settings = context.read(interfaces::Query(Paths{ "/R", "/R2" }), purposes, time);
    CHECK_MESSAGE(settings.hasValue(), (settings ? std::string() : settings.getError().message));
    // Strings of prims that declare no `includedPurposes` trip the gate and pass.
    details::rowTypeCounts().reset();
    const auto strings = context.read(interfaces::Query(Paths{ "/US", "/US2" }), purposes, time);
    CHECK_MESSAGE(strings.hasValue(), (strings ? std::string() : strings.getError().message));
    CHECK_EQ(details::rowTypeCounts().trips.load(), size_t{ 1 });
}

/** @brief The states of the row type tests: paused and running, untimed and at the published time. */
const std::vector<std::pair<bool, std::optional<interfaces::Timestamp>>>& rowTypeStates()
{
    static const std::vector<std::pair<bool, std::optional<interfaces::Timestamp>>> s_kStates{
        { false, std::nullopt },
        { true, std::nullopt },
        { false, RunningContext::s_kPublishedTime },
        { true, RunningContext::s_kPublishedTime }
    };
    return s_kStates;
}

} // namespace

TEST_SUITE("LocalContext row types")
{
    TEST_CASE("A read of several prims refuses rows that may not have each prim's declared type, on every method")
    {
        RunningContext simulated(makeRowTypesContext());
        auto& context = *simulated.context;
        const std::string angle = "inputs:angle";
        using Paths = std::vector<std::string>;
        const std::vector<std::pair<Paths, std::string>> mixes{
            { { "/X", "/L" }, angle },
            { { "/L", "/X" }, angle },
            { { "/X", "/D" }, angle },
            { { "/X", "/F", "/L" }, angle },
            { { "/X", "/L", "/F" }, angle },
            { { "/X", "/F", "/D" }, angle },
            { { "/F0", "/G", "/D" }, angle },
            { { "/XS", "/SL" }, "inputs:shaping:focus" },
            { { "/LI", "/LA", "/L" }, angle },
            { { "/LD1", "/L" }, angle },
            { { "/T", "/C" }, "size" },
            { { "/C", "/T" }, "size" },
            { { "/A1", "/L" }, angle },
            { { "/A1", "/D" }, angle },
            { { "/DR", "/I" }, "drive:a:b:physics:stiffness" },
            // Declaring prims whose declarations disagree: the rows share one type.
            { { "/SR", "/CS0" }, "radius" },
            // Accepted false refusals: lights that store a type their schema does not declare.
            { { "/X9", "/LI" }, angle },
            { { "/LD1", "/LD2" }, angle },
        };
        for (const auto& [running, time] : rowTypeStates())
        {
            CAPTURE(running);
            CAPTURE(time.has_value());
            simulated.access->running = running;
            const bool published = running || time;
            for (const auto& [paths, attribute] : mixes)
            {
                CAPTURE(paths.front());
                CAPTURE(paths.back());
                const interfaces::Query query(paths);
                const auto read = context.read(query, attribute, time);
                // The stage refuses stored values of different types itself, without the `incompatible_rows` detail.
                const auto refuses = [&](const auto& result) {
                    return paths.front() == "/SR" ? refusesMixedTypes(result, attribute) :
                                                    refusesRowTypes(result, attribute);
                };
                CHECK_MESSAGE(refuses(read), (read ? std::string() : read.getError().message));
                // A column read that is not of articulation data is the read; published reads also with publication
                // times, and as a batch column.
                CHECK_UNARY(refuses(context.readColumns(query, attribute, { 0 }, time)));
                if (published)
                {
                    CHECK_UNARY(refuses(context.readWithTimestamps(query, attribute, time)));
                    CHECK_UNARY(refuses(context.readBatch(query, { attribute }, time)));
                }
            }
            // Prims that do not declare the name are not compared with the declarations: one trip, two structure reads.
            // Arrays trip the gate of a scalar declaration.
            for (const auto& [paths, numbers] : std::vector<std::pair<Paths, std::vector<double>>>{
                     { { "/X", "/X9" }, { 3, 9 } }, { { "/A1", "/A2" }, { 5, 6 } }, { { "/S1", "/S2" }, { 1, 1 } } })
            {
                CAPTURE(paths.front());
                const auto attribute = paths.front() == "/S1" ? std::string("radius") : angle;
                details::rowTypeCounts().reset();
                CHECK_EQ(readRows(context.read(interfaces::Query(paths), attribute, time)).numbers, numbers);
                CHECK_EQ(details::rowTypeCounts().trips.load(), size_t{ 1 });
                CHECK_EQ(details::rowTypeCounts().structureReads.load(), size_t{ 2 });
            }
            // Returned rows only: a prim without a value or fallback still fails the read as absent.
            const auto absent = context.read(interfaces::Query(Paths{ "/X", "/D", "/Z" }), angle, time);
            REQUIRE_FALSE(absent.hasValue());
            CHECK_UNARY(interfaces::details::isAbsent(absent.getError()));
            // A paused group read is physics' batch, which refuses it as before, not for its rows' types.
            if (!published)
            {
                CHECK_FALSE(refusesRowTypes(context.readBatch(interfaces::Query(Paths{ "/X", "/L" }), { angle }), angle));
            }
            checkTextKinds(context, time);
            // Text of different type names refuses in either order, untimed too, where the stage's own read of the
            // stored value names no type.
            for (const auto& [paths, attribute] :
                 std::vector<std::pair<Paths, std::string>>{ { { "/RT", "/RV" }, "sourceName" },
                                                             { { "/RV", "/RT" }, "sourceName" },
                                                             { { "/PA", "/PB" }, "includedPurposes" },
                                                             { { "/PB", "/PA" }, "includedPurposes" } })
            {
                CAPTURE(paths.front());
                const auto text = context.read(interfaces::Query(paths), attribute, time);
                CHECK_MESSAGE(refusesRowTypes(text, attribute), (text ? std::string() : text.getError().message));
            }
        }
    }

    TEST_CASE("Before a simulation, a finalized stage's read refuses a mix; an authored one is OpenUSD's, as before")
    {
        auto finalized = makeRowTypesContext();
        const interfaces::Query mixed(std::vector<std::string>{ "/X", "/L" });
        CHECK_UNARY(refusesRowTypes(finalized->read(mixed, "inputs:angle"), "inputs:angle"));
        CHECK_EQ(
            readRows(finalized->read(interfaces::Query(std::vector<std::string>{ "/X", "/X9" }), "inputs:angle")).numbers,
            std::vector<double>{ 3, 9 });
        checkTextKinds(*finalized, std::nullopt);
        // While authoring, OpenUSD stacks the rows in the first one's type: unchanged, and the same on develop.
        auto authored = makeLocalContext();
        REQUIRE_UNARY(authored->create(interfaces::SerializedUsd{ g_kRowTypesScene }).hasValue());
        const auto stacked = readRows(authored->read(mixed, "inputs:angle"));
        CHECK_EQ(stacked.dtype, array::Dtype::Int32());
        CHECK_EQ(stacked.numbers, std::vector<double>{ 3, 0 });
    }

    TEST_CASE("A published table refuses a row or fallback that its prim's type does not hold; a stage table reads it")
    {
        RunningContext simulated(makeRowTypesContext());
        auto& context = *simulated.context;
        const std::string angle = "inputs:angle";
        const auto light = static_cast<double>(0.53f);
        const auto f32 = array::Dtype::Float32();
        const auto i32 = array::Dtype::Int32();
        const auto f64 = array::Dtype::Float64();
        using Paths = std::vector<std::string>;
        using Rows = std::vector<std::optional<std::pair<array::Dtype, double>>>;
        const auto check = [&](const interfaces::Result<interfaces::AttributeTable>& table, const Rows& expected)
        {
            const auto rows = tableRows(table);
            REQUIRE_EQ(rows.size(), expected.size());
            for (size_t row = 0; row < rows.size(); ++row)
            {
                CAPTURE(row);
                REQUIRE_EQ(rows[row].has_value(), expected[row].has_value());
                if (rows[row])
                {
                    CHECK_EQ(rows[row]->dtype, expected[row]->first);
                    CHECK_EQ(rows[row]->numbers.front(), doctest::Approx(expected[row]->second));
                }
            }
        };
        for (const auto& [running, time] : rowTypeStates())
        {
            if (!running && !time)
            {
                continue;
            }
            CAPTURE(running);
            simulated.access->running = running;
            // A present row, or an empty row's fallback against the first present row it would be converted toward.
            for (const auto& [paths, attribute] :
                 std::vector<std::pair<Paths, std::string>>{ { { "/X", "/L" }, angle },
                                                             { { "/X", "/D" }, angle },
                                                             { { "/G", "/F0", "/D" }, angle },
                                                             { { "/DR", "/I" }, "drive:a:b:physics:stiffness" } })
            {
                CAPTURE(paths.front());
                CAPTURE(paths.back());
                CHECK_UNARY(
                    refusesRowTypes(context.readAttributes(interfaces::Query(paths), { attribute }, time), attribute));
            }
            // A float reference holds the light's float fallback; prims of different declarations each hold theirs.
            check(context.readAttributes(interfaces::Query(Paths{ "/F0", "/G", "/D" }), { angle }, time),
                  { { { f32, 2 } }, { { f64, 0.1 } }, { { f32, light } } });
            check(context.readAttributes(interfaces::Query(Paths{ "/SR", "/CS" }), { "radius" }, time),
                  { { { f64, 2 } }, { { f32, 0.5 } } });
            check(context.readAttributes(interfaces::Query(Paths{ "/CS", "/SR" }), { "radius" }, time),
                  { { { f32, 0.5 } }, { { f64, 2 } } });
            // A known limit, the same before: an unnamed published column lays out a scalar and a one-element array
            // alike, with the right bytes.
            check(context.readAttributes(interfaces::Query(Paths{ "/A1", "/L" }), { angle }, time),
                  { { { f32, 5 } }, { { f32, light } } });
            // And a column named after the array type, whose first present row is a one-element array, passes a
            // light's scalar fallback under that name.
            const auto named = context.readAttributes(interfaces::Query(Paths{ "/A1", "/D" }), { angle }, time);
            check(named, { { { f32, 5 } }, { { f32, light } } });
            CHECK_EQ(named.getValue().columns.front().typeName, std::optional<std::string>("float_array"));
        }
        // Paused: the stored fast path declines, and the stage reads each prim alone where the dense read refuses, so
        // an empty row takes its own fallback.
        simulated.access->running = false;
        const auto mixed = context.readAttributes(interfaces::Query(Paths{ "/X", "/D" }), { angle });
        check(mixed, { { { i32, 3 } }, { { f32, light } } });
        CHECK_FALSE(mixed.getValue().columns.front().typeName.has_value());
        check(context.readAttributes(interfaces::Query(Paths{ "/X", "/D", "/Z" }), { angle }),
              { { { i32, 3 } }, { { f32, light } }, std::nullopt });
        check(context.readAttributes(interfaces::Query(Paths{ "/CS", "/SR" }), { "radius" }),
              { { { f32, 0.5 } }, { { f64, 2 } } });
        // A camera without a value beside cameras whose arrays differ in length: an empty row whose fallback has the
        // column's type keeps the name, `float4[]` as `float4_array`.
        const auto planes = context.readAttributes(interfaces::Query(Paths{ "/K1", "/K3", "/K2" }), { "clippingPlanes" });
        REQUIRE_MESSAGE(planes.hasValue(), (planes ? std::string() : planes.getError().message));
        CHECK_EQ(planes.getValue().columns.front().typeName, std::optional<std::string>("float4_array"));
        CHECK_EQ(planes.getValue().columns.front().rows[2]->size(), 0);
        const auto shapes = context.readAttributes(interfaces::Query(Paths{ "/A1", "/L" }), { angle });
        REQUIRE_MESSAGE(shapes.hasValue(), (shapes ? std::string() : shapes.getError().message));
        CHECK_EQ(
            shapes.getValue().columns.front().rows[0]->ndim(), shapes.getValue().columns.front().rows[1]->ndim() + 1);
        // A text fallback is refused as before, in a table that holds numbers only.
        CHECK_EQ(getStatusCode(context.readAttributes(interfaces::Query(Paths{ "/RT", "/RV" }), { "sourceName" })),
                 StatusCode::eNotSupported);
    }

    TEST_CASE("A table of prims whose present rows each hold their own declared type passes, also selected by has()")
    {
        auto finalized = makeLocalContext();
        REQUIRE_UNARY(finalized
                          ->create(interfaces::SerializedUsd{ ISAACSIM_TEST_STAGE_HEADER R"usda(def Sphere "SR"
{
    double radius = 2
}
def IsaacContactSensor "CS"
{
    float radius = 0.5
}
)usda" })
                          .hasValue());
        REQUIRE_UNARY(finalized->finalize().hasValue());
        RunningContext simulated(finalized);
        interfaces::Query sized;
        sized.has("radius");
        for (const auto& [running, time] : rowTypeStates())
        {
            CAPTURE(running);
            CAPTURE(time.has_value());
            simulated.access->running = running;
            const auto table = simulated.context->readAttributes(sized, { "radius" }, time);
            REQUIRE_MESSAGE(table.hasValue(), (table ? std::string() : table.getError().message));
            const auto& column = table.getValue().columns.front();
            for (size_t row = 0; row < 2; ++row)
            {
                const bool sphere = table.getValue().paths[row] == "/SR";
                CHECK_EQ(column.rows[row]->dtype(), sphere ? array::Dtype::Float64() : array::Dtype::Float32());
            }
            // A plain read of both shares one type, which disagreeing declarations, or the stage, refuse.
            CHECK_UNARY(refusesMixedTypes(simulated.context->read(sized, "radius", time), "radius"));
        }
    }

    TEST_CASE("A filtered read of several arrays per prim lists its prims and passes when they did not change")
    {
        auto finalized = makeLocalContext();
        REQUIRE_UNARY(finalized
                          ->create(interfaces::SerializedUsd{ ISAACSIM_TEST_STAGE_HEADER R"usda(def Xform "M1"
{
}
def Xform "M2"
{
}
)usda" })
                          .hasValue());
        REQUIRE_UNARY(finalized->finalize().hasValue());
        const interfaces::Query both(std::vector<std::string>{ "/M1", "/M2" });
        const array::Array row(std::vector<float>{ 1.f, 2.f });
        REQUIRE_UNARY(finalized->write(both, "radius", Values(Values::ArrayList{ row, row })).hasValue());
        RunningContext simulated(finalized);
        interfaces::Query sized;
        sized.has("radius");
        for (const auto& [running, time] : rowTypeStates())
        {
            CAPTURE(running);
            CAPTURE(time.has_value());
            simulated.access->running = running;
            details::rowTypeCounts().reset();
            // The listed prims are read again, and the same arrays tell that the filter selected the same prims.
            const auto read = simulated.context->read(sized, "radius", time);
            REQUIRE_MESSAGE(read.hasValue(), (read ? std::string() : read.getError().message));
            CHECK_EQ(std::get<Values::ArrayList>(read.getValue().getStorage()).size(), size_t{ 2 });
            CHECK_EQ(details::rowTypeCounts().listings.load(), size_t{ 1 });
        }
    }

    TEST_CASE("Uniform reads pass the gate without reading structure; a declared name read over Spheres reads it once")
    {
        std::string usda = ISAACSIM_TEST_STAGE_HEADER;
        constexpr int kPrims = 1000;
        for (int prim = 0; prim < kPrims; ++prim)
        {
            usda += "def Xform \"V" + std::to_string(prim) +
                    "\"\n{\n    custom double value = " + std::to_string(prim) + "\n}\n";
            usda += "def DistantLight \"A" + std::to_string(prim) + "\"\n{\n}\n";
            usda += "def Sphere \"S" + std::to_string(prim) + "\"\n{\n}\n";
        }
        usda += "def Xform \"X\"\n{\n    int inputs:angle = 3\n}\n";
        for (const auto* scene : { "P0", "P1" })
        {
            usda += "def PhysicsScene \"" + std::string(scene) +
                    "\" (prepend apiSchemas = [\"PhysxSceneAPI\"])\n{\n    uint64 physxScene:gpuTempBufferCapacity = " +
                    (scene[1] == '0' ? "100" : "200") + "\n}\n";
        }
        auto finalized = makeLocalContext();
        REQUIRE_UNARY(finalized->create(interfaces::SerializedUsd{ usda }).hasValue());
        REQUIRE_UNARY(finalized->finalize().hasValue());
        RunningContext simulated(finalized);
        auto& context = *simulated.context;
        simulated.access->running = false;
        const auto named = [&](const std::string& prefix)
        {
            std::vector<std::string> paths;
            for (int prim = 0; prim < kPrims; ++prim)
            {
                paths.push_back("/" + prefix + std::to_string(prim));
            }
            return paths;
        };
        const auto& counts = details::rowTypeCounts();
        // Each uniform read: listed or by a filter, paused or at a time. `purpose` is populated text of one type.
        for (const auto& [prefix, attribute] : std::vector<std::pair<std::string, std::string>>{
                 { "V", "value" }, { "A", "inputs:angle" }, { "V", "purpose" } })
        {
            CAPTURE(attribute);
            interfaces::Query filtered;
            filtered.has(attribute);
            for (const auto time : { std::optional<interfaces::Timestamp>(),
                                     std::optional<interfaces::Timestamp>(RunningContext::s_kPublishedTime) })
            {
                CAPTURE(time.has_value());
                for (const auto& query : { interfaces::Query(named(prefix)), filtered })
                {
                    details::rowTypeCounts().reset();
                    const auto read = context.read(query, attribute, time);
                    // A filter on `inputs:angle` also selects /X, whose int its declaration refuses.
                    if (attribute == "inputs:angle" && !interfaces::details::QueryAccess::pathList(query))
                    {
                        CHECK_UNARY(refusesRowTypes(read, attribute));
                        CHECK_EQ(counts.trips.load(), size_t{ 1 });
                        CHECK_EQ(counts.listings.load(), size_t{ 1 });
                        continue;
                    }
                    REQUIRE_MESSAGE(read.hasValue(), (read ? std::string() : read.getError().message));
                    CHECK_EQ(counts.gates.load(), size_t{ 1 });
                    CHECK_EQ(counts.trips.load(), size_t{ 0 });
                    CHECK_EQ(counts.structureReads.load(), size_t{ 0 });
                    CHECK_EQ(counts.stacks.load(), size_t{ 0 });
                }
            }
        }
        for (const auto time : { std::optional<interfaces::Timestamp>(),
                                 std::optional<interfaces::Timestamp>(RunningContext::s_kPublishedTime) })
        {
            CAPTURE(time.has_value());
            // Schemas declare `radius` as a double and as a float: Spheres' doubles trip the gate, and their types and
            // schemas are read once, in two batched reads.
            details::rowTypeCounts().reset();
            CHECK_EQ(
                readRows(context.read(interfaces::Query(named("S")), "radius", time)).numbers.size(), size_t{ kPrims });
            CHECK_EQ(counts.trips.load(), size_t{ 1 });
            CHECK_EQ(counts.structureReads.load(), size_t{ 2 });
            CHECK_UNARY(refusesRowTypes(
                context.read(interfaces::Query(std::vector<std::string>{ "/X", "/A0" }), "inputs:angle", time),
                "inputs:angle"));
        }
        // A published table holds a scalar `uint64` of an unnamed column as one axis of one number.
        const auto capacities =
            tableRows(context.readAttributes(interfaces::Query(std::vector<std::string>{ "/P0", "/P1" }),
                                             { "physxScene:gpuTempBufferCapacity" }, RunningContext::s_kPublishedTime));
        REQUIRE_EQ(capacities.size(), 2u);
        CHECK_EQ(capacities[0]->numbers, std::vector<double>{ 100 });
        CHECK_EQ(capacities[1]->numbers, std::vector<double>{ 200 });
    }

    TEST_CASE("A checked read and a table finish while a writer waits for the write lock")
    {
        RunningContext simulated(makeRowTypesContext());
        auto& context = *simulated.context;
        simulated.access->running = false;
        // Lights that store no angle, so that each write first creates the attribute under the exclusive lock.
        constexpr int kWrites = 200;
        for (int light = 0; light < kWrites; ++light)
        {
            isaacsim::usd::ovstage::definePrim(context.getStageId(), "/W" + std::to_string(light), "DistantLight");
        }
        std::atomic<bool> stop{ false };
        std::atomic<int> written{ 0 };
        auto writer = std::async(std::launch::async,
                                 [&]
                                 {
                                     for (int light = 0; light < kWrites && !stop; ++light)
                                     {
                                         const auto write =
                                             context.write("/W" + std::to_string(light), "inputs:angle",
                                                           Values(array::Array(std::vector<float>{ 1.0f })));
                                         written += write.hasValue() ? 1 : 0;
                                     }
                                 });
        const interfaces::Query radii(std::vector<std::string>{ "/S1", "/S2" });
        auto reader = std::async(std::launch::async,
                                 [&]
                                 {
                                     int read = 0;
                                     for (int round = 0; round < kWrites; ++round)
                                     {
                                         read += context.read(radii, "radius").hasValue() ? 1 : 0;
                                         read += context.readAttributes(radii, { "radius" }).hasValue() ? 1 : 0;
                                     }
                                     return read;
                                 });
        // Bounded: a deadlocked thread cannot be joined, and a future's destructor would wait for it, so a deadlock
        // ends the process with a message instead of hanging the suite.
        const auto finishes = [](auto& task, const char* name)
        {
            if (task.wait_for(std::chrono::seconds(120)) != std::future_status::ready)
            {
                std::fprintf(stderr, "The %s deadlocked: it did not finish within 120 s\n", name);
                std::fflush(stderr);
                std::_Exit(EXIT_FAILURE);
            }
        };
        finishes(reader, "checked reader");
        stop = true;
        finishes(writer, "writer");
        CHECK_EQ(reader.get(), 2 * kWrites);
        CHECK_GT(written.load(), 0);
    }

    TEST_CASE("Every declared type beside a stored value of another type: a read passes with each prim's rows or refuses")
    {
        // Declarations come from the schema registry: concrete types, and single- and multiple-apply API schemas on
        // an Xform, one prim per distinct declared type, each beside an Xform that stores the attribute with an
        // incompatible type.
        struct Definition
        {
            std::string type;
            std::vector<std::string> applied;
        };
        const std::vector<Definition> definitions{
            { "Cube", {} },
            { "Sphere", {} },
            { "Capsule", {} },
            { "Mesh", {} },
            { "Points", {} },
            { "BasisCurves", {} },
            { "Camera", {} },
            { "DistantLight", {} },
            { "SphereLight", {} },
            { "RenderVar", {} },
            { "RenderSettings", {} },
            { "PhysicsScene", {} },
            { "PhysicsRevoluteJoint", {} },
            { "Shader", {} },
            { "SkelAnimation", {} },
            { "IsaacContactSensor", {} },
            { "Xform", { "PhysicsMassAPI" } },
            { "Xform", { "PhysicsRigidBodyAPI" } },
            { "Xform", { "ShapingAPI" } },
            { "Xform", { "PhysicsDriveAPI:angular" } },
            { "Xform", { "PhysicsLimitAPI:rotX" } },
        };
        auto schemas = makeLocalContext();
        const auto plain = schemas->getSchemaAttributes("Xform", {});
        REQUIRE_UNARY(plain.hasValue());
        struct Pick
        {
            Definition definition;
            std::string attribute;
            std::string stored;
            std::string value;
        };
        std::map<std::string, Pick> picks;
        // A stored type a row of the declared type is not, with a literal of it.
        const auto incompatible = [](const std::string& declared) -> std::pair<std::string, std::string>
        {
            const bool array = declared.size() > 6 && declared.substr(declared.size() - 6) == "_array";
            const auto base = array ? declared.substr(0, declared.size() - 6) : declared;
            if (base == "token" || base == "string" || base == "asset")
            {
                return array ? std::make_pair("int[]", "[1]") : std::make_pair("int", "1");
            }
            if (array)
            {
                return { base == "float" ? "float" : "int", "1" };
            }
            const bool integral = base == "int" || base == "uint" || base == "int64" || base == "uint64" ||
                                  base == "uchar" || base == "bool";
            return integral ? std::make_pair("double", "0.1") : std::make_pair("int", "1");
        };
        for (const auto& definition : definitions)
        {
            const auto declared = schemas->getSchemaAttributes(definition.type, definition.applied);
            REQUIRE_MESSAGE(declared.hasValue(), definition.type);
            for (const auto& attribute : declared.getValue())
            {
                const auto name = details::toValuesTypeName(attribute.typeName);
                const bool own = std::none_of(plain.getValue().begin(), plain.getValue().end(),
                                              [&](const auto& base) { return base.name == attribute.name; });
                if (!attribute.fallback || picks.count(name) || (!definition.applied.empty() && !own) ||
                    name.find("opaque") != std::string::npos || name.find("pathExpression") != std::string::npos)
                {
                    continue;
                }
                const auto [stored, value] = incompatible(name);
                picks.emplace(name, Pick{ definition, attribute.name, stored, value });
            }
        }
        CHECK_GE(picks.size(), size_t{ 20 });
        std::string usda = ISAACSIM_TEST_STAGE_HEADER;
        int index = 0;
        for (const auto& [name, pick] : picks)
        {
            std::string applied;
            for (const auto& schema : pick.definition.applied)
            {
                applied += " (prepend apiSchemas = [\"" + schema + "\"])";
            }
            const auto suffix = std::to_string(index++);
            usda += "def " + pick.definition.type + " \"S" + suffix + "\"" + applied + "\n{\n}\n";
            usda += "def Xform \"W" + suffix + "\"\n{\n    custom " + pick.stored + " " + pick.attribute + " = " +
                    pick.value + "\n}\n";
        }
        auto finalized = makeLocalContext();
        REQUIRE_UNARY(finalized->create(interfaces::SerializedUsd{ usda }).hasValue());
        REQUIRE_UNARY(finalized->finalize().hasValue());
        RunningContext simulated(finalized);
        auto& context = *simulated.context;
        simulated.access->running = false;
        // A row matches its prim's own read in its native element type: numbers, text or text arrays.
        const auto sameRow = [](const Values& rows, size_t row, const Values& own)
        {
            if (rows.getStorage().index() != own.getStorage().index())
            {
                return false;
            }
            if (const auto* numbers = std::get_if<array::Array>(&rows.getStorage()))
            {
                const auto mine = numbers->at(static_cast<int64_t>(row));
                const auto alone = std::get<array::Array>(own.getStorage()).at(0);
                return mine.dtype() == alone.dtype() && mine.shape() == alone.shape() &&
                       mine.toDtype(array::Dtype::Float64()).flatten().get<std::vector<double>>() ==
                           alone.toDtype(array::Dtype::Float64()).flatten().get<std::vector<double>>();
            }
            if (const auto* text = std::get_if<Values::StringList>(&rows.getStorage()))
            {
                return (*text)[row] == std::get<Values::StringList>(own.getStorage()).front();
            }
            if (const auto* lists = std::get_if<Values::NestedStringList>(&rows.getStorage()))
            {
                return (*lists)[row] == std::get<Values::NestedStringList>(own.getStorage()).front();
            }
            return false;
        };
        index = 0;
        for (const auto& [name, pick] : picks)
        {
            const auto suffix = std::to_string(index++);
            CAPTURE(name);
            CAPTURE(pick.attribute);
            CAPTURE(pick.stored);
            // The gate lists the declared type, found independently of this enumeration.
            const auto listed = isaacsim::usd::openusd::getDeclaredAttributeTypes(pick.attribute);
            CHECK_NE(std::find(listed.begin(), listed.end(), name), listed.end());
            for (const auto time : { std::optional<interfaces::Timestamp>(),
                                     std::optional<interfaces::Timestamp>(RunningContext::s_kPublishedTime) })
            {
                CAPTURE(time.has_value());
                for (const auto& paths : { std::vector<std::string>{ "/W" + suffix, "/S" + suffix },
                                           std::vector<std::string>{ "/S" + suffix, "/W" + suffix } })
                {
                    CAPTURE(paths.front());
                    const auto read = context.read(interfaces::Query(paths), pick.attribute, time);
                    if (!read)
                    {
                        // Refused as values of different types. Two failures are the same as before and return no
                        // wrong row: (b) reports rows that differ only in extents as absent, and World State fails to
                        // read numbers beside a text array.
                        const bool ownRead = std::all_of(
                            paths.begin(), paths.end(),
                            [&](const std::string& path)
                            { return context.read(interfaces::Query(path), pick.attribute, time).hasValue(); });
                        const bool extents = interfaces::details::isAbsent(read.getError()) && ownRead;
                        const bool worldState =
                            time && pick.stored == "int[]" && read.getError().code == StatusCode::eInternalError;
                        CHECK_MESSAGE((refusesMixedTypes(read, pick.attribute) || extents || worldState),
                                      read.getError().message);
                        continue;
                    }
                    for (size_t row = 0; row < paths.size(); ++row)
                    {
                        CAPTURE(paths[row]);
                        const auto own = context.read(interfaces::Query(paths[row]), pick.attribute, time);
                        REQUIRE_MESSAGE(own.hasValue(), (own ? std::string() : own.getError().message));
                        CHECK_UNARY(sameRow(read.getValue(), row, own.getValue()));
                    }
                }
            }
        }
        // A name no schema declares passes the gate without reading anything.
        CHECK_UNARY(isaacsim::usd::openusd::getDeclaredAttributeTypes("noSchemaDeclaresThis").empty());
    }
}
