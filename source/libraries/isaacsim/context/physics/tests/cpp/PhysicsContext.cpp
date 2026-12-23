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
#include <isaacsim/common/array/Functions.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/exceptions/details/CallScope.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/IStage.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>
#include <isaacsim/common/ovstage/IOrdinalParticipant.hpp>
#include <isaacsim/context/physics/PhysicsContext.hpp>
#include <isaacsim/physics/manager/EntityView.hpp>
#include <isaacsim/physics/manager/PhysicsManager.hpp>
#include <isaacsim/physics/manager/PhysicsParticipant.hpp>
#include <isaacsim/physics/registration/EngineExecution.hpp>
#include <isaacsim/physics/registration/IEntityView.hpp>
#include <isaacsim/physics/registration/Metadata.hpp>
#include <isaacsim/physics/registration/Physics.hpp>
#include <isaacsim/physics/registration/TensorRegistry.hpp>
#include <isaacsim/physics/registration/TensorSpecification.hpp>
#include <isaacsim/physics/registration/simulator/Simulation.hpp>
#include <isaacsim/physics/registration/simulator/Simulator.hpp>
#include <isaacsim/usd/ovstage/BlockingWait.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <future>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_set>
#include <utility>
#include <variant>
#include <vector>

using namespace isaacsim::context::physics;

namespace
{

namespace array = isaacsim::common::array;
namespace manager = isaacsim::physics::manager;
namespace registration = isaacsim::physics::registration;

using interfaces::Paths;
using interfaces::StatusCode;
using interfaces::Values;

const std::string g_kEngine = "simulation-physics-test";
const std::vector<std::string> g_kPaths{ "/World/A", "/World/B" };

/**
 * @brief State shared by the mock views, so tests can check what the engine received.
 */
struct EngineState
{
    std::vector<std::string> entityTypes{ "body" }; // What the entity-type resolver reports for any selection
    int resolutions = 0;
    int createdViews = 0;
    int massWrites = 0;
    int velocityReads = 0;
    int velocityWrites = 0;
    int transformReads = 0;
    bool rotateRows = false; // Rigid-body views order rows by rotating the selection left by one, not reversing it
    bool deferredFilled = false; // Whether "deferred" mock views identify their rows by prim path
    // The prim of each row of a "resolved" view of a selection, and the value each such prim holds.
    std::function<std::vector<std::string>(const std::vector<std::string>&)> resolve;
    std::map<std::string, float> rowValues;
    std::vector<array::Array> deferredWrites;
    std::map<std::string, std::vector<float>> velocities{ { "/World/A", std::vector<float>(6) },
                                                          { "/World/B", std::vector<float>(6) } };
    std::function<void()> onCreate; // Runs inside the entity factory, e.g. to change the simulation mid-creation
    std::vector<float> transforms;
    std::vector<std::vector<float>> pairs;
    // Buffers the "lent" operations of body views return on every read and the engine updates in place.
    std::optional<array::Array> lent;
    std::vector<array::Array> lentPair;
};

EngineState g_state;

registration::TensorSpecification makeSpecification(std::vector<int64_t> shapeHint, bool supports = true)
{
    registration::TensorSpecification specification;
    specification.dtype = array::Dtype::Float32();
    specification.shapeHint = std::move(shapeHint);
    specification.supports = supports;
    return specification;
}

std::vector<float> toFloats(const array::Array& data)
{
    return data.flatten().get<std::vector<float>>();
}

std::vector<float> toFloats(const interfaces::Values& values)
{
    return toFloats(std::get<array::Array>(values.getStorage()));
}

/**
 * @brief Mock "body" view: one value of 3 floats per entity, plus single-buffer, multi-buffer, read-only,
 * write-only and unsupported operations and every metadata kind.
 */
class MockBodyView : public manager::EntityView
{
public:
    explicit MockBodyView(std::vector<std::string> paths) : EntityView(std::move(paths))
    {
        const int64_t count = static_cast<int64_t>(getPrimPathPatterns().size());
        setEntityCount(count);
        const auto rows = [count](float value)
        {
            return array::Array(std::vector<float>(static_cast<size_t>(count * 3), value))
                .reshape(array::Shape(std::vector<int64_t>{ count, 3 }));
        };
        registerImplementation("transforms",
                               manager::GetImplementationFunction(
                                   [rows](const auto&, const auto&)
                                   {
                                       ++g_state.transformReads;
                                       return rows(1.f);
                                   }),
                               makeSpecification({ count, 3 }));
        registerImplementation("transforms",
                               manager::SetImplementationFunction([](const array::Array& data, const auto&)
                                                                  { g_state.transforms = toFloats(data); }),
                               makeSpecification({ count, 3 }));
        registerImplementation("pair",
                               manager::GetMultiImplementationFunction(
                                   [rows](const auto&, const auto&) {
                                       return std::vector<array::Array>{ rows(2.f), rows(3.f) };
                                   }),
                               makeSpecification({ count, 3 }));
        registerImplementation("pair",
                               manager::SetMultiImplementationFunction(
                                   [](const std::vector<array::Array>& data, const auto&)
                                   {
                                       g_state.pairs.clear();
                                       for (const auto& item : data)
                                       {
                                           g_state.pairs.push_back(toFloats(item));
                                       }
                                   }),
                               makeSpecification({ count, 3 }));
        registerImplementation(
            "accelerations", manager::GetImplementationFunction([rows](const auto&, const auto&) { return rows(4.f); }),
            makeSpecification({ count, 2, 5 }));
        registerImplementation("forces", manager::SetImplementationFunction([](const auto&, const auto&) {}),
                               makeSpecification({ count, 3 }));
        registerImplementation(
            "unsupported", manager::GetImplementationFunction([rows](const auto&, const auto&) { return rows(0.f); }),
            makeSpecification({ count, 3 }, false));
        registerImplementation("failing",
                               manager::GetImplementationFunction([](const auto&, const auto&) -> array::Array
                                                                  { throw std::runtime_error("engine failure"); }),
                               makeSpecification({ count, 3 }));
        // An engine that indexes out of range inside its callbacks, which must not read as a missing name.
        registerImplementation("indexing",
                               manager::GetImplementationFunction([](const auto&, const auto&) -> array::Array
                                                                  { throw std::out_of_range("engine index"); }),
                               makeSpecification({ count, 3 }));
        registerImplementation("indexing",
                               manager::SetImplementationFunction([](const auto&, const auto&)
                                                                  { throw std::out_of_range("engine index"); }),
                               makeSpecification({ count, 3 }));
        registerImplementation(
            "indexing-pair",
            manager::GetMultiImplementationFunction([](const auto&, const auto&) -> std::vector<array::Array>
                                                    { throw std::out_of_range("engine pair index"); }),
            makeSpecification({ count, 3 }));
        // Like an engine's reusable buffers: every read returns the same storage, which the engine changes later.
        registerImplementation("lent",
                               manager::GetImplementationFunction(
                                   [rows](const auto&, const auto&)
                                   {
                                       if (!g_state.lent)
                                       {
                                           g_state.lent = rows(1.f);
                                       }
                                       return *g_state.lent;
                                   }),
                               makeSpecification({ count, 3 }));
        registerImplementation("lent-pair",
                               manager::GetMultiImplementationFunction(
                                   [rows](const auto&, const auto&)
                                   {
                                       if (g_state.lentPair.empty())
                                       {
                                           g_state.lentPair = { rows(2.f), rows(3.f) };
                                       }
                                       return g_state.lentPair;
                                   }),
                               makeSpecification({ count, 3 }));
        registerMetadata("num-shapes", [] { return registration::Metadata(int64_t{ 4 }); });
        registerMetadata("scale", [] { return registration::Metadata(0.5); });
        registerMetadata("fixed", [] { return registration::Metadata(true); });
        registerMetadata("label", [] { return registration::Metadata(std::string("body")); });
        registerMetadata("names", [] { return registration::Metadata(std::vector<std::string>{ "a", "b" }); });
        registerMetadata("sizes", [] { return registration::Metadata(std::vector<int64_t>{ 1, 2, 3 }); });
    }

    std::vector<std::string> getResolvedPrimPaths() const override
    {
        std::vector<std::string> resolved;
        for (const auto& path : getPrimPathPatterns())
        {
            resolved.push_back(path + "/Resolved");
        }
        return resolved;
    }
};

// Return matching bodies in engine order, which can differ from the user's selection.
class MockRigidBodyView : public manager::EntityView
{
public:
    explicit MockRigidBodyView(const std::vector<std::string>& paths) : EntityView(paths)
    {
        // Like an engine, list each body once.
        for (auto it = paths.rbegin(); it != paths.rend(); ++it)
        {
            if (g_state.velocities.count(*it) && std::find(m_rows.begin(), m_rows.end(), *it) == m_rows.end())
            {
                m_rows.push_back(*it);
            }
        }
        if (g_state.rotateRows && !m_rows.empty())
        {
            // From the reversed selection, so the order is the selection rotated left by one.
            std::reverse(m_rows.begin(), m_rows.end());
            std::rotate(m_rows.begin(), m_rows.begin() + 1, m_rows.end());
        }
        const auto count = static_cast<int64_t>(m_rows.size());
        // One per-entity buffer and one contact buffer, whose rows are not entities.
        registerImplementation("impulses",
                               manager::GetMultiImplementationFunction(
                                   [count](const auto&, const auto&)
                                   {
                                       return std::vector<array::Array>{
                                           array::Array(std::vector<float>(static_cast<size_t>(count), 1.f)),
                                           array::Array(std::vector<float>(static_cast<size_t>(count + 2), 2.f))
                                       };
                                   }),
                               makeSpecification({ count }));
        registerImplementation("impulses", manager::SetMultiImplementationFunction([](const auto&, const auto&) {}),
                               makeSpecification({ count }));
        // Rows of a dynamic width: each body's first velocity component, twice.
        registerImplementation("links",
                               manager::GetImplementationFunction(
                                   [this, count](const auto&, const auto&)
                                   {
                                       std::vector<float> data;
                                       for (const auto& path : m_rows)
                                       {
                                           data.insert(data.end(), 2, g_state.velocities.at(path)[0]);
                                       }
                                       return array::Array(data).reshape(array::Shape({ count, int64_t{ 2 } }));
                                   }),
                               makeSpecification({ count, -1 }));
        registerImplementation("links", manager::SetImplementationFunction([](const auto&, const auto&) {}),
                               makeSpecification({ count, -1 }));
        setEntityCount(count);
        const int64_t maxLinks = std::find(m_rows.begin(), m_rows.end(), "/World/B") == m_rows.end() ? 1 : 3;
        registerImplementation(
            "link-velocities",
            manager::GetImplementationFunction(
                [count, maxLinks](const auto&, const auto&)
                {
                    return array::Array(std::vector<float>(static_cast<size_t>(count * maxLinks * 6), 1.f))
                        .reshape(array::Shape({ count, maxLinks, int64_t{ 6 } }));
                }),
            makeSpecification({ count, maxLinks, 6 }));
        const auto spec = makeSpecification({ count, 6 });
        registerImplementation(
            "masses", manager::SetImplementationFunction([](const auto&, const auto&) { ++g_state.massWrites; }),
            makeSpecification({ count, 1 }));
        registerImplementation("velocities",
                               manager::GetImplementationFunction(
                                   [this, count](const auto&, const auto&)
                                   {
                                       ++g_state.velocityReads;
                                       std::vector<float> packed;
                                       for (const auto& path : m_rows)
                                       {
                                           const auto& row = g_state.velocities.at(path);
                                           packed.insert(packed.end(), row.begin(), row.end());
                                       }
                                       return array::Array(packed).reshape(array::Shape({ count, int64_t{ 6 } }));
                                   }),
                               spec);
        registerImplementation("velocities",
                               manager::SetImplementationFunction(
                                   [this](const auto& data, const auto&)
                                   {
                                       ++g_state.velocityWrites;
                                       for (size_t row = 0; row < m_rows.size(); ++row)
                                       {
                                           g_state.velocities[m_rows[row]] = toFloats(data.at(static_cast<int64_t>(row)));
                                       }
                                   }),
                               spec);
    }

    std::vector<std::string> getResolvedPrimPaths() const override
    {
        return m_rows;
    }

private:
    std::vector<std::string> m_rows;
};

/**
 * @brief Mock view that cannot identify its rows by prim path while g_state.deferredFilled is false, with a 0 extent
 * for its "positions" rows and "velocities" too. A test flips the flag to make the same view identify its rows, in
 * reverse order, which no engine view does; it shows that a failed match is not cached.
 */
class MockDeferredView : public manager::EntityView
{
public:
    explicit MockDeferredView(const std::vector<std::string>& paths) : EntityView(paths)
    {
        const auto count = static_cast<int64_t>(paths.size());
        setEntityCount(count);
        auto specification = makeSpecification({ count, 0 });
        specification.hasUniformRows = true;
        registerImplementation("positions",
                               manager::GetImplementationFunction(
                                   [count](const auto&, const auto&)
                                   {
                                       std::vector<float> data;
                                       for (int64_t row = 0; row < count; ++row)
                                       {
                                           data.insert(data.end(), 2, static_cast<float>(row));
                                       }
                                       return array::Array(data).reshape(array::Shape({ count, int64_t{ 2 } }));
                                   }),
                               specification);
        registerImplementation("positions",
                               manager::SetImplementationFunction([](const array::Array& data, const auto&)
                                                                  { g_state.deferredWrites.push_back(data); }),
                               specification);
        auto velocities = makeSpecification({ count, 6 });
        velocities.hasUniformRows = true;
        registerImplementation("velocities",
                               manager::GetImplementationFunction(
                                   [this, count](const auto&, const auto&)
                                   {
                                       std::vector<float> packed;
                                       for (const auto& path : engineOrder())
                                       {
                                           const auto& row = g_state.velocities.at(path);
                                           packed.insert(packed.end(), row.begin(), row.end());
                                       }
                                       return array::Array(packed).reshape(array::Shape({ count, int64_t{ 6 } }));
                                   }),
                               velocities);
        registerImplementation("velocities",
                               manager::SetImplementationFunction(
                                   [this](const array::Array& data, const auto&)
                                   {
                                       const auto rows = engineOrder();
                                       for (size_t row = 0; row < rows.size(); ++row)
                                       {
                                           g_state.velocities[rows[row]] = toFloats(data.at(static_cast<int64_t>(row)));
                                       }
                                   }),
                               velocities);
    }

    // The rows follow the selection while the view cannot identify them, and are reversed once it can.
    std::vector<std::string> engineOrder() const
    {
        auto paths = getPrimPathPatterns();
        if (g_state.deferredFilled)
        {
            std::reverse(paths.begin(), paths.end());
        }
        return paths;
    }

    std::vector<std::string> getResolvedPrimPaths() const override
    {
        return g_state.deferredFilled ? engineOrder() : std::vector<std::string>{};
    }
};

/**
 * @brief Mock view whose rows are the prims that g_state.resolve reports for its selection, with one float per row.
 */
class MockResolvedView : public manager::EntityView
{
public:
    explicit MockResolvedView(const std::vector<std::string>& paths) : MockResolvedView(paths, g_state.resolve(paths))
    {
    }

private:
    MockResolvedView(const std::vector<std::string>& paths, std::vector<std::string> rows)
        : EntityView(paths, rows), m_rows(std::move(rows))
    {
        const auto count = static_cast<int64_t>(m_rows.size());
        registerMetadata("label", [] { return registration::Metadata(std::string("resolved")); });
        registerMetadata("links", [] { return registration::Metadata(int64_t{ 2 }); });
        setEntityCount(count);
        auto specification = makeSpecification({ count, 1 });
        specification.hasUniformRows = true;
        registerImplementation("values",
                               manager::GetImplementationFunction(
                                   [this, count](const auto&, const auto&)
                                   {
                                       std::vector<float> data;
                                       for (const auto& row : m_rows)
                                       {
                                           data.push_back(g_state.rowValues.at(row));
                                       }
                                       return array::Array(data).reshape(array::Shape({ count, int64_t{ 1 } }));
                                   }),
                               specification);
        registerImplementation("values",
                               manager::SetImplementationFunction(
                                   [this](const array::Array& data, const auto&)
                                   {
                                       const auto values = toFloats(data);
                                       for (size_t row = 0; row < m_rows.size(); ++row)
                                       {
                                           g_state.rowValues[m_rows[row]] = values.at(row);
                                       }
                                   }),
                               specification);
    }

    std::vector<std::string> m_rows;
};

/**
 * @brief Mock "other" view, which shares "transforms" with the body view and adds "extra", both of 3 floats of 9.
 */
class MockOtherView : public manager::EntityView
{
public:
    explicit MockOtherView(std::vector<std::string> paths) : EntityView(std::move(paths))
    {
        const int64_t count = static_cast<int64_t>(getPrimPathPatterns().size());
        setEntityCount(count);
        registerImplementation(
            "masses", manager::SetImplementationFunction([](const auto&, const auto&) { ++g_state.massWrites; }),
            makeSpecification({ count, 1 }));
        const auto rows = [count](const auto&, const auto&)
        {
            return array::Array(std::vector<float>(static_cast<size_t>(count * 3), 9.f))
                .reshape(array::Shape(std::vector<int64_t>{ count, 3 }));
        };
        for (const char* name : { "transforms", "extra" })
        {
            registerImplementation(name, manager::GetImplementationFunction(rows), makeSpecification({ count, 3 }));
        }
    }
};

/** @brief The stage the mock simulation reports attached; 0 for none. */
std::atomic<int64_t> g_attachedStage{ 0 };
/** @brief Whether the mock simulation's attached-stage query throws. */
std::atomic<bool> g_stageQueryFails{ false };

/**
 * @brief Registers a simulation that the physics manager can initialize, under a name.
 */
registration::SimulationId registerMockSimulation(const std::string& name)
{
    registration::SimulationBackend simulation;
    simulation.simulationFunctions.initialize = [](void*, const char*) { return true; };
    simulation.simulationFunctions.close = [] { return true; };
    simulation.simulationFunctions.hasAttachedStage = [] { return false; };
    simulation.simulationFunctions.getAttachedStage = []() -> int64_t
    {
        if (g_stageQueryFails)
        {
            throw std::runtime_error("stage query failure");
        }
        return g_attachedStage;
    };
    return registration::registerSimulation(simulation, name);
}

/**
 * @brief Registers the mock engine as the active engine, with its entity factories, for the duration of a test.
 */
struct MockEngine
{
    MockEngine()
    {
        g_state = EngineState{};
        simulationId = registerMockSimulation(g_kEngine);
        REQUIRE_UNARY(manager::PhysicsManager::getInstance().switchPhysicsEngine(g_kEngine));
        registration::TensorRegistry::getInstance().registerEntity(
            g_kEngine, "body",
            [](const std::vector<std::string>& paths, const std::optional<registration::EntityOptions>&)
            {
                ++g_state.createdViews;
                if (auto onCreate = std::exchange(g_state.onCreate, nullptr))
                {
                    onCreate();
                }
                return std::make_shared<MockBodyView>(paths);
            });
        registration::TensorRegistry::getInstance().registerEntity(
            g_kEngine, "other",
            [](const std::vector<std::string>& paths, const std::optional<registration::EntityOptions>&)
            {
                ++g_state.createdViews;
                return std::make_shared<MockOtherView>(paths);
            });
        registration::TensorRegistry::getInstance().registerEntity(
            g_kEngine, "rigid-body",
            [](const std::vector<std::string>& paths, const std::optional<registration::EntityOptions>&)
            {
                if (auto onCreate = std::exchange(g_state.onCreate, nullptr))
                {
                    onCreate();
                }
                return std::make_shared<MockRigidBodyView>(paths);
            });
        registration::TensorRegistry::getInstance().registerEntity(
            g_kEngine, "deferred",
            [](const std::vector<std::string>& paths, const std::optional<registration::EntityOptions>&)
            { return std::make_shared<MockDeferredView>(paths); });
        registration::TensorRegistry::getInstance().registerEntity(
            g_kEngine, "resolved",
            [](const std::vector<std::string>& paths, const std::optional<registration::EntityOptions>&)
            { return std::make_shared<MockResolvedView>(paths); });
        registration::TensorRegistry::getInstance().registerEntity(
            g_kEngine, "empty",
            [](const std::vector<std::string>&, const std::optional<registration::EntityOptions>&)
            { return std::shared_ptr<registration::IEntityView>(); });
        registration::TensorRegistry::getInstance().registerEntity(
            g_kEngine, "not-an-entity-view",
            [](const std::vector<std::string>&, const std::optional<registration::EntityOptions>&)
            {
                class BareEntityView : public registration::IEntityView
                {
                };
                return std::shared_ptr<registration::IEntityView>(std::make_shared<BareEntityView>());
            });
        registration::TensorRegistry::getInstance().registerEntityTypeResolver(g_kEngine,
                                                                               [](const std::vector<std::string>&)
                                                                               {
                                                                                   ++g_state.resolutions;
                                                                                   return g_state.entityTypes;
                                                                               });
    }

    ~MockEngine()
    {
        registration::TensorRegistry::getInstance().unregisterEntityTypeResolver(g_kEngine);
        registration::TensorRegistry::getInstance().unregisterEntity(g_kEngine, "body");
        registration::TensorRegistry::getInstance().unregisterEntity(g_kEngine, "other");
        registration::TensorRegistry::getInstance().unregisterEntity(g_kEngine, "empty");
        registration::TensorRegistry::getInstance().unregisterEntity(g_kEngine, "deferred");
        registration::TensorRegistry::getInstance().unregisterEntity(g_kEngine, "resolved");
        registration::TensorRegistry::getInstance().unregisterEntity(g_kEngine, "not-an-entity-view");
        registration::TensorRegistry::getInstance().unregisterEntity(g_kEngine, "rigid-body");
        registration::unregisterSimulation(simulationId);
    }

    registration::SimulationId simulationId;
};

template <class Value>
StatusCode getStatusCode(const interfaces::Result<Value>& result)
{
    REQUIRE_FALSE(result.hasValue());
    return result.getError().code;
}

array::Array readArray(const PhysicsContext& context, const std::string& attribute)
{
    auto values = context.read(g_kPaths, attribute);
    REQUIRE_UNARY(values.hasValue());
    const auto* numeric = std::get_if<array::Array>(&values.getValue().getStorage());
    REQUIRE(numeric != nullptr);
    return *numeric;
}

/** @brief Number of waits that ran through countingHook(). */
std::atomic<int> g_hookedWaits{ 0 };

/**
 * @brief Blocking-wait hook that counts the waits it runs, as one that releases the interpreter lock would run them.
 */
void countingHook(void* state, void (*wait)(void* state))
{
    ++g_hookedWaits;
    wait(state);
}

/**
 * @brief Resets the stage that the mock simulation reports, and its query failure, at the end of a test.
 */
struct AttachedStageReset
{
    ~AttachedStageReset()
    {
        g_attachedStage = 0;
        g_stageQueryFails = false;
    }
};

/**
 * @brief Gets each data call of a context on the rigid-body velocity of g_kPaths, which returns the code it fails with,
 * or none.
 */
std::vector<std::function<std::optional<StatusCode>()>> dataCalls(PhysicsContext& context)
{
    const interfaces::Query paths(g_kPaths);
    const std::string linear = "physics:velocity";
    const auto vectors = array::Array(std::vector<float>{ 1, 2, 3, 4, 5, 6 });
    const auto code = [](const auto& result)
    { return result ? std::optional<StatusCode>() : std::optional<StatusCode>(result.getError().code); };
    return { [=, &context] { return code(context.read(paths, linear)); },
             [=, &context] { return code(context.read(paths, "physics-entity-types")); },
             [=, &context] { return code(context.hasAttribute(paths, linear)); },
             [=, &context] { return code(context.write(paths, linear, vectors)); },
             [=, &context] { return code(context.readBatch(paths, { linear })); },
             [=, &context] { return code(context.readAttributes(paths, { linear })); },
             [=, &context] {
                 return code(context.writeBatch({ { paths, linear, vectors } }));
             } };
}

/**
 * @brief Makes each data call of a context on the rigid-body velocity of g_kPaths, as the code it fails with, or none.
 */
std::vector<std::optional<StatusCode>> callOutcomes(PhysicsContext& context)
{
    std::vector<std::optional<StatusCode>> outcomes;
    for (const auto& call : dataCalls(context))
    {
        outcomes.push_back(call());
    }
    return outcomes;
}

/**
 * @brief Whether a context's read of a name fails so that a caller with the stage reads the stage instead: not found,
 * absent, not supported or a failed precondition, and not owned by physics.
 */
bool fallsBack(const PhysicsContext& context, const std::vector<std::string>& paths, const std::string& attribute)
{
    const auto read = context.read(paths, attribute);
    if (read || isPhysicsOwned(read.getError()))
    {
        return false;
    }
    const auto code = read.getError().code;
    return code == StatusCode::eNotFound || code == StatusCode::eNotSupported ||
           code == StatusCode::ePreconditionFailed || interfaces::details::isAbsent(read.getError());
}

/**
 * @brief Replaces the mock engine's factories with a "body" factory whose catalog lists only `transforms` and a
 * "rigid-body" factory whose catalog lists only `velocities`, `masses` and `impulses`.
 */
void registerCatalogs()
{
    auto& registry = registration::TensorRegistry::getInstance();
    for (const auto& entity : registry.listEntities(g_kEngine))
    {
        registry.unregisterEntity(g_kEngine, entity);
    }
    registry.registerEntity(
        g_kEngine, "body",
        [](const std::vector<std::string>& paths, const std::optional<registration::EntityOptions>&)
        {
            ++g_state.createdViews;
            return std::make_shared<MockBodyView>(paths);
        },
        std::unordered_set<std::string>{ "transforms" });
    registry.registerEntity(
        g_kEngine, "rigid-body",
        [](const std::vector<std::string>& paths, const std::optional<registration::EntityOptions>&)
        {
            ++g_state.createdViews;
            if (auto onCreate = std::exchange(g_state.onCreate, nullptr))
            {
                onCreate();
            }
            return std::make_shared<MockRigidBodyView>(paths);
        },
        std::unordered_set<std::string>{ "velocities", "masses", "impulses" });
}

} // namespace

TEST_SUITE("PhysicsContext")
{
    TEST_CASE("A context over a stage uses the engine only while it reports that stage or none attached")
    {
        MockEngine engine;
        g_state.entityTypes = { "rigid-body" };
        AttachedStageReset attachedReset;
        const std::vector<std::optional<StatusCode>> served(7);
        const std::vector<std::optional<StatusCode>> refused(7, StatusCode::ePreconditionFailed);
        PhysicsContext overSeven(7);
        auto made = makePhysicsContext(7);
        g_attachedStage = 7;
        CHECK(callOutcomes(overSeven) == served);
        CHECK(callOutcomes(*made) == served);
        // An engine attached to another stage, or whose stage cannot be told, is not used.
        g_attachedStage = 8;
        const auto reads = g_state.velocityReads, writes = g_state.velocityWrites;
        CHECK(callOutcomes(overSeven) == refused);
        CHECK(callOutcomes(*made) == refused);
        CHECK(g_state.velocityReads == reads);
        CHECK(g_state.velocityWrites == writes);
        g_stageQueryFails = true;
        CHECK(callOutcomes(overSeven) == refused);
        g_stageQueryFails = false;
        // An engine that reports no stage is used, as a Newton participant reports, as is any engine by a context over
        // no stage.
        g_attachedStage = 0;
        CHECK(callOutcomes(overSeven) == served);
        g_attachedStage = 8;
        PhysicsContext anyStage;
        CHECK(callOutcomes(anyStage) == served);
        CHECK(callOutcomes(*makePhysicsContext()) == served);
    }

    TEST_CASE("While another call holds the engine, a context over another stage is refused rather than busy")
    {
        MockEngine engine;
        g_state.entityTypes = { "rigid-body" };
        AttachedStageReset attachedReset;
        g_attachedStage = 7;
        PhysicsContext overSeven(7), overEight(8), anyStage;
        std::vector<std::optional<StatusCode>> other, same, unscoped;
        // The entity factory runs inside the engine access of the batch write below, which excludes every other call.
        g_state.onCreate = [&]
        {
            other = callOutcomes(overEight);
            same = callOutcomes(overSeven);
            unscoped = callOutcomes(anyStage);
        };
        const auto vectors = array::Array(std::vector<float>{ 1, 2, 3, 4, 5, 6 });
        REQUIRE_UNARY(
            PhysicsContext(7).writeBatch({ { interfaces::Query(g_kPaths), "physics:velocity", vectors } }).hasValue());
        CHECK(other == std::vector<std::optional<StatusCode>>(7, StatusCode::ePreconditionFailed));
        const std::vector<std::optional<StatusCode>> busy(7, StatusCode::eUnavailable);
        CHECK(same == busy);
        CHECK(unscoped == busy);
        // Once the engine is free, the context over another stage is refused alike.
        CHECK(callOutcomes(overEight) == std::vector<std::optional<StatusCode>>(7, StatusCode::ePreconditionFailed));
    }

    TEST_CASE(
        "A call on another thread waits for the engine through the blocking-wait hook, unless its stage is not "
        "the engine's")
    {
        MockEngine engine;
        g_state.entityTypes = { "rigid-body" };
        AttachedStageReset attachedReset;
        g_attachedStage = 7;
        PhysicsContext overSeven(7), overEight(8);
        std::promise<void> entered, release;
        std::shared_future<void> released = release.get_future().share();
        // Joined after the teardown below releases the holder and removes the hook, also if a check fails.
        std::future<bool> holder;
        std::vector<std::future<std::optional<StatusCode>>> refused, waiting;
        std::future<bool> refusedProbe, waitingProbe;
        struct Teardown
        {
            std::promise<void>& release;
            bool released = false;
            ~Teardown()
            {
                if (!released)
                {
                    release.set_value();
                }
                isaacsim::usd::ovstage::exchangeBlockingWaitHook(&countingHook, nullptr);
            }
        } teardown{ release };
        g_hookedWaits = 0;
        REQUIRE(isaacsim::usd::ovstage::exchangeBlockingWaitHook(nullptr, &countingHook));
        // The entity factory runs inside the engine access of the batch write below, and holds it until released.
        g_state.onCreate = [&]
        {
            entered.set_value();
            released.wait();
        };
        const auto vectors = array::Array(std::vector<float>{ 1, 2, 3, 4, 5, 6 });
        holder = std::async(std::launch::async,
                            [&vectors] {
                                return PhysicsContext(7)
                                    .writeBatch({ { interfaces::Query(g_kPaths), "physics:velocity", vectors } })
                                    .hasValue();
                            });
        entered.get_future().wait();
        CHECK_EQ(g_hookedWaits, 0);
        const auto start = [](const auto& call) { return std::async(std::launch::async, call); };
        const auto settled = [](const auto& future)
        { return future.wait_for(std::chrono::seconds(10)) == std::future_status::ready; };
        // A context over a stage the engine does not simulate is refused at once, and so falls back to the stage.
        for (const auto& call : dataCalls(overEight))
        {
            refused.push_back(start(call));
        }
        refusedProbe = start([&] { return details::servesNoneOf(overEight, g_kPaths, { "transforms" }); });
        for (auto& outcome : refused)
        {
            REQUIRE(settled(outcome));
            CHECK_EQ(outcome.get(), std::optional<StatusCode>(StatusCode::ePreconditionFailed));
        }
        REQUIRE(settled(refusedProbe));
        CHECK_UNARY(refusedProbe.get());
        // A read that needs no engine does not wait for it.
        CHECK_UNARY(overSeven.read(g_kPaths, "usd-prim-type").hasValue());
        CHECK_EQ(g_hookedWaits, 0);
        // Every data call, and the fallback probe, waits for the holder through the hook, so a Python caller would
        // release the interpreter lock meanwhile, instead of failing.
        for (const auto& call : dataCalls(overSeven))
        {
            waiting.push_back(start(call));
        }
        waitingProbe = start([&] { return details::servesNoneOf(overSeven, g_kPaths, { "color", "transforms" }); });
        const int expected = static_cast<int>(waiting.size()) + 1;
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
        while (g_hookedWaits < expected && std::chrono::steady_clock::now() < deadline)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        CHECK_EQ(g_hookedWaits, expected);
        for (const auto& outcome : waiting)
        {
            CHECK(outcome.wait_for(std::chrono::seconds(0)) == std::future_status::timeout);
        }
        teardown.released = true;
        release.set_value();
        CHECK_UNARY(holder.get());
        for (auto& outcome : waiting)
        {
            CHECK_EQ(outcome.get(), std::optional<StatusCode>());
        }
        CHECK_EQ(waitingProbe.get(), details::servesNoneOf(overSeven, g_kPaths, { "color", "transforms" }));
    }

    TEST_CASE("Fields are classified by owner without constructing tensor views")
    {
        // Rigid-body schema fields, the unpublished articulation topology and the resolved entity types are engine data
        // with or without an engine, and structural names never are.
        for (const auto* name :
             { "physics:velocity", "rigid-body:masses", "articulation:dof-paths", "physics-entity-types" })
        {
            CAPTURE(name);
            CHECK_EQ(PhysicsContext::classifyField(name), FieldOwner::eEngine);
        }
        // A name that no catalog lists is a stage attribute. It is unique to this test, so no catalog that another test
        // registered can list it.
        CHECK_EQ(PhysicsContext::classifyField("classified-without-a-catalog"), FieldOwner::eStage);
        MockEngine engine;
        auto& registry = registration::TensorRegistry::getInstance();
        for (const auto& entity : registry.listEntities(g_kEngine))
        {
            registry.unregisterEntity(g_kEngine, entity);
        }
        int factories = 0;
        const auto factory = [&](const auto& paths, const auto&)
        {
            ++factories;
            return std::make_shared<MockRigidBodyView>(paths);
        };
        registry.registerEntity(
            g_kEngine, "rigid-body", factory, std::unordered_set<std::string>{ "velocities", "masses" });
        // With an active engine, its catalogs name the rest: an operation and its shape are engine data on simulated
        // bodies, as USD schemas use some of the same unscoped names, and scoped names are engine data. A stage
        // attribute is neither.
        CHECK_EQ(PhysicsContext::classifyField("velocities"), FieldOwner::eBody);
        CHECK_EQ(PhysicsContext::classifyField("velocities:shape"), FieldOwner::eBody);
        CHECK_EQ(PhysicsContext::classifyField("rigid-body:velocities"), FieldOwner::eEngine);
        CHECK_EQ(PhysicsContext::classifyField("physics-entity-types"), FieldOwner::eEngine);
        CHECK_EQ(PhysicsContext::classifyField("xformOp:scale"), FieldOwner::eStage);
        // A factory without a catalog may expose any name except a structural one, so the others are unknown.
        registry.registerEntity(g_kEngine, "custom", factory);
        CHECK_EQ(PhysicsContext::classifyField("velocities"), FieldOwner::eBody);
        CHECK_EQ(PhysicsContext::classifyField("color"), FieldOwner::eUnknown);
        CHECK_EQ(PhysicsContext::classifyField("usd-prim-type"), FieldOwner::eStage);
        registry.unregisterEntity(g_kEngine, "custom");
        CHECK_EQ(factories, 0);
    }

    TEST_CASE("Without a single active engine, a name a registered engine's catalog lists is engine data")
    {
        auto& registry = registration::TensorRegistry::getInstance();
        registry.registerEntity(
            "inactive-catalog-engine", "articulation",
            [](const auto&, const auto&) -> std::shared_ptr<registration::IEntityView> { return nullptr; },
            std::unordered_set<std::string>{ "dof-positions" });
        CHECK_EQ(PhysicsContext::classifyField("articulation:dof-positions"), FieldOwner::eEngine);
        CHECK_EQ(PhysicsContext::classifyField("articulation:dof-limits"), FieldOwner::eStage);
        registry.unregisterEntity("inactive-catalog-engine", "articulation");
        CHECK_EQ(PhysicsContext::classifyField("articulation:dof-positions"), FieldOwner::eStage);
    }

    TEST_CASE("One engine's catalogs alone classify a name for that engine")
    {
        auto& registry = registration::TensorRegistry::getInstance();
        const auto view = [](const auto&, const auto&) -> std::shared_ptr<registration::IEntityView> { return nullptr; };
        registry.registerEntity(
            "force-catalog-engine", "rigid-body", view, std::unordered_set<std::string>{ "apply-forces" });
        registry.registerEntity(
            "other-force-catalog-engine", "rigid-body", view, std::unordered_set<std::string>{ "forces" });
        // Another registered engine's catalog never decides, though classifyField() consults every registered engine
        // without a single active one.
        CHECK_EQ(PhysicsContext::classifyFieldForEngine("forces", "force-catalog-engine"), FieldOwner::eStage);
        CHECK_EQ(PhysicsContext::classifyFieldForEngine("rigid-body:forces", "force-catalog-engine"), FieldOwner::eStage);
        CHECK_EQ(PhysicsContext::classifyFieldForEngine("apply-forces", "force-catalog-engine"), FieldOwner::eBody);
        CHECK_EQ(PhysicsContext::classifyFieldForEngine("rigid-body:apply-forces", "force-catalog-engine"),
                 FieldOwner::eEngine);
        CHECK_EQ(PhysicsContext::classifyFieldForEngine("forces", "other-force-catalog-engine"), FieldOwner::eBody);
        // Engine data by name and structure are classified as classifyField() classifies them.
        CHECK_EQ(PhysicsContext::classifyFieldForEngine("physics:velocity", "force-catalog-engine"), FieldOwner::eEngine);
        CHECK_EQ(PhysicsContext::classifyFieldForEngine("usd-prim-type", "force-catalog-engine"), FieldOwner::eStage);
        // An engine that registered nothing lists nothing.
        CHECK_EQ(PhysicsContext::classifyFieldForEngine("apply-forces", "unregistered-engine"), FieldOwner::eStage);
        registry.unregisterEntity("force-catalog-engine", "rigid-body");
        registry.unregisterEntity("other-force-catalog-engine", "rigid-body");
    }

    TEST_CASE("Applied schemas name the entities whose own engine's catalogs decide an unscoped name")
    {
        auto& registry = registration::TensorRegistry::getInstance();
        const std::string engine = "scoped-catalog-engine";
        const auto noView = [](const auto&, const auto&) -> std::shared_ptr<registration::IEntityView>
        { return nullptr; };
        // Each entity type's catalog lists one name of its own, so a match names the entity type that decided it.
        const std::vector<std::pair<std::string, std::string>> catalogs{
            { "articulation", "articulation-only" },    { "rigid-body", "scoped-velocities" },
            { "rigid-contact", "contact-only" },        { "volume-deformable-body", "volume-only" },
            { "deformable-material", "material-only" }, { "sdf-shape", "sdf-only" },
        };
        for (const auto& [entity, name] : catalogs)
        {
            registry.registerEntity(engine, entity, noView, std::unordered_set<std::string>{ name });
        }
        registry.registerEntityTypeResolver(
            engine, [](const auto&) { return std::vector<std::string>{}; }, {},
            { { "articulation", { "PhysicsArticulationRootAPI" } },
              { "rigid-body", { "PhysicsRigidBodyAPI" } },
              { "rigid-contact", { "PhysxContactReportAPI" } },
              { "volume-deformable-body", { "OmniPhysicsDeformableBodyAPI", "OmniPhysicsVolumeDeformableSimAPI" } },
              { "deformable-material", { "OmniPhysicsDeformableMaterialAPI" } },
              { "sdf-shape", { "PhysicsCollisionAPI", "PhysxSDFMeshCollisionAPI" } } });
        using Prims = std::vector<std::vector<std::string>>;
        const auto lists = [](const Prims& prims, std::string_view name)
        { return PhysicsContext::catalogsListForEntities(prims, name); };
        // A prim is an entity when it has every schema of the entity's rule, and any selected entity decides.
        CHECK_FALSE(lists(Prims{ { "MaterialBindingAPI" } }, "scoped-velocities"));
        CHECK(lists(Prims{ { "PhysicsRigidBodyAPI" } }, "scoped-velocities"));
        CHECK(lists(Prims{ { "PhysicsRigidBodyAPI" } }, "scoped-velocities:shape"));
        CHECK(lists(Prims{ {}, { "PhysicsRigidBodyAPI" } }, "scoped-velocities"));
        CHECK_FALSE(lists(Prims{ { "PhysicsArticulationRootAPI" } }, "scoped-velocities"));
        CHECK(lists(Prims{ { "PhysicsRigidBodyAPI", "PhysicsArticulationRootAPI" } }, "articulation-only"));
        CHECK(lists(Prims{ { "OmniPhysicsVolumeDeformableSimAPI", "OmniPhysicsDeformableBodyAPI" } }, "volume-only"));
        CHECK_FALSE(lists(Prims{ { "OmniPhysicsVolumeDeformableSimAPI" } }, "volume-only"));
        CHECK(lists(Prims{ { "OmniPhysicsDeformableMaterialAPI" } }, "material-only"));
        CHECK(lists(Prims{ { "PhysicsRigidBodyAPI", "PhysxContactReportAPI" } }, "contact-only"));
        CHECK_FALSE(lists(Prims{ { "PhysicsRigidBodyAPI" } }, "contact-only"));
        CHECK(lists(Prims{ { "PhysxSDFMeshCollisionAPI", "PhysicsCollisionAPI" } }, "sdf-only"));
        CHECK_FALSE(lists(Prims{ { "PhysxSDFMeshCollisionAPI" } }, "sdf-only"));
        // A scoped name names its own entity, so no catalog of the prims' entities decides it.
        CHECK_FALSE(lists(Prims{ { "PhysicsRigidBodyAPI" } }, "rigid-body:scoped-velocities"));
        SUBCASE("Without an active engine, each registered engine's rules pair only with its own catalogs")
        {
            const std::string other = "other-scoped-catalog-engine";
            // Another engine takes any rigid body as a contact sensor; its contact catalog lists a name of its own.
            registry.registerEntity(other, "rigid-contact", noView, std::unordered_set<std::string>{ "other-only" });
            registry.registerEntityTypeResolver(
                other, [](const auto&) { return std::vector<std::string>{}; }, {},
                { { "rigid-body", { "PhysicsRigidBodyAPI" } }, { "rigid-contact", { "PhysicsRigidBodyAPI" } } });
            CHECK(lists(Prims{ { "PhysicsRigidBodyAPI" } }, "other-only"));
            // The first engine's contact catalog applies only to its own contact sensors.
            CHECK_FALSE(lists(Prims{ { "PhysicsRigidBodyAPI" } }, "contact-only"));
            CHECK(lists(Prims{ { "PhysicsRigidBodyAPI", "PhysxContactReportAPI" } }, "contact-only"));
            registry.unregisterEntityTypeResolver(other);
            registry.unregisterEntity(other, "rigid-contact");
            CHECK_FALSE(lists(Prims{ { "PhysicsRigidBodyAPI" } }, "other-only"));
        }
        registry.unregisterEntityTypeResolver(engine);
        for (const auto& [entity, name] : catalogs)
        {
            registry.unregisterEntity(engine, entity);
        }
        CHECK_FALSE(lists(Prims{ { "PhysicsRigidBodyAPI" } }, "scoped-velocities"));
    }

    TEST_CASE("A stage's participants' engines classify its names, by registered names that differ in case")
    {
        // An engine registered in mixed case, whose participant names it in lowercase, and another engine.
        class Execution final : public registration::EngineExecution
        {
        public:
            interfaces::Result<void> initialize(const isaacsim::common::ovstage::NativeInitialization&) override
            {
                return {};
            }

            interfaces::Result<bool> execute(const isaacsim::common::ovstage::NativeActivation&) override
            {
                return false;
            }

            interfaces::Result<void> close() override
            {
                return {};
            }
        };
        const std::string engine = "MixedCaseStageEngine";
        const std::string other = "OtherStageEngine";
        registration::SimulationBackend simulation;
        simulation.executionFactory = []() -> interfaces::Result<std::shared_ptr<registration::EngineExecution>>
        { return std::shared_ptr<registration::EngineExecution>(std::make_shared<Execution>()); };
        const auto simulationId = registration::registerSimulation(simulation, engine);
        auto& registry = registration::TensorRegistry::getInstance();
        const auto noView = [](const auto&, const auto&) -> std::shared_ptr<registration::IEntityView>
        { return nullptr; };
        registry.registerEntity(engine, "rigid-body", noView, std::unordered_set<std::string>{ "mixed-stage-only" });
        registry.registerEntityTypeResolver(engine, [](const auto&) { return std::vector<std::string>{}; }, {},
                                            { { "rigid-body", { "PhysicsRigidBodyAPI" } } });
        registry.registerEntity(other, "rigid-body", noView, std::unordered_set<std::string>{ "other-stage-only" });
        registry.registerEntityTypeResolver(other, [](const auto&) { return std::vector<std::string>{}; }, {},
                                            { { "rigid-body", { "PhysicsRigidBodyAPI" } } });
        constexpr int64_t stageId = 5151;
        manager::PhysicsConfig config;
        config.engine = "mixedcasestageengine";
        auto physics = manager::makePhysics(config);
        REQUIRE_UNARY(physics.hasValue());
        int stage = 0;
        REQUIRE_UNARY(physics.getValue()
                          ->initializeNative(isaacsim::common::ovstage::NativeInitialization{
                              isaacsim::common::ovstage::NativeStage{ &stage, stageId }, 1, 2 })
                          .hasValue());
        using Prims = std::vector<std::vector<std::string>>;
        // The participant's engine classifies the stage's names, by the name it registered its catalogs and rules
        // under, and only it does.
        CHECK_EQ(PhysicsContext::classifyField("mixed-stage-only", stageId), FieldOwner::eBody);
        CHECK(PhysicsContext::catalogsListForEntities(Prims{ { "PhysicsRigidBodyAPI" } }, "mixed-stage-only", stageId));
        CHECK_EQ(PhysicsContext::classifyField("other-stage-only", stageId), FieldOwner::eStage);
        CHECK_FALSE(
            PhysicsContext::catalogsListForEntities(Prims{ { "PhysicsRigidBodyAPI" } }, "other-stage-only", stageId));
        CHECK(manager::details::participantEngines(stageId) == std::vector<std::string>{ engine });
        // Without a participant, the single active engine classifies names by the name it registered.
        CHECK_EQ(PhysicsContext::classifyField("mixed-stage-only"), FieldOwner::eBody);
        // A configured participant names no engine, so its stage is classified as one without a participant is.
        class Config final : public registration::EngineConfig
        {
        public:
            interfaces::Result<std::shared_ptr<registration::EngineExecution>> createExecution(const std::string&) override
            {
                return std::shared_ptr<registration::EngineExecution>(std::make_shared<Execution>());
            }
        };
        constexpr int64_t configuredStageId = 5252;
        manager::PhysicsConfig configured;
        configured.engine = "configured-stage-backend";
        configured.engineConfig = std::make_shared<Config>();
        auto configuredPhysics = manager::makePhysics(configured);
        REQUIRE_UNARY(configuredPhysics.hasValue());
        REQUIRE_UNARY(configuredPhysics.getValue()
                          ->initializeNative(isaacsim::common::ovstage::NativeInitialization{
                              isaacsim::common::ovstage::NativeStage{ &stage, configuredStageId }, 1, 2 })
                          .hasValue());
        CHECK(manager::details::participantEngines(configuredStageId).empty());
        CHECK_EQ(PhysicsContext::classifyField("mixed-stage-only", configuredStageId), FieldOwner::eBody);
        REQUIRE_UNARY(configuredPhysics.getValue()->close().hasValue());
        // Without a participant or a single active engine, every registered engine classifies names, its factories
        // without a catalog included.
        registry.registerEntity(other, "custom", noView);
        registration::deactivateSimulation(simulationId);
        CHECK_EQ(PhysicsContext::classifyField("other-uncataloged-name"), FieldOwner::eUnknown);
        registration::activateSimulation(simulationId);
        registry.unregisterEntity(other, "custom");
        REQUIRE_UNARY(physics.getValue()->close().hasValue());
        registry.unregisterEntityTypeResolver(other);
        registry.unregisterEntity(other, "rigid-body");
        registry.unregisterEntityTypeResolver(engine);
        registry.unregisterEntity(engine, "rigid-body");
        registration::unregisterSimulation(simulationId);
    }

    TEST_CASE("A malformed masked name classifies as a name without throwing")
    {
        MockEngine engine;
        auto& registry = registration::TensorRegistry::getInstance();
        registry.registerEntity(
            g_kEngine, "articulation",
            [](const auto&, const auto&) -> std::shared_ptr<registration::IEntityView> { return nullptr; },
            std::unordered_set<std::string>{ "dof-positions" });
        // `articulation:masked` is the operation `masked`, which no catalog lists, not a masked field without a name.
        CHECK_EQ(PhysicsContext::classifyField("articulation:masked"), FieldOwner::eStage);
        CHECK_EQ(PhysicsContext::classifyField("articulation:dof-positions:masked"), FieldOwner::eEngine);
        CHECK_UNARY(PhysicsContext::isMaskedField("articulation:dof-positions:masked"));
        CHECK_UNARY_FALSE(PhysicsContext::isMaskedField("articulation:masked"));
        CHECK_UNARY_FALSE(PhysicsContext::isMaskedField("custom:masked"));
        CHECK_UNARY_FALSE(PhysicsContext::isMaskedField("articulation:dof-positions"));
        registry.unregisterEntity(g_kEngine, "articulation");
    }

    TEST_CASE("Rigid-body velocity components share one engine tensor in requested row order")
    {
        MockEngine engine;
        g_state.entityTypes = { "rigid-body" };
        const interfaces::Query paths(g_kPaths);
        PhysicsContext context;
        const std::string linear = "physics:velocity", angular = "physics:angularVelocity";
        const auto vectors = array::Array(std::vector<float>{ 1, 2, 3, 4, 5, 6 });
        const std::vector<float> degrees{ 0, 90, -45, 180, -90, 45 };
        REQUIRE(context.writeBatch({ { paths, linear, vectors }, { paths, angular, array::Array(degrees) } }));
        CHECK(g_state.velocityReads == 0);
        CHECK(g_state.velocityWrites == 1);
        const auto packed = g_state.velocities;
        auto result = context.readBatch(paths, { angular, linear });
        REQUIRE(result);
        CHECK(g_state.velocityReads == 1);
        const auto denseAngular = toFloats(result.getValue()[0]);
        REQUIRE(denseAngular.size() == degrees.size());
        CHECK(toFloats(result.getValue()[1]) == toFloats(vectors));

        REQUIRE(context.write(paths, linear, array::Array(9.f)));
        CHECK(g_state.velocityReads == 2);
        CHECK(g_state.velocityWrites == 2);
        CHECK(g_state.velocities.at("/World/B")[3] == doctest::Approx(3.14159265f));
        CHECK(toFloats(result.getValue()[1]) == toFloats(vectors));

        auto table = context.readAttributes(paths, { linear, angular });
        REQUIRE(table);
        CHECK(g_state.velocityReads == 3);
        CHECK(table.getValue().columns[0].rows[0]->device().isCpu());
        CHECK(toFloats(*table.getValue().columns[0].rows[1]) == std::vector<float>{ 9, 9, 9 });
        for (size_t body = 0; body < g_kPaths.size(); ++body)
        {
            const auto& native = packed.at(g_kPaths[body]);
            REQUIRE(native.size() == 6);
            const auto& row = table.getValue().columns[1].rows.at(body);
            REQUIRE(row.has_value());
            const auto tableAngular = toFloats(*row);
            REQUIRE(tableAngular.size() == 3);
            for (size_t axis = 0; axis < 3; ++axis)
            {
                const size_t index = body * 3 + axis;
                CHECK(native[axis] == static_cast<float>(index + 1));
                CHECK(native[3 + axis] == doctest::Approx(degrees[index] * 3.141592653589793 / 180.0));
                CHECK(denseAngular[index] == doctest::Approx(degrees[index]));
                CHECK(tableAngular[axis] == doctest::Approx(degrees[index]));
            }
        }

        const auto previous = g_state.velocities;
        CHECK(getStatusCode(context.writeBatch({ { paths, linear, vectors }, { paths, linear, vectors } })) ==
              StatusCode::eWriteConflict);
        CHECK(getStatusCode(context.writeBatch(
                  { { paths, linear, vectors }, { paths, angular, array::Array(std::vector<float>(4)) } })) ==
              StatusCode::eInvalidArgument);
        CHECK(getStatusCode(context.writeBatch({ { paths, linear, vectors }, { paths, "forces", vectors } })) ==
              StatusCode::eNotSupported);
        CHECK(g_state.velocityWrites == 2);
        CHECK(g_state.velocities == previous);

        const interfaces::Query mixed({ "/World/A", "/World/Missing" });
        table = context.readAttributes(mixed, { linear });
        REQUIRE(table);
        CHECK(table.getValue().columns[0].rows[0].has_value());
        CHECK_FALSE(table.getValue().columns[0].rows[1].has_value());
        CHECK(getStatusCode(context.readBatch(mixed, { linear })) == StatusCode::eInvalidArgument);
        CHECK(getStatusCode(context.hasAttribute(mixed, linear)) == StatusCode::eNotSupported);
        CHECK(getStatusCode(context.writeBatch({ { mixed, linear, vectors } })) == StatusCode::eInvalidArgument);
        CHECK(g_state.velocityWrites == 2);

        REQUIRE(context.writeBatch({ { interfaces::Query({ "/World/B" }), "velocities", array::Array(7.f) },
                                     { interfaces::Query({ "/World/A" }), "velocities", array::Array(2.f) } }));
        CHECK(g_state.velocityWrites == 3);
        CHECK(g_state.velocities.at("/World/A") == std::vector<float>(6, 2.f));
        CHECK(g_state.velocities.at("/World/B") == std::vector<float>(6, 7.f));
    }

    TEST_CASE(
        "Provider forms prepare and commit through the bound simulation; a name-only engine serves it only while "
        "active")
    {
        MockEngine engine;
        g_state.entityTypes = { "rigid-body" };
        auto& registry = registration::TensorRegistry::getInstance();
        // An engine whose factory and resolver take the simulation, and one with name-only forms; neither is active.
        const std::string scoped = "provider-scoped-engine";
        const std::string unscoped = "provider-unscoped-engine";
        const auto scopedId = registerMockSimulation(scoped);
        const auto unscopedId = registerMockSimulation(unscoped);
        registration::deactivateSimulation(scopedId);
        registration::deactivateSimulation(unscopedId);
        std::vector<uint64_t> created;
        std::vector<uint64_t> resolved;
        registry.registerSimulationEntity(scoped, "rigid-body",
                                          [&](registration::SimulationId simulation, const std::vector<std::string>& paths,
                                              const std::optional<registration::EntityOptions>&)
                                          {
                                              created.push_back(simulation.id);
                                              return std::make_shared<MockRigidBodyView>(paths);
                                          });
        registry.registerSimulationEntityTypeResolver(
            scoped,
            [&](registration::SimulationId simulation, const std::vector<std::string>&)
            {
                resolved.push_back(simulation.id);
                return std::vector<std::string>{ "rigid-body" };
            },
            {}, {});
        registry.registerEntity(
            unscoped, "rigid-body",
            [](const std::vector<std::string>& paths, const std::optional<registration::EntityOptions>&)
            { return std::make_shared<MockRigidBodyView>(paths); });
        registry.registerEntityTypeResolver(
            unscoped, [](const std::vector<std::string>&) { return std::vector<std::string>{ "rigid-body" }; });
        const registration::SimulationId unregistered(987654321);

        // The registry's identifier forms.
        CHECK(registry.resolveEntityTypes(scopedId, g_kPaths) == std::vector<std::string>{ "rigid-body" });
        CHECK(resolved == std::vector<uint64_t>{ scopedId.id });
        CHECK_UNARY(static_cast<bool>(registry.createEntity(scopedId, "rigid-body", g_kPaths)));
        CHECK(created == std::vector<uint64_t>{ scopedId.id });
        CHECK_UNARY(static_cast<bool>(registry.createEntity(engine.simulationId, "rigid-body", g_kPaths)));
        CHECK(registry.resolveEntityTypes(engine.simulationId, g_kPaths) == std::vector<std::string>{ "rigid-body" });
        CHECK_THROWS_AS(registry.createEntity(unscopedId, "rigid-body", g_kPaths), registration::UnscopedSimulationError);
        CHECK_THROWS_AS(registry.resolveEntityTypes(unscopedId, g_kPaths), registration::UnscopedSimulationError);
        CHECK_FALSE(registry.resolveEntityTypesByPath(unscopedId, g_kPaths).has_value());
        CHECK_FALSE(registry.resolveEntityTypesByPath(scopedId, g_kPaths).has_value());
        CHECK_THROWS_AS(registry.createEntity(unregistered, "rigid-body", g_kPaths), std::out_of_range);
        CHECK_THROWS_AS(registry.createEntity(scopedId, "missing-entity", g_kPaths), std::out_of_range);
        CHECK_THROWS_AS(registry.resolveEntityTypes(unregistered, g_kPaths), std::out_of_range);
        CHECK_FALSE(registry.resolveEntityTypesByPath(unregistered, g_kPaths).has_value());

        // The context's provider forms reach the bound simulation, not the active one.
        PhysicsContext context;
        const interfaces::Query paths(g_kPaths);
        const Values vectors(array::Array(std::vector<float>{ 1, 2, 3, 4, 5, 6 }));
        const EngineProvider bound{ scoped, scopedId.id };
        created.clear();
        auto prepared = context.prepareWrite(bound, paths, "physics:velocity", vectors);
        REQUIRE_MESSAGE(prepared.hasValue(), (prepared ? std::string() : prepared.getError().message));
        // Preparing checks the write without reading or writing the engine.
        CHECK(g_state.velocityReads == 0);
        CHECK(g_state.velocityWrites == 0);
        CHECK_FALSE(created.empty());
        CHECK(std::all_of(created.begin(), created.end(), [&](uint64_t id) { return id == scopedId.id; }));
        // A failing check fails the preparation with the code of the write.
        CHECK(getStatusCode(context.prepareWrite(
                  bound, paths, "physics:velocity", Values(array::Array(std::vector<float>(9, 1.f))))) ==
              StatusCode::eInvalidArgument);
        REQUIRE(context.commitWrite(bound, paths, "physics:velocity", vectors));
        CHECK(g_state.velocityWrites == 1);
        // The angular component is kept: committing reads the engine's velocities.
        CHECK(g_state.velocityReads == 1);
        const std::vector<interfaces::AttributeWrite> batch{ { paths, "physics:velocity", vectors },
                                                             { paths, "physics:angularVelocity", vectors } };
        REQUIRE(context.prepareBatch(bound, batch));
        CHECK(g_state.velocityWrites == 1);
        REQUIRE(context.commitBatch(bound, batch));
        CHECK(g_state.velocityWrites == 2);
        const auto has = context.hasAttribute(bound, paths, "physics:velocity");
        CHECK_UNARY(has.hasValue() && has.getValue());

        // A name-only engine serves a provider only while it is active.
        const EngineProvider inactive{ unscoped, unscopedId.id };
        CHECK(getStatusCode(context.prepareWrite(inactive, paths, "physics:velocity", vectors)) ==
              StatusCode::eNotSupported);
        CHECK(getStatusCode(context.commitWrite(inactive, paths, "physics:velocity", vectors)) ==
              StatusCode::eNotSupported);
        CHECK(g_state.velocityWrites == 2);
        REQUIRE(context.commitWrite(
            EngineProvider{ g_kEngine, engine.simulationId.id }, paths, "physics:velocity", vectors));
        CHECK(g_state.velocityWrites == 3);

        registry.unregisterEntityTypeResolver(scoped);
        registry.unregisterEntityTypeResolver(unscoped);
        registry.unregisterEntity(scoped, "rigid-body");
        registry.unregisterEntity(unscoped, "rigid-body");
        registration::unregisterSimulation(scopedId);
        registration::unregisterSimulation(unscopedId);
    }

    TEST_CASE("Preparing a masked write checks its shape against the getter's without reading the engine")
    {
        MockEngine engine;
        g_state.entityTypes = { "articulation" };
        auto& registry = registration::TensorRegistry::getInstance();
        registry.registerEntity(
            g_kEngine, "articulation",
            [](const std::vector<std::string>& paths, const std::optional<registration::EntityOptions>&)
            { return std::make_shared<MockBodyView>(paths); });
        PhysicsContext context;
        const EngineProvider bound{ g_kEngine, engine.simulationId.id };
        const interfaces::Query paths(g_kPaths);
        // A value and a flag per element: the first element of each row is written.
        auto masked = array::zeros(array::Shape({ 2, 3, 2 }), array::Dtype::Float32());
        for (int64_t row = 0; row < 2; ++row)
        {
            masked.at({ row, 0 }).set(array::Array(std::vector<float>{ 9.f, 1.f }));
        }
        REQUIRE(context.prepareWrite(bound, paths, "articulation:transforms:masked", Values(masked)));
        CHECK(g_state.transformReads == 0);
        const auto wrong = context.prepareWrite(
            bound, paths, "articulation:transforms:masked", Values(array::zeros(array::Shape({ 2, 2, 2 }))));
        CHECK(getStatusCode(wrong) == StatusCode::eInvalidArgument);
        CHECK(g_state.transformReads == 0);
        // Committing merges with the engine's values, which it reads.
        REQUIRE(context.commitWrite(bound, paths, "articulation:transforms:masked", Values(masked)));
        CHECK(g_state.transformReads == 1);
        CHECK(g_state.transforms == std::vector<float>{ 9, 1, 1, 9, 1, 1 });
        registry.unregisterEntity(g_kEngine, "articulation");
    }

    TEST_CASE("A nested provider call, refused or not, leaves the outer call bound to its simulation")
    {
        MockEngine engine;
        g_state.entityTypes = { "rigid-body" };
        auto& registry = registration::TensorRegistry::getInstance();
        const std::string scoped = "nested-provider-engine";
        const auto scopedId = registerMockSimulation(scoped);
        registration::deactivateSimulation(scopedId);
        PhysicsContext context;
        const interfaces::Query paths(g_kPaths);
        const Values vectors(array::Array(std::vector<float>{ 1, 2, 3, 4, 5, 6 }));
        const EngineProvider bound{ scoped, scopedId.id };
        std::vector<uint64_t> created;
        bool nested = false;
        registry.registerSimulationEntity(scoped, "rigid-body",
                                          [&](registration::SimulationId simulation, const std::vector<std::string>& paths,
                                              const std::optional<registration::EntityOptions>&)
                                          {
                                              created.push_back(simulation.id);
                                              return std::make_shared<MockRigidBodyView>(paths);
                                          });
        registry.registerSimulationEntityTypeResolver(
            scoped,
            [&](registration::SimulationId, const std::vector<std::string>&)
            {
                // A resolver that writes through the context: the nested call is refused while the outer one runs.
                if (!std::exchange(nested, true))
                {
                    CHECK_FALSE(context.prepareWrite(bound, paths, "physics:velocity", vectors));
                }
                return std::vector<std::string>{ "rigid-body" };
            },
            {}, {});
        REQUIRE(context.prepareWrite(bound, paths, "physics:velocity", vectors));
        CHECK(nested);
        CHECK_FALSE(created.empty());
        CHECK(std::all_of(created.begin(), created.end(), [&](uint64_t id) { return id == scopedId.id; }));
        registry.unregisterEntityTypeResolver(scoped);
        registry.unregisterEntity(scoped, "rigid-body");
        registration::unregisterSimulation(scopedId);
    }

    TEST_CASE("Single and batch operations use the requested row order whatever the engine's order")
    {
        MockEngine engine;
        g_state.entityTypes = { "rigid-body" };
        // A reversal of two rows is its own inverse; a rotation of three is not, so it tells gathers from scatters.
        for (const bool rotate : { false, true })
        {
            CAPTURE(rotate);
            g_state.rotateRows = rotate;
            const std::vector<std::string> selected =
                rotate ? std::vector<std::string>{ "/World/A", "/World/B", "/World/C" } : g_kPaths;
            g_state.velocities.clear();
            std::vector<float> requested;
            std::vector<float> linear;
            for (size_t index = 0; index < selected.size(); ++index)
            {
                const auto value = static_cast<float>(index + 1);
                g_state.velocities[selected[index]] = std::vector<float>(6, value);
                requested.insert(requested.end(), 6, value);
                linear.insert(linear.end(), 3, value);
            }
            PhysicsContext context;
            const interfaces::Query paths(selected);
            const auto numeric = [&](const std::string& attribute)
            {
                auto values = context.read(paths, attribute);
                REQUIRE(values);
                return toFloats(std::get<array::Array>(values.getValue().getStorage()));
            };

            auto resolved = context.read(paths, "prim-paths");
            REQUIRE(resolved);
            CHECK(std::get<Values::StringList>(resolved.getValue().getStorage()) == selected);
            CHECK(numeric("velocities") == requested);
            auto batch = context.readBatch(paths, { "velocities" });
            REQUIRE(batch);
            CHECK(toFloats(batch.getValue()[0]) == requested);
            CHECK(numeric("physics:velocity") == linear);
            // A getter with one leading row per entity is reordered whatever its other dimensions.
            std::vector<float> links;
            for (size_t index = 0; index < selected.size(); ++index)
            {
                links.insert(links.end(), 2, static_cast<float>(index + 1));
            }
            CHECK(numeric("links") == links);
            // A setter without a fixed row shape takes values whose rows cannot be matched to entities.
            CHECK(getStatusCode(context.write(paths, "links", array::Array(1.f))) == StatusCode::eNotSupported);
            // Values that do not fit a fixed row shape are invalid, as in the engine's order.
            CHECK(getStatusCode(context.write(paths, "velocities", array::Array(std::vector<float>(4, 1.f)))) ==
                  StatusCode::eInvalidArgument);

            const auto count = static_cast<int64_t>(selected.size());
            const auto rows = [count](float scale)
            {
                std::vector<float> data;
                for (int64_t row = 0; row < count; ++row)
                {
                    data.insert(data.end(), 6, scale * static_cast<float>(row + 1));
                }
                return array::Array(data).reshape(array::Shape({ count, int64_t{ 6 } }));
            };
            const auto stored = [&](float scale)
            {
                for (size_t index = 0; index < selected.size(); ++index)
                {
                    CAPTURE(selected[index]);
                    CHECK(g_state.velocities.at(selected[index]) ==
                          std::vector<float>(6, scale * static_cast<float>(index + 1)));
                }
            };
            REQUIRE(context.write(paths, "velocities", rows(10.f)));
            stored(10.f);
            REQUIRE(context.writeBatch({ { paths, "velocities", rows(20.f) } }));
            stored(20.f);
            // A broadcast has no rows to reorder.
            REQUIRE(context.write(paths, "velocities", array::Array(5.f)));
            CHECK(g_state.velocities.at(selected.back()) == std::vector<float>(6, 5.f));

            // A multi-buffer operation's buffers need not have one row per entity, so their rows cannot be reordered.
            const Values::ArrayList impulses{ array::Array(std::vector<float>(selected.size(), 1.f)),
                                              array::Array(std::vector<float>(selected.size() + 2, 2.f)) };
            CHECK(getStatusCode(context.read(paths, "impulses")) == StatusCode::eNotSupported);
            CHECK(getStatusCode(context.write(paths, "impulses", impulses)) == StatusCode::eNotSupported);
            CHECK(getStatusCode(context.writeBatch({ { paths, "impulses", impulses } })) == StatusCode::eNotSupported);

            const auto writes = g_state.velocityWrites;
            REQUIRE(context.writeBatch({}));
            CHECK(g_state.velocityWrites == writes);
        }
    }

    TEST_CASE("A view that cannot identify its rows serves calls whose values it cannot misplace")
    {
        MockEngine engine;
        // Rigid bodies, so the view serves the velocity components too.
        registration::TensorRegistry::getInstance().registerEntity(
            g_kEngine, "rigid-body",
            [](const std::vector<std::string>& paths, const std::optional<registration::EntityOptions>&)
            { return std::make_shared<MockDeferredView>(paths); });
        g_state.entityTypes = { "rigid-body" };
        // The halves of /World/A differ from each other and from /World/B's, so neither a batch that swaps the
        // components nor a write that moves a kept half to the other prim goes unnoticed.
        g_state.velocities = { { "/World/A", std::vector<float>{ 1, 1, 1, 3, 3, 3 } },
                               { "/World/B", std::vector<float>(6, 2.f) } };
        PhysicsContext context;
        const interfaces::Query paths(g_kPaths);
        const interfaces::Query one(std::vector<std::string>{ "/World/A" });
        const auto rows =
            array::Array(std::vector<float>{ 1, 2, 3, 4 }).reshape(array::Shape({ int64_t{ 2 }, int64_t{ 2 } }));
        const auto vectors =
            array::Array(std::vector<float>{ 7, 7, 7, 8, 8, 8 }).reshape(array::Shape({ int64_t{ 2 }, int64_t{ 3 } }));
        const auto unordered = [](const auto& result)
        { return getStatusCode(result) == StatusCode::eNotSupported && isPhysicsOwned(result.getError()); };

        // Distinct values for several prims could land on the wrong ones, so the calls fail.
        CHECK(unordered(context.write(paths, "positions", rows)));
        CHECK(unordered(context.read(paths, "positions")));
        CHECK(unordered(context.write(paths, "physics:velocity", vectors)));
        CHECK(unordered(context.read(paths, "physics:velocity")));
        CHECK(g_state.deferredWrites.empty());

        // One prim, or one row for every prim, cannot be misplaced. A 0 extent is unknown, so values reach the setter
        // as given.
        REQUIRE(context.write(paths, "positions", array::Array(5.f)));
        REQUIRE(g_state.deferredWrites.size() == 1);
        CHECK(g_state.deferredWrites.back().ndim() == 0);
        REQUIRE(context.write(one, "positions", array::Array(std::vector<float>{ 1, 2 })));
        CHECK(g_state.deferredWrites.size() == 2);
        auto single = context.read(one, "positions");
        REQUIRE(single);
        CHECK(toFloats(std::get<array::Array>(single.getValue().getStorage())) == std::vector<float>{ 0, 0 });
        auto batch = context.readBatch(one, { "positions" });
        REQUIRE(batch);
        CHECK(toFloats(batch.getValue()[0]) == std::vector<float>{ 0, 0 });
        auto velocities = context.readBatch(one, { "physics:velocity", "physics:angularVelocity" });
        REQUIRE(velocities);
        REQUIRE(velocities.getValue().size() == 2);
        CHECK(toFloats(velocities.getValue()[0]) == std::vector<float>{ 1, 1, 1 });
        const auto linear = context.read(one, "physics:velocity");
        const auto angular = context.read(one, "physics:angularVelocity");
        REQUIRE(linear);
        REQUIRE(angular);
        CHECK(toFloats(velocities.getValue()[0]) == toFloats(linear.getValue()));
        CHECK(toFloats(velocities.getValue()[1]) == toFloats(angular.getValue()));
        CHECK(toFloats(velocities.getValue()[1]) != toFloats(velocities.getValue()[0]));
        CHECK(unordered(context.readAttributes(one, { "positions" })));
        REQUIRE(context.write(paths, "physics:velocity", array::Array(std::vector<float>{ 3, 4, 5 })));
        CHECK(g_state.velocities.at("/World/A") == std::vector<float>{ 3, 4, 5, 3, 3, 3 });
        CHECK(g_state.velocities.at("/World/B") == std::vector<float>{ 3, 4, 5, 2, 2, 2 });
        auto velocity = context.read(one, "physics:velocity");
        REQUIRE(velocity);
        CHECK(toFloats(std::get<array::Array>(velocity.getValue().getStorage())) == std::vector<float>{ 3, 4, 5 });
        auto owned = context.hasAttribute(paths, "positions");
        REQUIRE(owned);
        CHECK(owned.getValue());

        // Batch calls promise the order of the paths, which the view cannot give.
        CHECK(unordered(context.writeBatch({ { paths, "positions", rows } })));
        CHECK(unordered(context.readBatch(paths, { "positions" })));
        CHECK(g_state.deferredWrites.size() == 2);

        // The mock now identifies its rows. A failed match is not cached, so the same view is matched.
        g_state.deferredFilled = true;
        auto dense = context.readBatch(paths, { "positions" });
        REQUIRE(dense);
        CHECK(toFloats(dense.getValue()[0]) == std::vector<float>{ 1, 1, 0, 0 });
        CHECK(toFloats(readArray(context, "positions")) == std::vector<float>{ 1, 1, 0, 0 });
        REQUIRE(context.write(paths, "physics:velocity", vectors));
        CHECK(g_state.velocities.at("/World/A") == std::vector<float>{ 7, 7, 7, 3, 3, 3 });
        CHECK(g_state.velocities.at("/World/B") == std::vector<float>{ 8, 8, 8, 2, 2, 2 });
        CHECK(toFloats(readArray(context, "physics:velocity")) == std::vector<float>{ 7, 7, 7, 8, 8, 8 });
        // A setter without a known row shape cannot take reordered rows.
        CHECK(unordered(context.write(paths, "positions", rows)));
    }

    TEST_CASE("Rows belong to the requested prim or its nearest requested ancestor")
    {
        MockEngine engine;
        g_state.entityTypes = { "resolved" };
        g_state.rowValues = { { "/W/A/root", 1.f }, { "/W/B/root", 2.f }, { "/W/A/B/root", 3.f }, { "/X/root", 4.f } };
        const auto values = [](PhysicsContext& context, std::vector<std::string> paths)
        {
            auto read = context.read(interfaces::Query(std::move(paths)), "values");
            REQUIRE(read);
            return toFloats(std::get<array::Array>(read.getValue().getStorage()));
        };

        SUBCASE("An ancestor selection in another order")
        {
            // The engine sorts the roots below the selected prims.
            g_state.resolve = [](const std::vector<std::string>& paths)
            {
                std::vector<std::string> rows;
                for (const auto& path : paths)
                {
                    rows.push_back(path + "/root");
                }
                std::sort(rows.begin(), rows.end());
                return rows;
            };
            PhysicsContext context;
            const std::vector<std::string> paths{ "/W/B", "/W/A" };
            CHECK(values(context, paths) == std::vector<float>{ 2, 1 });
            auto resolved = context.read(interfaces::Query(paths), "prim-paths");
            REQUIRE(resolved);
            CHECK(std::get<Values::StringList>(resolved.getValue().getStorage()) ==
                  Values::StringList{ "/W/B/root", "/W/A/root" });
            auto dense = context.readBatch(interfaces::Query(paths), { "values" });
            REQUIRE(dense);
            CHECK(toFloats(dense.getValue()[0]) == std::vector<float>{ 2, 1 });
            REQUIRE(context.write(interfaces::Query(paths), "values",
                                  array::Array(std::vector<float>{ 20, 10 }).reshape(array::Shape({ 2, 1 }))));
            CHECK(g_state.rowValues.at("/W/A/root") == 10.f);
            CHECK(g_state.rowValues.at("/W/B/root") == 20.f);
        }

        SUBCASE("Nested requested paths take their nearest rows")
        {
            g_state.resolve = [](const std::vector<std::string>&) {
                return std::vector<std::string>{ "/W/A/B/root", "/W/A/root" };
            };
            PhysicsContext context;
            CHECK(values(context, { "/W/A", "/W/A/B" }) == std::vector<float>{ 1, 3 });
        }

        SUBCASE("A row outside the selection, or a second row for one prim, cannot be matched")
        {
            const interfaces::Query one(std::vector<std::string>{ "/W/A" });
            const auto unmatched = [&](std::vector<std::string> rows)
            {
                g_state.resolve = [rows](const std::vector<std::string>&) { return rows; };
                PhysicsContext context;
                auto read = context.read(one, "values");
                CHECK(getStatusCode(read) == StatusCode::eNotSupported);
                CHECK(isPhysicsOwned(read.getError()));
            };
            unmatched({ "/W/A/root", "/X/root" });
            unmatched({ "/W/A/root", "/W/A/B/root" });

            // A requested path without a row is reported first, owned since physics serves another one.
            g_state.resolve = [](const std::vector<std::string>&) {
                return std::vector<std::string>{ "/W/A/root", "/X/root" };
            };
            PhysicsContext context;
            auto absent = context.read(interfaces::Query(std::vector<std::string>{ "/W/A", "/W/B" }), "values");
            REQUIRE_FALSE(absent);
            CHECK(interfaces::details::isAbsent(absent.getError()));
            CHECK(isPhysicsOwned(absent.getError()));
        }

        SUBCASE("A path listed more than once repeats the row of its first listing")
        {
            // The engine lists each prim once, in its own order.
            g_state.resolve = [](const std::vector<std::string>&) {
                return std::vector<std::string>{ "/W/B/root", "/W/A/root" };
            };
            PhysicsContext context;
            const interfaces::Query repeated(std::vector<std::string>{ "/W/A", "/W/B", "/W/A" });
            CHECK(values(context, { "/W/A", "/W/B", "/W/A" }) == std::vector<float>{ 1, 2, 1 });
            auto resolved = context.read(repeated, "prim-paths");
            REQUIRE(resolved);
            CHECK(std::get<Values::StringList>(resolved.getValue().getStorage()) ==
                  Values::StringList{ "/W/A/root", "/W/B/root", "/W/A/root" });
            auto shape = context.read(repeated, "values:shape");
            REQUIRE(shape);
            CHECK(std::get<array::Array>(shape.getValue().getStorage()).shape().shape() == std::vector<int64_t>{ 3, 1 });
            CHECK(getStatusCode(context.write(repeated, "values", array::Array(1.f))) == StatusCode::eWriteConflict);
            CHECK(getStatusCode(context.readBatch(repeated, { "values" })) == StatusCode::eInvalidArgument);

            // An engine with a row for each listing still cannot give a repeated path a row of its own.
            g_state.resolve = [](const std::vector<std::string>& paths) { return paths; };
            PhysicsContext verbatim;
            CHECK(getStatusCode(verbatim.read(interfaces::Query(std::vector<std::string>{ "/W/A", "/W/B", "/W/A" }),
                                              "values")) == StatusCode::eNotSupported);

            // Several rows for one prim cannot be matched, whether or not its path is repeated.
            g_state.resolve = [](const std::vector<std::string>&) {
                return std::vector<std::string>{ "/W/A/root", "/W/A/B/root" };
            };
            PhysicsContext several;
            CHECK(getStatusCode(several.read(interfaces::Query(std::vector<std::string>{ "/W/A", "/W/A" }), "values")) ==
                  StatusCode::eNotSupported);
        }
    }

    TEST_CASE("Repeated paths repeat rows of metadata, shapes and velocities")
    {
        MockEngine engine;
        g_state.entityTypes = { "rigid-body" };
        PhysicsContext context;
        // The mock lists each body once, from the end of the selection: /World/A, /World/C, /World/B.
        const interfaces::Query repeated(std::vector<std::string>{ "/World/A", "/World/B", "/World/C", "/World/A" });
        g_state.velocities = { { "/World/A", std::vector<float>(6, 1.f) },
                               { "/World/B", std::vector<float>(6, 2.f) },
                               { "/World/C", std::vector<float>(6, 3.f) } };
        auto linear = context.read(repeated, "physics:velocity");
        REQUIRE(linear);
        CHECK(toFloats(std::get<array::Array>(linear.getValue().getStorage())) ==
              std::vector<float>{ 1, 1, 1, 2, 2, 2, 3, 3, 3, 1, 1, 1 });
        auto shape = context.read(repeated, "velocities:shape");
        REQUIRE(shape);
        CHECK(std::get<array::Array>(shape.getValue().getStorage()).shape().shape() == std::vector<int64_t>{ 4, 1 });

        g_state.entityTypes = { "resolved" };
        g_state.resolve = [](const std::vector<std::string>&) { return std::vector<std::string>{ "/W/A/root" }; };
        PhysicsContext resolved;
        const interfaces::Query twice(std::vector<std::string>{ "/W/A", "/W/A" });
        auto label = resolved.read(twice, "label");
        REQUIRE(label);
        CHECK(std::get<Values::StringList>(label.getValue().getStorage()) == Values::StringList{ "resolved", "resolved" });
        auto links = resolved.read(twice, "links");
        REQUIRE(links);
        CHECK(std::get<array::Array>(links.getValue().getStorage()).shape().shape() == std::vector<int64_t>{ 2, 1 });
    }

    TEST_CASE("Failures before a view serves the name are not owned by physics, with an engine active")
    {
        MockEngine engine;
        const interfaces::Query paths(g_kPaths);
        // A factory that creates no view.
        g_state.entityTypes = { "empty" };
        PhysicsContext empty;
        for (const auto& failure : { empty.readBatch(paths, { "transforms" }).getError(),
                                     empty.readAttributes(paths, { "transforms" }).getError() })
        {
            CHECK(failure.code == StatusCode::eInternalError);
            CHECK_FALSE(isPhysicsOwned(failure));
        }
        // A resolver that fails.
        registration::TensorRegistry::getInstance().registerEntityTypeResolver(
            g_kEngine,
            [](const std::vector<std::string>&) -> std::vector<std::string>
            { throw std::runtime_error("resolver failure"); });
        PhysicsContext unresolved;
        for (const auto& failure : { unresolved.readBatch(paths, { "transforms" }).getError(),
                                     unresolved.readAttributes(paths, { "transforms" }).getError() })
        {
            CHECK(failure.code == StatusCode::eInternalError);
            CHECK_FALSE(isPhysicsOwned(failure));
        }
    }

    TEST_CASE("Failures of a name that a view serves are owned by physics")
    {
        MockEngine engine;
        PhysicsContext context;
        const interfaces::Query paths(g_kPaths);
        const auto rows =
            array::Array(std::vector<float>{ 1, 2, 3, 4, 5, 6 }).reshape(array::Shape({ int64_t{ 2 }, int64_t{ 3 } }));
        const auto isOwned = [](const auto& result)
        {
            REQUIRE_FALSE(result);
            return isPhysicsOwned(result.getError());
        };
        // Read-only, write-only, unsupported, failing, wrongly typed and misfit values.
        CHECK(isOwned(context.write(paths, "accelerations", rows)));
        CHECK(isOwned(context.read(paths, "forces")));
        CHECK(isOwned(context.read(paths, "unsupported")));
        CHECK(isOwned(context.read(paths, "failing")));
        CHECK(isOwned(context.read(paths, "indexing")));
        CHECK(getStatusCode(context.read(paths, "indexing")) == StatusCode::eInternalError);
        // An engine index out of range is an engine failure for reads. For writes, a view cannot tell it from values
        // with the other number of buffers, which the single and batch writes report alike.
        CHECK(isOwned(context.write(paths, "indexing", rows)));
        CHECK(getStatusCode(context.write(paths, "indexing", rows)) == StatusCode::eInvalidArgument);
        auto batchIndexing = context.writeBatch({ { paths, "indexing", rows } });
        CHECK(isOwned(batchIndexing));
        CHECK(getStatusCode(batchIndexing) == StatusCode::eInvalidArgument);
        // The engine's message survives, whether the getter has one buffer or several.
        for (const auto& [name, message] :
             { std::pair{ "indexing", "engine index" }, std::pair{ "indexing-pair", "engine pair index" } })
        {
            CAPTURE(name);
            auto read = context.read(paths, name);
            REQUIRE_FALSE(read);
            CHECK(read.getError().code == StatusCode::eInternalError);
            CHECK(isPhysicsOwned(read.getError()));
            CHECK(read.getError().message.find(message) != std::string::npos);
        }
        CHECK(isOwned(context.readBatch(paths, { "indexing" })));
        CHECK(isOwned(context.readAttributes(paths, { "indexing" })));
        CHECK(isOwned(context.write(paths, "transforms", Values::StringList{ "a", "b" })));
        CHECK(isOwned(context.write(paths, "transforms", array::Array(std::vector<float>(4, 1.f)))));
        CHECK(isOwned(context.write(paths, "pair", rows)));
        // A missing name or prim is left to another provider.
        CHECK_FALSE(isOwned(context.write(paths, "missing", rows)));
        CHECK_FALSE(isOwned(context.read(paths, "missing")));

        // Another context, since this one cached the entity types of the paths.
        g_state.entityTypes = { "rigid-body" };
        PhysicsContext bodies;
        CHECK(isOwned(bodies.writeBatch({ { paths, "link-velocities", rows } })));
        CHECK_FALSE(isOwned(bodies.writeBatch({ { interfaces::Query({ "/World/Missing" }), "masses", rows } })));
    }

    TEST_CASE("Refusals of a read's form carry the read-form detail, and failures of the engine's data do not")
    {
        MockEngine engine;
        PhysicsContext context;
        const interfaces::Query paths(g_kPaths);
        const auto refusesForm = [](const auto& result)
        {
            REQUIRE_FALSE(result);
            CHECK(result.getError().code == StatusCode::eNotSupported);
            return refusesReadForm(result.getError());
        };
        // Text, several arrays per prim and text metadata in a table, and a write-only masked field in any read.
        CHECK(refusesForm(context.readAttributes(paths, { "physics-entity-types" })));
        CHECK(refusesForm(context.readAttributes(paths, { "prim-paths" })));
        CHECK(refusesForm(context.readAttributes(paths, { "pair" })));
        CHECK(refusesForm(context.readAttributes(paths, { "transforms", "label" })));
        CHECK(refusesForm(context.readAttributes(paths, { "articulation:pair:masked" })));
        CHECK(refusesForm(context.readBatch(paths, { "transforms", "articulation:pair:masked" })));
        // The engine's data that it claims and does not serve is not a refusal of the form.
        CHECK_FALSE(refusesForm(context.readAttributes(paths, { "unsupported" })));
        CHECK_FALSE(refusesForm(context.readBatch(paths, { "unsupported" })));
    }

    TEST_CASE("Table reads carry the engine's data timestamp")
    {
        MockEngine engine;
        auto& physicsManager = manager::PhysicsManager::getInstance();
        // Restores the manager's default state for later tests even if a check fails. It does not report its time step,
        // so the default one is restored.
        struct ManagerReset
        {
            manager::PhysicsManager& physicsManager;
            ~ManagerReset()
            {
                if (physicsManager.isInitialized())
                {
                    physicsManager.invalidate();
                }
                physicsManager.setup(1.f / 60.f);
            }
        } reset{ physicsManager };
        physicsManager.setup(0.5f);
        REQUIRE_UNARY(physicsManager.initialize(nullptr, 0));
        CHECK(physicsManager.step(3) == 3);
        PhysicsContext context;
        auto table = context.readAttributes(interfaces::Query(g_kPaths), { "transforms" });
        REQUIRE(table);
        CHECK(table.getValue().time == 1'500'000'000);
    }

    TEST_CASE("Cached request rows follow the views of the current simulation")
    {
        MockEngine engine;
        g_state.entityTypes = { "rigid-body" };
        const std::vector<std::string> selected{ "/World/A", "/World/B", "/World/C" };
        g_state.velocities.clear();
        for (size_t index = 0; index < selected.size(); ++index)
        {
            g_state.velocities[selected[index]] = std::vector<float>(6, static_cast<float>(index + 1));
        }
        const std::vector<float> requested{ 1, 1, 1, 1, 1, 1, 2, 2, 2, 2, 2, 2, 3, 3, 3, 3, 3, 3 };
        PhysicsContext context;
        const auto read = [&]
        {
            auto values = context.read(selected, "velocities");
            REQUIRE(values);
            return toFloats(std::get<array::Array>(values.getValue().getStorage()));
        };
        auto& physicsManager = manager::PhysicsManager::getInstance();

        g_state.rotateRows = true;
        CHECK(read() == requested);
        // A new simulation builds new views, which may order their rows differently.
        REQUIRE(physicsManager.initialize(nullptr, 0));
        g_state.rotateRows = false;
        CHECK(read() == requested);
        REQUIRE(physicsManager.invalidate());
        g_state.rotateRows = true;
        CHECK(read() == requested);

        // A view created across a transition is used once, and the next view may reuse its address.
        g_state.onCreate = [&physicsManager] { REQUIRE_UNARY(physicsManager.initialize(nullptr, 0)); };
        g_state.rotateRows = false;
        CHECK(read() == requested);
        g_state.rotateRows = true;
        CHECK(read() == requested);
        CHECK(read() == requested);
    }

    TEST_CASE("A prepared read returns what readBatch returns, and follows the views of the current simulation")
    {
        MockEngine engine;
        g_state.entityTypes = { "rigid-body" };
        const std::vector<std::string> selected{ "/World/C", "/World/A", "/World/B" };
        const auto setVelocities = [](float base)
        {
            g_state.velocities.clear();
            for (const char* path : { "/World/A", "/World/B", "/World/C" })
            {
                auto& row = g_state.velocities[path];
                for (int axis = 0; axis < 6; ++axis)
                {
                    row.push_back(base++);
                }
            }
        };
        const std::string linear = "physics:velocity", angular = "physics:angularVelocity";
        auto& physicsManager = manager::PhysicsManager::getInstance();
        std::shared_ptr<const PhysicsContext> context = makePhysicsContext();
        // Velocities and a dynamic-width tensor take the plan; prim paths, which are not a tensor, have none.
        for (const auto& [paths, attributes] :
             { std::make_pair(selected, std::vector<std::string>{ angular, "links", linear }),
               std::make_pair(std::vector<std::string>{ "/World/B" }, std::vector<std::string>{ linear, angular }),
               std::make_pair(selected, std::vector<std::string>{ linear, "prim-paths" }) })
        {
            CAPTURE(attributes.back());
            details::PreparedRead prepared(context, paths, attributes);
            bool createdView = false;
            const auto check = [&, &paths = paths, &attributes = attributes]
            {
                g_state.onCreate = [&createdView] { createdView = true; };
                const auto read = prepared.read();
                g_state.onCreate = nullptr;
                REQUIRE(read);
                const auto batch = context->readBatch(interfaces::Query(paths), attributes);
                REQUIRE(batch);
                REQUIRE(read.getValue().size() == attributes.size());
                for (size_t index = 0; index < attributes.size(); ++index)
                {
                    CAPTURE(attributes[index]);
                    const auto& expected = batch.getValue()[index].getStorage();
                    const auto& actual = read.getValue()[index].getStorage();
                    REQUIRE(expected.index() == actual.index());
                    if (const auto* tensor = std::get_if<array::Array>(&expected))
                    {
                        CHECK(std::get<array::Array>(actual).shape().shape() == tensor->shape().shape());
                        CHECK(toFloats(std::get<array::Array>(actual)) == toFloats(*tensor));
                    }
                    else
                    {
                        CHECK(std::get<Values::StringList>(actual) == std::get<Values::StringList>(expected));
                    }
                }
            };
            g_state.rotateRows = true;
            setVelocities(1.f);
            check();
            // Later reads see the engine's current values.
            setVelocities(100.f);
            check();
            createdView = false;
            check();
            CHECK_FALSE(createdView);
            // A new simulation builds new views, which may order their rows differently.
            REQUIRE(physicsManager.initialize(nullptr, 0));
            g_state.rotateRows = false;
            check();
            CHECK(createdView);
            REQUIRE(physicsManager.invalidate());
            g_state.rotateRows = true;
            setVelocities(200.f);
            check();
        }
    }

    TEST_CASE("A prepared read agrees with readBatch across views, failures of a kept plan, and selections without one")
    {
        MockEngine engine;
        // "transforms" comes from the body view, velocities and "links" from the rigid-body view.
        g_state.entityTypes = { "body", "rigid-body" };
        const std::vector<std::string> selected{ "/World/C", "/World/A", "/World/B" };
        g_state.rotateRows = true;
        g_state.velocities.clear();
        for (size_t index = 0; index < selected.size(); ++index)
        {
            g_state.velocities[selected[index]] = std::vector<float>(6, static_cast<float>(index + 1));
        }
        std::shared_ptr<const PhysicsContext> context = makePhysicsContext();
        const auto same = [&](details::PreparedRead& prepared, const std::vector<std::string>& attributes)
        {
            const auto read = prepared.read();
            const auto batch = context->readBatch(interfaces::Query(selected), attributes);
            REQUIRE(read.hasValue() == batch.hasValue());
            if (!batch)
            {
                CHECK(read.getError().code == batch.getError().code);
                return false;
            }
            for (size_t index = 0; index < attributes.size(); ++index)
            {
                CAPTURE(attributes[index]);
                CHECK(toFloats(read.getValue()[index]) == toFloats(batch.getValue()[index]));
            }
            return true;
        };
        const std::vector<std::string> mixed{ "transforms", "physics:velocity", "links" };
        details::PreparedRead prepared(context, selected, mixed);
        CHECK(same(prepared, mixed));
        CHECK(same(prepared, mixed));
        // A kept plan whose engine read fails falls back to readBatch, which fails as well, and recovers with it.
        const auto removed = g_state.velocities.at("/World/C");
        g_state.velocities.erase("/World/C");
        CHECK_FALSE(same(prepared, mixed));
        g_state.velocities["/World/C"] = removed;
        CHECK(same(prepared, mixed));
        // Buffers that are not one row per entity cannot be reordered, with or without a plan.
        const std::vector<std::string> unordered{ "impulses" };
        details::PreparedRead without(context, selected, unordered);
        CHECK_FALSE(same(without, unordered));
        CHECK_FALSE(same(without, unordered));
    }

    TEST_CASE("A padded group tensor preserves each individual entity shape in table reads")
    {
        MockEngine engine;
        g_state.entityTypes = { "rigid-body" };
        PhysicsContext context;
        const interfaces::Query selection(g_kPaths);
        const auto table = context.readAttributes(selection, { "link-velocities" });
        REQUIRE(table);
        const auto& rows = table.getValue().columns[0].rows;
        REQUIRE(rows.size() == 2);
        REQUIRE(rows[0]);
        REQUIRE(rows[1]);
        CHECK(rows[0]->shape().shape() == std::vector<int64_t>{ 1, 6 });
        CHECK(rows[1]->shape().shape() == std::vector<int64_t>{ 3, 6 });

        // A batch read returns what read() returns, the group tensor and its shape, not the table's own rows.
        for (const char* attribute : { "link-velocities", "link-velocities:shape" })
        {
            CAPTURE(attribute);
            const auto single = context.read(selection, attribute);
            const auto batch = context.readBatch(selection, { attribute });
            REQUIRE(single);
            REQUIRE(batch);
            const auto& expected = std::get<array::Array>(single.getValue().getStorage());
            const auto& actual = std::get<array::Array>(batch.getValue()[0].getStorage());
            CHECK(actual.shape() == expected.shape());
            CHECK(actual.toDtype(array::Dtype::Float64()).flatten().get<std::vector<double>>() ==
                  expected.toDtype(array::Dtype::Float64()).flatten().get<std::vector<double>>());
        }
    }

    TEST_CASE("Combining disjoint writes cannot change the selected entity type")
    {
        MockEngine engine;
        registration::TensorRegistry::getInstance().registerEntityTypeResolver(
            g_kEngine,
            [](const std::vector<std::string>& paths)
            {
                return paths == std::vector<std::string>{ "/World/A" } ?
                           std::vector<std::string>{ "other", "rigid-body" } :
                           std::vector<std::string>{ "rigid-body" };
            });
        PhysicsContext context;
        // The second write finds each group's view in the cache, with the entity type that served it.
        for (int attempt = 0; attempt < 2; ++attempt)
        {
            CAPTURE(attempt);
            CHECK(getStatusCode(context.writeBatch({ { interfaces::Query({ "/World/A" }), "masses", array::Array(1.f) },
                                                     { interfaces::Query({ "/World/B" }), "masses",
                                                       array::Array(2.f) } })) == StatusCode::eNotSupported);
            CHECK(g_state.massWrites == 0);
        }
    }

    TEST_CASE("Canonical scalar failures retain physics ownership for a partially served selection")
    {
        MockEngine engine;
        registration::TensorRegistry::getInstance().registerEntityTypeResolver(
            g_kEngine,
            [](const std::vector<std::string>& paths)
            {
                return paths == std::vector<std::string>{ "/World/A" } ? std::vector<std::string>{ "rigid-body" } :
                                                                         std::vector<std::string>{};
            });
        PhysicsContext context;
        const interfaces::Query mixed({ "/World/A", "/World/Missing" });
        const auto read = context.read(mixed, "physics:velocity");
        REQUIRE_FALSE(read);
        CHECK(isPhysicsOwned(read.getError()));
        const auto write = context.write(mixed, "physics:angularVelocity", array::Array(1.f));
        REQUIRE_FALSE(write);
        CHECK(isPhysicsOwned(write.getError()));
        const auto missing = context.read({ "/World/Missing", "/World/AlsoMissing" }, "physics:velocity");
        REQUIRE_FALSE(missing);
        CHECK_FALSE(isPhysicsOwned(missing.getError()));
        CHECK(g_state.velocityWrites == 0);
    }

    TEST_CASE("A stage-only attribute selection classifies its prims in one bulk lookup")
    {
        MockEngine engine;
        int wholeCalls = 0;
        int perPathCalls = 0;
        auto& registry = registration::TensorRegistry::getInstance();
        registry.registerEntityTypeResolver(
            g_kEngine,
            [&](const std::vector<std::string>&)
            {
                ++wholeCalls;
                return std::vector<std::string>{ "rigid-body" };
            },
            [&](const std::vector<std::string>& paths)
            {
                ++perPathCalls;
                return std::vector<std::vector<std::string>>(paths.size(), { "rigid-body" });
            });
        // Another type without a catalog keeps every name possible for the engine, so only the rigid-body catalog
        // can rule a name out, for the selection and for each prim.
        int rigidBodyViews = 0;
        registry.registerEntity(
            g_kEngine, "rigid-body",
            [&](const auto& paths, const auto&)
            {
                ++rigidBodyViews;
                return std::make_shared<MockRigidBodyView>(paths);
            },
            std::unordered_set<std::string>{ "velocities", "masses" });
        PhysicsContext context;
        const interfaces::Query selection(g_kPaths);
        for (const auto* name : { "xformOp:scale", "color" })
        {
            auto owned = context.hasAttribute(selection, name);
            REQUIRE(owned);
            CHECK_FALSE(owned.getValue());
        }
        CHECK(wholeCalls == 1);
        CHECK(perPathCalls == 1);
        CHECK(rigidBodyViews == 0);

        // Per-prim reads of a table skip the ruled-out type too.
        auto table = context.readAttributes(selection, { "color" });
        REQUIRE(table);
        CHECK_FALSE(table.getValue().columns[0].rows[0].has_value());
        CHECK_FALSE(table.getValue().columns[0].rows[1].has_value());
        CHECK(rigidBodyViews == 0);

        auto owned = context.hasAttribute(selection, "physics:velocity");
        REQUIRE(owned);
        CHECK(owned.getValue());
        CHECK(rigidBodyViews == 1);
    }

    TEST_CASE("A factory catalog answers for stage-only names without constructing tensor views")
    {
        MockEngine engine;
        auto& registry = registration::TensorRegistry::getInstance();
        for (const auto& entity : registry.listEntities(g_kEngine))
        {
            registry.unregisterEntity(g_kEngine, entity);
        }
        int factories = 0;
        registry.registerEntity(
            g_kEngine, "rigid-body",
            [&](const auto& paths, const auto&)
            {
                ++factories;
                return std::make_shared<MockRigidBodyView>(paths);
            },
            std::unordered_set<std::string>{ "velocities", "masses" });
        PhysicsContext context;
        std::vector<std::string> paths;
        for (int i = 0; i < 40; ++i)
        {
            paths.emplace_back("/Body" + std::to_string(i));
        }
        for (const auto* name : { "color", "xformOp:scale" })
        {
            const auto owned = context.hasAttribute(interfaces::Query(paths), name);
            REQUIRE(owned);
            CHECK_FALSE(owned.getValue());
        }
        CHECK(factories == 0);
    }

    TEST_CASE("IContext is the first base class, as the Python binding requires")
    {
        // Python binds the context with IContext as its base and converts to it without a pointer adjustment.
        const auto context = makePhysicsContext();
        const void* object = context.get();
        CHECK_UNARY(static_cast<const void*>(static_cast<interfaces::IContext*>(context.get())) == object);
    }

    TEST_CASE("Entity views are created on first access")
    {
        MockEngine engine;
        auto context = makePhysicsContext();

        SUBCASE("One view per entity type and exact path list")
        {
            CHECK_EQ(g_state.createdViews, 0);
            REQUIRE_UNARY(context->read(g_kPaths, "transforms").hasValue());
            REQUIRE_UNARY(context->write(g_kPaths, "forces", readArray(*context, "transforms")).hasValue());
            CHECK_EQ(g_state.createdViews, 1);
            // A different order or subset is another selection
            REQUIRE_UNARY(context->read(std::vector<std::string>{ "/World/B", "/World/A" }, "transforms").hasValue());
            auto single = context->read("/World/A", "transforms");
            REQUIRE_UNARY(single.hasValue());
            CHECK_EQ(
                std::get<array::Array>(single.getValue().getStorage()).shape().shape(), std::vector<int64_t>{ 1, 3 });
            CHECK_EQ(g_state.createdViews, 3);
            // Another context has its own cache
            REQUIRE_UNARY(makePhysicsContext()->read(g_kPaths, "transforms").hasValue());
            CHECK_EQ(g_state.createdViews, 4);
        }

        SUBCASE("Failures")
        {
            CHECK_EQ(
                getStatusCode(context->read(std::vector<std::string>{}, "transforms")), StatusCode::eInvalidArgument);
            // No resolved type
            g_state.entityTypes.clear();
            CHECK_EQ(getStatusCode(context->read(g_kPaths, "transforms")), StatusCode::eInvalidArgument);
            CHECK_EQ(getStatusCode(context->write(g_kPaths, "transforms", array::Array(1.f))), StatusCode::eNotFound);
            // A factory failure is not skipped
            g_state.entityTypes = { "empty", "body" };
            CHECK_EQ(getStatusCode(makePhysicsContext()->read(g_kPaths, "transforms")), StatusCode::eInternalError);
            // So is a view the engine creates that is not an EntityView
            g_state.entityTypes = { "not-an-entity-view", "body" };
            CHECK_EQ(getStatusCode(makePhysicsContext()->read(g_kPaths, "transforms")), StatusCode::eInternalError);
            CHECK_EQ(g_state.createdViews, 0);
        }
    }

    TEST_CASE("The first resolved entity type that serves a name is used")
    {
        MockEngine engine;

        SUBCASE("In the resolver's order")
        {
            g_state.entityTypes = { "body", "other" };
            auto context = makePhysicsContext();
            CHECK_EQ(toFloats(readArray(*context, "transforms")), std::vector<float>(6, 1.f));
            // A name only a later type serves falls through to it
            CHECK_EQ(toFloats(readArray(*context, "extra")), std::vector<float>(6, 9.f));
            CHECK_EQ(g_state.createdViews, 2);
            // Each name keeps the view that served it, whichever name was read last
            CHECK_EQ(toFloats(readArray(*context, "transforms")), std::vector<float>(6, 1.f));
            CHECK_EQ(toFloats(readArray(*context, "extra")), std::vector<float>(6, 9.f));
            CHECK_EQ(g_state.createdViews, 2);

            g_state.entityTypes = { "other", "body" };
            context = makePhysicsContext();
            CHECK_EQ(toFloats(readArray(*context, "transforms")), std::vector<float>(6, 9.f));
            CHECK_EQ(readArray(*context, "num-shapes").get<std::vector<std::vector<int64_t>>>(),
                     std::vector<std::vector<int64_t>>{ { 4 }, { 4 } });
        }

        SUBCASE("Types without a factory are skipped")
        {
            g_state.entityTypes = { "unregistered", "body" };
            CHECK_EQ(toFloats(readArray(*makePhysicsContext(), "transforms")), std::vector<float>(6, 1.f));
        }

        SUBCASE("Types are resolved once per selection")
        {
            auto context = makePhysicsContext();
            REQUIRE_UNARY(context->read(g_kPaths, "transforms").hasValue());
            REQUIRE_UNARY(context->read(g_kPaths, "num-shapes").hasValue());
            REQUIRE_UNARY(context->read(g_kPaths, "physics-entity-types").hasValue());
            CHECK_EQ(g_state.resolutions, 1);
            REQUIRE_UNARY(context->read(std::string("/World/A"), "transforms").hasValue());
            CHECK_EQ(g_state.resolutions, 2);
        }
    }

    TEST_CASE("physics-entity-types reads the resolved entity types")
    {
        MockEngine engine;
        g_state.entityTypes = { "body", "other" };
        auto context = makePhysicsContext();

        auto types = context->read(g_kPaths, "physics-entity-types");
        REQUIRE_UNARY(types.hasValue());
        CHECK_EQ(std::get<Values::NestedStringList>(types.getValue().getStorage()),
                 Values::NestedStringList{ { "body", "other" }, { "body", "other" } });
        CHECK_EQ(g_state.createdViews, 0);
        CHECK_EQ(getStatusCode(context->write(g_kPaths, "physics-entity-types", array::Array(1.f))),
                 StatusCode::eInvalidArgument);
        CHECK_EQ(getStatusCode(context->read(std::vector<std::string>{}, "physics-entity-types")),
                 StatusCode::eInvalidArgument);

        g_state.entityTypes.clear();
        types = makePhysicsContext()->read(g_kPaths, "physics-entity-types");
        REQUIRE_UNARY(types.hasValue());
        CHECK_EQ(std::get<Values::NestedStringList>(types.getValue().getStorage()), Values::NestedStringList{ {}, {} });
    }

    TEST_CASE("An engine without an entity-type resolver serves no attribute")
    {
        MockEngine engine;
        registration::TensorRegistry::getInstance().unregisterEntityTypeResolver(g_kEngine);
        auto context = makePhysicsContext();
        CHECK_EQ(getStatusCode(context->read(g_kPaths, "transforms")), StatusCode::eInvalidArgument);
        CHECK_EQ(getStatusCode(context->read(g_kPaths, "physics-entity-types")), StatusCode::eInvalidArgument);
        CHECK_EQ(getStatusCode(context->write(g_kPaths, "transforms", array::Array(1.f))), StatusCode::eNotFound);
        CHECK_EQ(g_state.createdViews, 0);
    }

    TEST_CASE("Exactly one physics engine must be active")
    {
        auto context = makePhysicsContext();
        CHECK_EQ(getStatusCode(context->read(g_kPaths, "transforms")), StatusCode::ePreconditionFailed);
        // Registered simulations start active, so two of them are ambiguous until one is selected
        const auto first = registerMockSimulation("simulation-physics-first");
        const auto second = registerMockSimulation("simulation-physics-second");
        CHECK_EQ(getStatusCode(context->read(g_kPaths, "transforms")), StatusCode::ePreconditionFailed);
        registration::unregisterSimulation(first);
        registration::unregisterSimulation(second);
    }

    TEST_CASE("read")
    {
        MockEngine engine;
        auto context = makePhysicsContext();

        SUBCASE("Tensor operations")
        {
            const array::Array transforms = readArray(*context, "transforms");
            CHECK_EQ(transforms.shape().shape(), std::vector<int64_t>{ 2, 3 });
            CHECK_EQ(toFloats(transforms), std::vector<float>(6, 1.f));
            CHECK_EQ(toFloats(readArray(*context, "accelerations")), std::vector<float>(6, 4.f));
        }

        SUBCASE("Values are broadcast to the operation's shape")
        {
            REQUIRE_UNARY(
                context->write(g_kPaths, "transforms", array::Array(std::vector<float>{ 1.f, 2.f, 3.f })).hasValue());
            CHECK_EQ(g_state.transforms, std::vector<float>{ 1.f, 2.f, 3.f, 1.f, 2.f, 3.f });
            REQUIRE_UNARY(context->write(g_kPaths, "transforms", array::Array(7.f)).hasValue());
            CHECK_EQ(g_state.transforms, std::vector<float>(6, 7.f));
            REQUIRE_UNARY(
                context->write(g_kPaths, "transforms", array::Array(std::vector<float>{ 1.f, 2.f, 3.f, 4.f, 5.f, 6.f }))
                    .hasValue());
            CHECK_EQ(g_state.transforms, std::vector<float>{ 1.f, 2.f, 3.f, 4.f, 5.f, 6.f });
        }

        SUBCASE("Multi-buffer operations")
        {
            auto values = context->read(g_kPaths, "pair");
            REQUIRE_UNARY(values.hasValue());
            const auto& arrays = std::get<Values::ArrayList>(values.getValue().getStorage());
            REQUIRE_EQ(arrays.size(), 2);
            CHECK_EQ(toFloats(arrays[0]), std::vector<float>(6, 2.f));
            CHECK_EQ(toFloats(arrays[1]), std::vector<float>(6, 3.f));
        }

        SUBCASE("Generated attributes")
        {
            auto paths = context->read(g_kPaths, "prim-paths");
            REQUIRE_UNARY(paths.hasValue());
            CHECK_EQ(std::get<Values::StringList>(paths.getValue().getStorage()),
                     Values::StringList{ "/World/A/Resolved", "/World/B/Resolved" });
            const array::Array shape = readArray(*context, "accelerations:shape");
            CHECK_EQ(shape.get<std::vector<std::vector<int64_t>>>(),
                     std::vector<std::vector<int64_t>>{ { 2, 5 }, { 2, 5 } });
            // The shape of a write-only operation is readable too
            CHECK_EQ(readArray(*context, "forces:shape").get<std::vector<std::vector<int64_t>>>(),
                     std::vector<std::vector<int64_t>>{ { 3 }, { 3 } });
        }

        SUBCASE("Metadata is repeated for each entity")
        {
            CHECK_EQ(readArray(*context, "num-shapes").get<std::vector<std::vector<int64_t>>>(),
                     std::vector<std::vector<int64_t>>{ { 4 }, { 4 } });
            CHECK_EQ(readArray(*context, "scale").get<std::vector<std::vector<double>>>(),
                     std::vector<std::vector<double>>{ { 0.5 }, { 0.5 } });
            CHECK_EQ(readArray(*context, "fixed").shape().shape(), std::vector<int64_t>{ 2, 1 });
            CHECK_EQ(readArray(*context, "sizes").get<std::vector<std::vector<int64_t>>>(),
                     std::vector<std::vector<int64_t>>{ { 1, 2, 3 }, { 1, 2, 3 } });
            auto label = context->read(g_kPaths, "label");
            REQUIRE_UNARY(label.hasValue());
            CHECK_EQ(std::get<Values::StringList>(label.getValue().getStorage()), Values::StringList{ "body", "body" });
            auto names = context->read(g_kPaths, "names");
            REQUIRE_UNARY(names.hasValue());
            CHECK_EQ(std::get<Values::NestedStringList>(names.getValue().getStorage()),
                     Values::NestedStringList{ { "a", "b" }, { "a", "b" } });
        }

        SUBCASE("Failures")
        {
            CHECK_EQ(getStatusCode(context->read(g_kPaths, "transforms", 0)), StatusCode::eNotSupported);
            // Names no view serves, including the former entity-prefixed form and an operation of an unresolved type
            for (const std::string attribute :
                 { "", "physics-entity:body:transforms", "transforms:", "missing", "missing:shape", "extra" })
            {
                CAPTURE(attribute);
                CHECK_EQ(getStatusCode(context->read(g_kPaths, attribute)), StatusCode::eInvalidArgument);
            }
            CHECK_EQ(getStatusCode(context->read(g_kPaths, "forces")), StatusCode::eInvalidArgument);
            CHECK_EQ(getStatusCode(context->read(g_kPaths, "unsupported")), StatusCode::eNotSupported);
            CHECK_EQ(getStatusCode(context->read(g_kPaths, "failing")), StatusCode::eInternalError);
        }
    }

    TEST_CASE("A read owns its arrays when the engine returns storage it reuses")
    {
        MockEngine engine;
        std::shared_ptr<const PhysicsContext> context = makePhysicsContext();
        const auto lend = [&]
        {
            // The engine updates the buffers it lent, as a write or a step does.
            g_state.lent->set(array::Array(9.f));
            for (auto& buffer : g_state.lentPair)
            {
                buffer.set(array::Array(9.f));
            }
        };
        const auto arrays = [](const interfaces::Result<Values>& values)
        {
            REQUIRE_MESSAGE(values.hasValue(), (values ? std::string() : values.getError().message));
            return std::get<Values::ArrayList>(values.getValue().getStorage());
        };
        // Paths whose rows the engine serves in order, so no reordering copies them.
        for (const auto& paths : { g_kPaths, std::vector<std::string>{ "/World/A" } })
        {
            CAPTURE(paths.size());
            g_state.lent.reset();
            g_state.lentPair.clear();
            const std::vector<float> ones(paths.size() * 3, 1.f);
            const auto single = context->read(paths, "lent");
            const auto pair = context->read(paths, "lent-pair");
            const auto batch = context->readBatch(interfaces::Query(paths), { "lent", "lent-pair" });
            REQUIRE(batch);
            // The first prepared read plans the selection through readBatch(); the second reads by the plan.
            details::PreparedRead prepared(context, paths, { "lent" });
            REQUIRE(prepared.read());
            const auto planned = prepared.read();
            REQUIRE(planned);
            lend();
            REQUIRE(single);
            CHECK_EQ(toFloats(single.getValue()), ones);
            CHECK_EQ(toFloats(arrays(pair)[0]), std::vector<float>(paths.size() * 3, 2.f));
            CHECK_EQ(toFloats(arrays(pair)[1]), std::vector<float>(paths.size() * 3, 3.f));
            CHECK_EQ(toFloats(batch.getValue()[0]), ones);
            CHECK_EQ(toFloats(std::get<Values::ArrayList>(batch.getValue()[1].getStorage())[0]),
                     std::vector<float>(paths.size() * 3, 2.f));
            CHECK_EQ(toFloats(planned.getValue()[0]), ones);
            // A later read returns the engine's new values.
            CHECK_EQ(toFloats(context->read(paths, "lent").getValue()), std::vector<float>(paths.size() * 3, 9.f));
        }
        // A call scope that asks for a snapshot gets the CPU copy instead, which is its own too.
        namespace calls = isaacsim::common::exceptions::details;
        g_state.lent.reset();
        std::optional<interfaces::Result<Values>> snapshot;
        {
            const auto scope =
                calls::enterCallScope(std::nullopt, nullptr, std::nullopt, calls::CallScopeReads{ true, false });
            snapshot = context->read(g_kPaths, "lent");
        }
        REQUIRE(*snapshot);
        CHECK_EQ(std::get<array::Array>(snapshot->getValue().getStorage()).device(), array::Device::Cpu());
        g_state.lent->set(array::Array(9.f));
        CHECK_EQ(toFloats(snapshot->getValue()), std::vector<float>(6, 1.f));
    }

    TEST_CASE("write")
    {
        MockEngine engine;
        auto context = makePhysicsContext();
        const array::Array rows = array::Array(std::vector<float>{ 1.f, 2.f, 3.f, 4.f, 5.f, 6.f })
                                      .reshape(array::Shape(std::vector<int64_t>{ 2, 3 }));

        SUBCASE("Tensor operations")
        {
            REQUIRE_UNARY(context->write(g_kPaths, "transforms", rows).hasValue());
            CHECK_EQ(g_state.transforms, std::vector<float>{ 1.f, 2.f, 3.f, 4.f, 5.f, 6.f });
            CHECK_UNARY(context->write(g_kPaths, "forces", rows).hasValue());
        }

        SUBCASE("Multi-buffer operations")
        {
            REQUIRE_UNARY(context->write(g_kPaths, "pair", Values::ArrayList{ rows, rows }).hasValue());
            CHECK_EQ(g_state.pairs, std::vector<std::vector<float>>(2, toFloats(rows)));
        }

        SUBCASE("Failures")
        {
            CHECK_EQ(getStatusCode(context->write(g_kPaths, "transforms", rows, 0)), StatusCode::eNotSupported);
            CHECK_EQ(
                getStatusCode(context->write(std::vector<std::string>{ "/World/A", "/World/A" }, "transforms", rows)),
                StatusCode::eWriteConflict);
            CHECK_EQ(
                getStatusCode(context->write(g_kPaths, "physics-entity:body:transforms", rows)), StatusCode::eNotFound);
            CHECK_EQ(getStatusCode(context->write(g_kPaths, "missing", rows)), StatusCode::eNotFound);
            for (const std::string attribute : { "accelerations", "num-shapes", "prim-paths", "transforms:shape" })
            {
                CAPTURE(attribute);
                CHECK_EQ(getStatusCode(context->write(g_kPaths, attribute, rows)), StatusCode::eInvalidArgument);
            }
            CHECK_EQ(getStatusCode(context->write(g_kPaths, "transforms", Values::StringList{ "a", "b" })),
                     StatusCode::eInvalidArgument);
            CHECK_EQ(getStatusCode(context->write(g_kPaths, "transforms", Values::ArrayList{ rows })),
                     StatusCode::eInvalidArgument);
            CHECK_EQ(getStatusCode(context->write(g_kPaths, "pair", rows)), StatusCode::eInvalidArgument);
            CHECK_UNARY(g_state.transforms.empty());
        }
    }

    TEST_CASE("Prims are reported as existing and transformable")
    {
        // No engine is needed: neither query accesses an entity view.
        auto context = makePhysicsContext();
        const Paths paths = g_kPaths;

        auto types = context->read(paths, "usd-prim-type");
        REQUIRE_UNARY(types.hasValue());
        CHECK_EQ(std::get<Values::StringList>(types.getValue().getStorage()), Values::StringList{ "", "" });
        auto single = context->read(std::string("/World/A"), "usd-prim-type");
        REQUIRE_UNARY(single.hasValue());
        CHECK_EQ(std::get<Values::StringList>(single.getValue().getStorage()), Values::StringList{ "" });

        auto xformable = context->isA(paths, "Xformable");
        REQUIRE_UNARY(xformable.hasValue());
        CHECK_EQ(xformable.getValue(), std::vector<bool>{ true, true });

        const Paths noPaths = std::vector<std::string>{};
        CHECK_EQ(getStatusCode(context->read(noPaths, "usd-prim-type")), StatusCode::eInvalidArgument);
        CHECK_EQ(getStatusCode(context->isA(noPaths, "Xformable")), StatusCode::eInvalidArgument);
        CHECK_EQ(getStatusCode(context->read(paths, "usd-prim-type", 0)), StatusCode::eNotSupported);
    }

    TEST_CASE("finalize has no transition and can be called again")
    {
        auto context = makePhysicsContext();
        CHECK_UNARY(context->finalize().hasValue());
        CHECK_UNARY(context->finalize().hasValue());
    }

    TEST_CASE("Stage and prim operations are not supported")
    {
        auto context = makePhysicsContext();
        const Paths paths = g_kPaths;
        std::string text;
        CHECK_EQ(getStatusCode(context->create()), StatusCode::eNotSupported);
        CHECK_EQ(getStatusCode(context->create(interfaces::StageSource(std::string("scene.usda")))),
                 StatusCode::eNotSupported);
        CHECK_EQ(getStatusCode(context->close()), StatusCode::eNotSupported);
        CHECK_EQ(getStatusCode(context->save()), StatusCode::eNotSupported);
        CHECK_EQ(getStatusCode(context->save(std::ref(text))), StatusCode::eNotSupported);
        CHECK_EQ(getStatusCode(context->addReferenceToStage("scene.usda", paths, "Xform")), StatusCode::eNotSupported);
        CHECK_EQ(getStatusCode(context->setParameter("physics", "time-step", 0.01)), StatusCode::eNotSupported);
        CHECK_EQ(getStatusCode(context->getParameter("physics", "time-step")), StatusCode::eNotSupported);
        CHECK_EQ(getStatusCode(context->getVariantSets(paths)), StatusCode::eNotSupported);
        CHECK_EQ(getStatusCode(context->getVariantSelection(paths)), StatusCode::eNotSupported);
        CHECK_EQ(getStatusCode(context->setVariantSelection(paths, {})), StatusCode::eNotSupported);
        CHECK_EQ(getStatusCode(context->applyApi(paths, "PhysicsRigidBodyAPI")), StatusCode::eNotSupported);
        CHECK_EQ(getStatusCode(context->removeApi(paths, "PhysicsRigidBodyAPI")), StatusCode::eNotSupported);
        CHECK_EQ(getStatusCode(context->isA(paths, "Xform")), StatusCode::eNotSupported);
        CHECK_EQ(getStatusCode(context->hasApi(paths, "PhysicsRigidBodyAPI")), StatusCode::eNotSupported);
        CHECK_EQ(getStatusCode(context->definePrim(paths, "Xform")), StatusCode::eNotSupported);
        CHECK_EQ(getStatusCode(context->removePrim(paths)), StatusCode::eNotSupported);
        CHECK_EQ(getStatusCode(context->movePrim("/World/A", "/World/C")), StatusCode::eNotSupported);
        CHECK_EQ(getStatusCode(context->createPrimAttribute(paths, "mass", "float")), StatusCode::eNotSupported);
        CHECK_EQ(getStatusCode(context->removePrimAttribute(paths, "mass")), StatusCode::eNotSupported);
        CHECK_EQ(
            getStatusCode(context->getPrimAttributeConnections(paths, "outputs:surface")), StatusCode::eNotSupported);
        CHECK_EQ(getStatusCode(context->setPrimAttributeConnections(paths, "outputs:surface", {})),
                 StatusCode::eNotSupported);
    }

    TEST_CASE("The cache is cleared when the physics manager is initialized or invalidated")
    {
        MockEngine engine;
        auto& physicsManager = manager::PhysicsManager::getInstance();
        auto context = makePhysicsContext();
        REQUIRE_UNARY(context->read(g_kPaths, "transforms").hasValue());
        CHECK_EQ(g_state.createdViews, 1);

        REQUIRE_UNARY(physicsManager.initialize(nullptr, 0));
        REQUIRE_UNARY(context->read(g_kPaths, "transforms").hasValue());
        CHECK_EQ(g_state.createdViews, 2);
        REQUIRE_UNARY(context->read(g_kPaths, "transforms").hasValue());
        CHECK_EQ(g_state.createdViews, 2);
        REQUIRE_UNARY(physicsManager.invalidate());
        REQUIRE_UNARY(context->read(g_kPaths, "transforms").hasValue());
        CHECK_EQ(g_state.createdViews, 3);

        // A destroyed context no longer listens to the lifecycle events
        context.reset();
        REQUIRE_UNARY(physicsManager.initialize(nullptr, 0));
        REQUIRE_UNARY(physicsManager.invalidate());
    }

    TEST_CASE("A view created across a simulation transition is not cached")
    {
        MockEngine engine;
        auto& physicsManager = manager::PhysicsManager::getInstance();
        auto context = makePhysicsContext();
        g_state.onCreate = [&physicsManager] { REQUIRE_UNARY(physicsManager.initialize(nullptr, 0)); };
        REQUIRE_UNARY(context->read(g_kPaths, "transforms").hasValue());
        CHECK_EQ(g_state.createdViews, 1);

        // The view created during the transition was dropped, so the next access creates a fresh one
        REQUIRE_UNARY(context->read(g_kPaths, "transforms").hasValue());
        CHECK_EQ(g_state.createdViews, 2);
        REQUIRE_UNARY(context->read(g_kPaths, "transforms").hasValue());
        CHECK_EQ(g_state.createdViews, 2);
    }

    TEST_CASE("servesNoneOf tells, without a getter or a view, whether a read of every name falls back to the stage")
    {
        AttachedStageReset attachedReset;
        const std::vector<std::string> stageOnly{ "color", "rigid-body:color" };
        // Without an engine, every read falls back.
        {
            PhysicsContext overSeven(7);
            CHECK_UNARY(details::servesNoneOf(overSeven, g_kPaths, { "color", "transforms" }));
            CHECK_UNARY(fallsBack(overSeven, g_kPaths, "transforms"));
        }
        MockEngine engine;
        registerCatalogs();
        g_state.entityTypes = { "body" };
        g_attachedStage = 7;
        PhysicsContext overSeven(7), overEight(8);
        const auto check = [&](const PhysicsContext& context, const std::vector<std::string>& names, bool none)
        {
            INFO(names.front(), " of ", names.size());
            const auto views = g_state.createdViews;
            CHECK_EQ(details::servesNoneOf(context, g_kPaths, names), none);
            CHECK_EQ(g_state.createdViews, views);
            // A name reported as falling back does; the check called no getter, so the reads find what they did.
            if (none)
            {
                for (const auto& name : names)
                {
                    CHECK_UNARY(fallsBack(context, g_kPaths, name));
                }
            }
        };
        // An engine active on the stage: a name no catalog of the selection's entity types lists falls back, one
        // listed is served. A catalog of an entity type the resolver does not give for the selection is not consulted.
        check(overSeven, stageOnly, true);
        check(overSeven, { "transforms" }, false);
        check(overSeven, { "color", "transforms" }, false);
        CHECK_UNARY(overSeven.read(g_kPaths, "transforms").hasValue());
        check(overSeven, { "velocities" }, true);
        // The resolution read() makes first, once per selection while the context caches it.
        const auto resolutions = g_state.resolutions;
        check(PhysicsContext(7), { "color" }, true);
        CHECK_EQ(g_state.resolutions, resolutions + 1);
        // An engine on another stage is not used; one that reports no stage is, as a Newton participant reports.
        g_attachedStage = 8;
        check(overSeven, { "transforms" }, true);
        g_attachedStage = 0;
        check(overSeven, { "transforms" }, false);
        check(overEight, stageOnly, true);
        g_attachedStage = 7;
        // Names read() answers without a view, or that physics may serve for single prims of the selection.
        for (const auto* name : { "usd-prim-type", "physics-entity-types", "physics:velocity", "articulation:dof-paths",
                                  "articulation:dof-stiffnesses:masked", "rigid-body:masses" })
        {
            check(overSeven, { "color", name }, false);
        }
        CHECK_FALSE(details::servesNoneOf(overSeven, {}, { "color" }));
        // While a call holds the engine exclusively: names the active engine's catalogs rule out fall back, others are
        // busy, and a context over a stage the engine does not simulate falls back.
        std::optional<bool> ruledOut, listed, otherStage;
        std::optional<bool> ruledOutFalls, otherStageFalls;
        g_state.onCreate = [&]
        {
            ruledOut = details::servesNoneOf(overSeven, g_kPaths, { "color" });
            listed = details::servesNoneOf(overSeven, g_kPaths, { "color", "transforms" });
            otherStage = details::servesNoneOf(overEight, g_kPaths, { "transforms" });
            ruledOutFalls = fallsBack(overSeven, g_kPaths, "color");
            otherStageFalls = fallsBack(overEight, g_kPaths, "transforms");
        };
        const auto vectors = array::Array(std::vector<float>{ 1, 2, 3, 4, 5, 6 });
        g_state.entityTypes = { "rigid-body" };
        REQUIRE_UNARY(
            PhysicsContext(7).writeBatch({ { interfaces::Query(g_kPaths), "physics:velocity", vectors } }).hasValue());
        REQUIRE(ruledOut.has_value());
        CHECK_UNARY(*ruledOut);
        CHECK_UNARY(*ruledOutFalls);
        CHECK_FALSE(*listed);
        CHECK_UNARY(*otherStage);
        CHECK_UNARY(*otherStageFalls);
        // A scoped name that the selection's entity types do not expose is tried prim by prim, whose own entity types
        // may expose it, so it is reported as served unless the engine's catalogs rule it out.
        registration::TensorRegistry::getInstance().registerEntityTypeResolver(
            g_kEngine,
            [](const std::vector<std::string>& selected)
            {
                ++g_state.resolutions;
                return selected.size() == 1 ? std::vector<std::string>{ "rigid-body" } :
                                              std::vector<std::string>{ "body" };
            });
        PhysicsContext singles(7);
        CHECK_FALSE(details::servesNoneOf(singles, g_kPaths, { "rigid-body:impulses" }));
        CHECK_FALSE(fallsBack(singles, g_kPaths, "rigid-body:impulses"));
        check(singles, { "rigid-body:color", "impulses" }, true);
        // A resolver that fails is reported as serving, as read() reports its failure; an engine without one serves
        // no name.
        registration::TensorRegistry::getInstance().registerEntityTypeResolver(
            g_kEngine,
            [](const std::vector<std::string>&) -> std::vector<std::string>
            { throw std::runtime_error("resolver failure"); });
        PhysicsContext unresolved(7);
        CHECK_FALSE(details::servesNoneOf(unresolved, g_kPaths, { "color" }));
        CHECK_FALSE(fallsBack(unresolved, g_kPaths, "color"));
        registration::TensorRegistry::getInstance().unregisterEntityTypeResolver(g_kEngine);
        check(PhysicsContext(7), { "color", "transforms" }, true);
    }

    TEST_CASE("servesNoneOf reports a name that a cached view serves after its factory's catalog stopped listing it")
    {
        AttachedStageReset attachedReset;
        MockEngine engine;
        registerCatalogs();
        g_state.entityTypes = { "body" };
        g_attachedStage = 7;
        PhysicsContext warmed(7);
        REQUIRE_UNARY(warmed.read(g_kPaths, "transforms").hasValue());
        // The factory is replaced with a catalog that omits the name, without a simulation event that drops views.
        registration::TensorRegistry::getInstance().registerEntity(
            g_kEngine, "body",
            [](const std::vector<std::string>& paths, const std::optional<registration::EntityOptions>&)
            {
                ++g_state.createdViews;
                return std::make_shared<MockBodyView>(paths);
            },
            std::unordered_set<std::string>{});
        // The context that cached the view still serves the name from it; one without the view falls back.
        CHECK_FALSE(fallsBack(warmed, g_kPaths, "transforms"));
        CHECK_FALSE(details::servesNoneOf(warmed, g_kPaths, { "color", "transforms" }));
        CHECK_UNARY(details::servesNoneOf(warmed, g_kPaths, { "color" }));
        // Only the selection's own view, or one of a prim of it alone, serves its reads: a view of other prims does
        // not, nor does one of more prims than a prim alone.
        const std::vector<std::string> others{ "/World/C", "/World/D" };
        const std::vector<std::string> first{ g_kPaths.front() };
        CHECK_UNARY(details::servesNoneOf(warmed, others, { "transforms" }));
        CHECK_UNARY(fallsBack(warmed, others, "transforms"));
        CHECK_UNARY(details::servesNoneOf(warmed, first, { "transforms" }));
        CHECK_UNARY(fallsBack(warmed, first, "transforms"));
        // A view of a prim alone serves a read of that prim alone, which a selection of it with others may make.
        registerCatalogs();
        REQUIRE_UNARY(warmed.read({ "/World/C" }, "transforms").hasValue());
        registration::TensorRegistry::getInstance().registerEntity(
            g_kEngine, "body",
            [](const std::vector<std::string>& paths, const std::optional<registration::EntityOptions>&)
            {
                ++g_state.createdViews;
                return std::make_shared<MockBodyView>(paths);
            },
            std::unordered_set<std::string>{});
        CHECK_FALSE(fallsBack(warmed, { "/World/C" }, "transforms"));
        CHECK_FALSE(details::servesNoneOf(warmed, others, { "transforms" }));
        CHECK_UNARY(details::servesNoneOf(warmed, { "/World/D" }, { "transforms" }));
        PhysicsContext fresh(7);
        CHECK_UNARY(details::servesNoneOf(fresh, g_kPaths, { "transforms" }));
        CHECK_UNARY(fallsBack(fresh, g_kPaths, "transforms"));
        registerCatalogs();
    }
}
