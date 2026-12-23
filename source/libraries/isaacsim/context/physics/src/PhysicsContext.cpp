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

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Device.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Functions.hpp>
#include <isaacsim/common/array/Index.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/exceptions/details/CallScope.hpp>
#include <isaacsim/common/interfaces/AttributeTable.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/IPrim.hpp>
#include <isaacsim/common/interfaces/IStage.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>
#include <isaacsim/common/interfaces/details/MaskedUpdate.hpp>
#include <isaacsim/common/interfaces/details/PhysicsFields.hpp>
#include <isaacsim/common/interfaces/details/QueryAccess.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>
#include <isaacsim/context/physics/PhysicsContext.hpp>
#include <isaacsim/physics/manager/EntityView.hpp>
#include <isaacsim/physics/manager/PhysicsEvent.hpp>
#include <isaacsim/physics/manager/PhysicsManager.hpp>
#include <isaacsim/physics/manager/PhysicsSimulation.hpp>
#include <isaacsim/physics/registration/Metadata.hpp>
#include <isaacsim/physics/registration/Physics.hpp>
#include <isaacsim/physics/registration/TensorRegistry.hpp>
#include <isaacsim/physics/registration/TensorSpecification.hpp>
#include <isaacsim/physics/registration/TensorTypes.hpp>
#include <isaacsim/physics/registration/simulator/Simulation.hpp>
#include <isaacsim/usd/ovstage/BlockingWait.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <iterator>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>
#include <type_traits>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace context
{
namespace physics
{

namespace
{

namespace array = isaacsim::common::array;
namespace manager = isaacsim::physics::manager;
namespace registration = isaacsim::physics::registration;

using interfaces::Result;
using interfaces::Status;
using interfaces::StatusCode;
using interfaces::Unexpected;
using interfaces::Values;

constexpr std::string_view g_kEntityTypesAttribute = "physics-entity-types";
constexpr std::string_view g_kPrimPathsName = "prim-paths";
constexpr std::string_view g_kShapeSuffix = ":shape";
constexpr std::string_view g_kPrimTypeAttribute = "usd-prim-type";
constexpr std::string_view g_kXformableSchema = "Xformable";

constexpr std::string_view g_kLinearVelocity = "physics:velocity";
constexpr std::string_view g_kAngularVelocity = "physics:angularVelocity";
constexpr float g_kRadiansToDegrees = 57.29577951308f;
constexpr float g_kDegreesToRadians = 0.01745329252f;

bool isVelocity(std::string_view attribute)
{
    return attribute == g_kLinearVelocity || attribute == g_kAngularVelocity;
}

using interfaces::details::entityScope;

constexpr std::string_view g_kMaskSuffix = ":masked";

// A masked field names an operation between its scope and the suffix, so `articulation:masked` is the operation
// `masked`, not a masked field without an operation.
bool isMasked(std::string_view attribute)
{
    return interfaces::details::isMaskedArticulationField(attribute);
}

// Articulation topology that engines do not publish. The stage lists it in its own order, which differs from the
// engine's order of names and DOF columns, so physics refuses it for the articulations it simulates.
bool isUnpublishedTopology(std::string_view attribute)
{
    return attribute == "articulation:dof-paths" || attribute == "articulation:dof-types" ||
           attribute == "articulation:joint-paths" || attribute == "articulation:joint-types" ||
           attribute == "articulation:link-paths";
}

// Rigid-body schema fields use one shared representation across authored and simulated contexts.
std::string_view rigidOperation(std::string_view attribute)
{
    if (isVelocity(attribute))
    {
        return "velocities";
    }
    if (attribute == "rigid-body:masses")
    {
        return "masses";
    }
    if (attribute == "rigid-body:inv-masses")
    {
        return "inv-masses";
    }
    if (attribute == "rigid-body:densities")
    {
        return "densities";
    }
    if (attribute == "physics:rigidBodyEnabled")
    {
        return "disable-simulations";
    }
    if (attribute == "physxRigidBody:disableGravity")
    {
        return "disable-gravities";
    }
    return attribute;
}

std::string_view operationName(std::string_view attribute)
{
    const auto scope = entityScope(attribute);
    if (scope.empty())
    {
        return rigidOperation(attribute);
    }
    if (isMasked(attribute))
    {
        attribute.remove_suffix(g_kMaskSuffix.size());
    }
    return attribute.substr(scope.size() + 1);
}

bool isRigidField(std::string_view attribute)
{
    return rigidOperation(attribute) != attribute;
}

// A literal path names exactly one prim, so its tensor row can be found by path.
bool areLiteralPaths(const std::vector<std::string>& paths)
{
    return std::all_of(paths.begin(), paths.end(), interfaces::details::isLiteralPath);
}

array::Array velocityComponent(const array::Array& packed, std::string_view attribute)
{
    if (packed.ndim() != 2 || packed.shape()[1] != 6)
    {
        throw std::runtime_error("A rigid-body velocity buffer must have shape (N, 6)");
    }
    const int64_t offset = attribute == g_kLinearVelocity ? 0 : 3;
    return packed.at({ array::slice(), array::slice(offset, offset + 3) });
}

/** @brief A velocity component of packed velocities in its schema attribute's units, angular in degrees. */
array::Array velocityValues(const array::Array& packed, std::string_view attribute)
{
    const auto part = velocityComponent(packed, attribute);
    return attribute == g_kAngularVelocity ? part * g_kRadiansToDegrees : part;
}

/// True on a thread while it holds the engine, so a call it makes from an engine callback is refused, not deadlocked.
thread_local bool g_holdsEngine = false;

/**
 * @brief Gives one data call at a time the process-wide engine that every context shares.
 * @details Engines take calls from any thread, but one at a time: the PhysX SDK, for one, does not take calls on one
 * instance from several threads at once. A call on another thread waits for the active one through
 * isaacsim::usd::ovstage::blockingWait(), which releases a Python caller's interpreter lock, since the active call's
 * engine may need it. A call that the active call makes on its own thread, such as from an engine callback, cannot
 * wait for itself, and a call that its context refuses without the engine does not wait for another context's call:
 * neither acquires the engine (see refusal() and busy()).
 *
 * Lock order: a caller may hold a simulation lease, or be inside an activation, when it takes the engine. While it
 * holds the engine, it takes no lease and does not wait for a publication or for the simulation's state; it takes the
 * interpreter lock only to retake it after waiting, or in an engine callback that runs Python. Engine callbacks are
 * held to the same order by contract: one that waits for another thread's data call, or drives the simulation, which
 * may wait for a lease that a waiting call holds, deadlocks. A new call outside a participant also waits for a physics
 * step that waits for the leases held (isaacsim::usd::ovstage::IRunAccess::acquire()), so a callback that waits for
 * any other thread's call over the simulation's stage, including a call to its own server, deadlocks once a step
 * waits.
 */
class EngineAccess
{
public:
    /**
     * @param[in] refuse Gets the failure of the call without the engine, or success; called only while the engine is
     * busy, before any wait.
     */
    template <class Refuse>
    explicit EngineAccess(const Refuse& refuse)
    {
        if (!g_holdsEngine && m_lock.try_lock())
        {
            g_holdsEngine = true;
            return;
        }
        m_refusal = refuse();
        if (g_holdsEngine || !m_refusal)
        {
            return;
        }
        ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.context.physics");
        ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "PhysicsContext.waitForEngine");
        m_lock = ::isaacsim::usd::ovstage::blockingWait([] { return std::unique_lock<std::mutex>(s_mutex); });
        g_holdsEngine = true;
    }

    ~EngineAccess()
    {
        if (m_lock.owns_lock())
        {
            g_holdsEngine = false;
        }
    }

    EngineAccess(const EngineAccess&) = delete;
    EngineAccess& operator=(const EngineAccess&) = delete;

    bool acquired() const noexcept
    {
        return m_lock.owns_lock();
    }

    /**
     * @brief Gets the failure of a call that did not acquire the engine, if its context refuses it without the engine.
     */
    const Result<void>& refusal() const noexcept
    {
        return m_refusal;
    }

    static Unexpected busy()
    {
        return Unexpected(Status{ StatusCode::eUnavailable,
                                  "A physics data operation cannot be made while this thread's operation is active",
                                  { { std::string(g_kPhysicsOwnedDetail), true } } });
    }

private:
    inline static std::mutex s_mutex;
    std::unique_lock<std::mutex> m_lock{ s_mutex, std::defer_lock };
    Result<void> m_refusal;
};

Unexpected makeFailure(StatusCode code, std::string message)
{
    return Unexpected(Status{ code, std::move(message), {} });
}

/**
 * @brief Refuses a read for its form rather than for the engine's data (g_kReadFormDetail).
 */
Status readFormRefusal(std::string message)
{
    return Status{ StatusCode::eNotSupported, std::move(message), { { std::string(g_kReadFormDetail), true } } };
}

Unexpected makeStageFailure()
{
    return makeFailure(StatusCode::eNotSupported, "The physics simulation provides data access only");
}

Unexpected makeEmptyPathsFailure()
{
    return makeFailure(StatusCode::eInvalidArgument, "At least one path is required");
}

Result<std::vector<std::string>> batchPaths(const interfaces::Query& query)
{
    auto paths = interfaces::details::QueryAccess::requirePathList(query);
    if (!paths)
    {
        return Unexpected(std::move(paths.getError()));
    }
    for (const auto& path : paths.getValue())
    {
        if (!interfaces::details::isLiteralPath(path))
        {
            return makeFailure(StatusCode::eInvalidArgument, "Expected an absolute literal prim path: '" + path + "'");
        }
    }
    return paths;
}

/**
 * @brief One prim's row of an engine tensor with a leading row per prim, as an attribute table holds it.
 * @details A tensor of one value per prim, such as `(prims,)`, gives a row of one element, as other tables lay out a
 * value per prim, rather than a zero-dimensional row.
 */
array::Array tableRow(const array::Array& values, int64_t row)
{
    auto taken = values.at(row);
    return taken.ndim() == 0 ? taken.reshape(array::Shape({ 1 })) : taken;
}

Result<std::vector<std::string>> readPaths(const interfaces::Query& query,
                                           const std::vector<std::string>& attributes,
                                           std::optional<interfaces::Timestamp> time)
{
    if (time)
    {
        return makeFailure(StatusCode::eNotSupported, "Reading at an explicit time is not supported");
    }
    auto paths = batchPaths(query);
    if (!paths)
    {
        return Unexpected(std::move(paths.getError()));
    }
    const auto& selected = paths.getValue();
    if (!interfaces::details::QueryAccess::hasDistinctNames(selected))
    {
        return makeFailure(StatusCode::eInvalidArgument, "A batch read requires distinct paths");
    }
    if (!interfaces::details::QueryAccess::hasDistinctNames(attributes))
    {
        return makeFailure(StatusCode::eInvalidArgument, "A batch read requires distinct, nonempty attribute names");
    }
    return paths;
}

/**
 * @brief Matches each requested path to its row in the engine buffer.
 * @details A row belongs to the requested path that is its prim or its nearest ancestor, as when an articulation is
 * selected by a prim above its root. Each requested prim owns exactly one row, and each row one requested prim. A path
 * listed more than once repeats the row of its first listing.
 * @return The row of each requested path, an empty vector if they are already in order, the absence of a path that owns
 * no row, or StatusCode::eNotSupported if the view does not identify one row per prim or its rows match otherwise.
 */
Result<std::vector<int64_t>> engineRows(const manager::EntityView& view, const std::vector<std::string>& paths)
{
    const auto resolved = view.getResolvedPrimPaths();
    if (static_cast<int64_t>(resolved.size()) != view.getEntityCount())
    {
        return makeFailure(StatusCode::eNotSupported, "The engine does not identify every tensor row by prim path");
    }
    // The first listing of each requested prim.
    std::unordered_map<std::string_view, size_t> requested;
    for (size_t index = 0; index < paths.size(); ++index)
    {
        requested.emplace(paths[index], index);
    }
    // A repeated path cannot take a row of its own, even where the engine lists one per listing.
    if (requested.size() == paths.size() && resolved == paths)
    {
        return std::vector<int64_t>{};
    }
    std::vector<int64_t> ordered(paths.size(), -1);
    std::optional<std::string> unmatched;
    for (size_t row = 0; row < resolved.size(); ++row)
    {
        std::string_view prim = resolved[row];
        auto owner = requested.find(prim);
        for (size_t slash = prim.rfind('/'); owner == requested.end() && slash != 0 && slash != std::string_view::npos;
             slash = prim.rfind('/'))
        {
            prim = prim.substr(0, slash);
            owner = requested.find(prim);
        }
        if (owner == requested.end())
        {
            unmatched = "The engine resolved entities outside the requested selection";
            continue;
        }
        if (ordered[owner->second] >= 0)
        {
            unmatched = "The engine resolved several tensor rows for one prim";
            continue;
        }
        ordered[owner->second] = static_cast<int64_t>(row);
    }
    for (size_t index = 0; index < paths.size(); ++index)
    {
        const size_t first = requested.at(paths[index]);
        if (first != index)
        {
            ordered[index] = ordered[first];
            continue;
        }
        if (ordered[index] < 0)
        {
            const auto& path = paths[index];
            auto failure = interfaces::details::makeAbsent(
                path, interfaces::details::Absence::eAttribute, "Physics attribute is absent on '" + path + "'");
            if (std::any_of(ordered.begin(), ordered.end(), [](int64_t row) { return row >= 0; }))
            {
                failure.details.emplace(std::string(g_kPhysicsOwnedDetail), true);
            }
            return Unexpected(std::move(failure));
        }
    }
    if (unmatched)
    {
        return makeFailure(StatusCode::eNotSupported, std::move(*unmatched));
    }
    for (size_t index = 0; index < ordered.size(); ++index)
    {
        if (ordered[index] != static_cast<int64_t>(index))
        {
            return ordered;
        }
    }
    return std::vector<int64_t>{};
}

/**
 * @brief Whether an extent of a specification's shape hint is unknown.
 * @details Engines publish a negative extent for an unknown size. A 0 extent counts as unknown too: no values fit it,
 * so treating it as known could only reject writes, while as unknown the engine checks the values it is given.
 */
bool isUnknownExtent(int64_t size)
{
    return size <= 0;
}

/**
 * @brief Whether an operation's specification gives each entity one leading row, so that its rows can be reordered.
 * @param[in] fixed Whether every other extent must be known too, as for values written to the operation.
 */
bool hasEntityRows(const registration::TensorSpecification& specification, int64_t count, bool fixed)
{
    const auto& shape = specification.shapeHint;
    return !shape.empty() && shape[0] == count &&
           (!fixed || std::none_of(shape.begin() + 1, shape.end(), isUnknownExtent));
}

// A scoped tensor with dynamic extents can supply explicit rows in the shape accepted by its setter.
bool matchesEntityRows(const array::Array& values, const registration::TensorSpecification& specification, int64_t count)
{
    const auto& hint = specification.shapeHint;
    const auto& shape = values.shape().shape();
    return hasEntityRows(specification, count, /*fixed=*/false) && shape.size() == hint.size() && shape[0] == count &&
           std::equal(hint.begin() + 1, hint.end(), shape.begin() + 1,
                      [](int64_t expected, int64_t actual) { return isUnknownExtent(expected) || expected == actual; });
}

/**
 * @brief Marks a failure as one that physics owns, so a caller does not retry it on the stage.
 */
Unexpected owned(Status status)
{
    status.details.emplace(std::string(g_kPhysicsOwnedDetail), true);
    return Unexpected(std::move(status));
}

/**
 * @brief Marks a failure of a name that a view exposes as owned by physics, unless it reports the name missing.
 */
template <class T>
Result<T> ownedUnlessMissing(Result<T> result)
{
    if (!result && result.getError().code != StatusCode::eNotFound && !interfaces::details::isAbsent(result.getError()))
    {
        return owned(std::move(result.getError()));
    }
    return result;
}

/**
 * @brief Reports a setter that rejected values for its number of buffers.
 * @details A view does not report whether it registered a setter with one buffer or several, and reports values with
 * the other number as out of range, as an engine may report its own failure. Either way the values do not suit the
 * setter, and the engine's message tells which.
 */
Unexpected makeBufferCountFailure(const std::string& name, bool single, const std::out_of_range& error)
{
    return makeFailure(
        StatusCode::eInvalidArgument,
        "Attribute '" + name + "' rejected " + (single ? "single-array" : "multi-array") + " values: " + error.what());
}

Unexpected makeUnorderedFailure(const std::string& name)
{
    return makeFailure(StatusCode::eNotSupported,
                       "The engine's rows for '" + name + "' cannot be put in the order of the requested paths");
}

/**
 * @brief The simulation that the calling thread's write is bound to, while a bound call of a context runs
 * (PhysicsContext::prepareWrite() and the other provider forms); null otherwise.
 */
thread_local const EngineProvider* g_provider = nullptr;

/**
 * @brief Gets the name of the only active physics engine, or the bound simulation's name during a bound call.
 */
Result<std::string> getActiveEngine()
{
    if (g_provider)
    {
        return g_provider->engine;
    }
    std::optional<std::string> active;
    for (const auto& [engine, isActive] : manager::PhysicsManager::getInstance().getRegisteredPhysicsEngines())
    {
        if (!isActive)
        {
            continue;
        }
        if (active)
        {
            return makeFailure(StatusCode::ePreconditionFailed,
                               "Several physics engines are active; select one with switchPhysicsEngine()");
        }
        active = engine;
    }
    if (!active)
    {
        return makeFailure(StatusCode::ePreconditionFailed, "No physics engine is active");
    }
    return *active;
}

bool endsWith(std::string_view text, std::string_view suffix)
{
    return text.size() > suffix.size() && text.substr(text.size() - suffix.size()) == suffix;
}

/**
 * @brief Whether a factory catalog permits a name, without constructing a view.
 * @param[in] entity The candidate entity type. Without one, the field's scope selects its catalog, and an unscoped
 * field can use any entity type.
 */
bool mayExpose(const std::string& engine, std::string_view attribute, std::string_view entity = {})
{
    const auto scope = isRigidField(attribute) ? std::string_view("rigid-body") : entityScope(attribute);
    if (!scope.empty())
    {
        if (!entity.empty() && entity != scope)
        {
            return false;
        }
        entity = scope;
    }
    attribute = operationName(attribute);
    if (attribute == g_kPrimPathsName || attribute == g_kEntityTypesAttribute)
    {
        return true;
    }
    auto& registry = registration::TensorRegistry::getInstance();
    const auto permits = [&](const std::string& name)
    {
        return entity.empty() ? registry.mayExposeAttribute(engine, name) :
                                registry.mayExposeAttribute(engine, std::string(entity), name);
    };
    if (permits(std::string(attribute)))
    {
        return true;
    }
    return endsWith(attribute, g_kShapeSuffix) &&
           permits(std::string(attribute.substr(0, attribute.size() - g_kShapeSuffix.size())));
}

/** @brief Whether an engine's catalogs of an entity scope, or of every scope if it is empty, list an operation. */
bool catalogsListOperation(const std::string& engine, std::string_view scope, std::string_view operation)
{
    if (operation == g_kPrimPathsName || operation == g_kEntityTypesAttribute)
    {
        return true;
    }
    auto& registry = registration::TensorRegistry::getInstance();
    const auto lists = [&](std::string_view name)
    { return registry.listsAttribute(engine, std::string(scope), std::string(name)); };
    return lists(operation) ||
           (endsWith(operation, g_kShapeSuffix) && lists(operation.substr(0, operation.size() - g_kShapeSuffix.size())));
}

/**
 * @brief Whether a catalog of an engine's factories lists a name, as mayExpose() resolves it; a factory without a
 * catalog lists nothing.
 */
bool catalogsList(const std::string& engine, std::string_view attribute)
{
    const auto scope = isRigidField(attribute) ? std::string_view("rigid-body") : entityScope(attribute);
    return catalogsListOperation(engine, scope, operationName(attribute));
}

/**
 * @brief The engines of the physics participants attached to a stage in this process, by the names they registered,
 * which key their catalogs and rules; none without such a participant or a stage.
 */
std::vector<std::string> attachedEngines(std::optional<int64_t> stageId)
{
    return stageId ? manager::details::participantEngines(*stageId) : std::vector<std::string>{};
}

/**
 * @brief The engines whose catalogs, and factories without a catalog, classify names on a stage: those of its attached
 * physics participants (attachedEngines()), which the process-wide active engine may differ from; without one, the
 * single active engine, or without that every registered engine. Each is named as it registered, as the tensor
 * registry keys its catalogs and rules.
 */
std::vector<std::string> catalogEngines(std::vector<std::string> attached)
{
    if (!attached.empty())
    {
        return attached;
    }
    std::optional<std::string> active;
    for (const auto& info : registration::getSimulationInfos())
    {
        if (!info.isActive || info.simulationName.empty())
        {
            continue;
        }
        if (active)
        {
            return registration::TensorRegistry::getInstance().listSimulations();
        }
        active = info.simulationName;
    }
    return active ? std::vector<std::string>{ *active } : registration::TensorRegistry::getInstance().listSimulations();
}

/**
 * @brief Who owns a name that is not engine data by name, as the catalogs of some engines, and their factories without
 * a catalog, classify it (PhysicsContext::classifyField()).
 */
FieldOwner classifyWith(std::string_view attribute, const std::vector<std::string>& engines)
{
    // A name the catalogs of the engines list.
    if (std::any_of(
            engines.begin(), engines.end(), [&](const std::string& engine) { return catalogsList(engine, attribute); }))
    {
        // A catalog's unscoped names, such as `velocities`, are also attributes of USD schemas that physics does not
        // simulate, such as points.
        return entityScope(attribute).empty() ? FieldOwner::eBody : FieldOwner::eEngine;
    }
    return std::any_of(engines.begin(), engines.end(),
                       [&](const std::string& engine) { return mayExpose(engine, attribute); }) ?
               FieldOwner::eUnknown :
               FieldOwner::eStage;
}

// A catalog can rule out a stage-only name without touching a tensor view or waiting for the engine. Unpublished
// topology is never ruled out: whether physics refuses it depends on the articulation views.
bool ruledOutDuringAccess(std::string_view attribute)
{
    const auto engine = getActiveEngine();
    return engine && !isUnpublishedTopology(attribute) && !mayExpose(engine.getValue(), attribute);
}

bool isRegistered(const manager::EntityView& view, const std::string& name, registration::ImplementationKind kind)
{
    const std::vector<std::string> names = view.listImplementations(kind);
    return std::find(names.begin(), names.end(), name) != names.end();
}

bool isOperation(const manager::EntityView& view, const std::string& name)
{
    return isRegistered(view, name, registration::ImplementationKind::eGet) ||
           isRegistered(view, name, registration::ImplementationKind::eSet);
}

/**
 * @brief Whether a view serves a name: its prim paths, an operation shape, an operation or a metadata entry.
 */
bool exposes(const manager::EntityView& view, const std::string& name)
{
    if (name == g_kPrimPathsName || isOperation(view, name))
    {
        return true;
    }
    if (endsWith(name, g_kShapeSuffix) && isOperation(view, name.substr(0, name.size() - g_kShapeSuffix.size())))
    {
        return true;
    }
    return !std::holds_alternative<std::monostate>(view.getMetadata(name));
}

/**
 * @brief Fits values to one row per entity of the shape of one entity's value, as a write operation expects.
 *
 * Values with exactly the expected element count, such as flat values, are reshaped; others are broadcast.
 *
 * @return The fitted values, or @c std::nullopt if the expected shape is not fully known, or the values already have
 *         it or cannot be broadcast to it.
 */
std::optional<array::Array> fitToEntities(const array::Array& values,
                                          int64_t entityCount,
                                          const std::vector<int64_t>& shapeHint)
{
    std::vector<int64_t> target{ entityCount };
    if (!shapeHint.empty())
    {
        target.insert(target.end(), std::next(shapeHint.begin()), shapeHint.end());
    }
    if (std::any_of(target.begin() + 1, target.end(), isUnknownExtent))
    {
        return std::nullopt;
    }
    const array::Shape shape(target);
    if (values.shape() == shape)
    {
        return std::nullopt;
    }
    if (values.size() == shape.size())
    {
        return values.reshape(shape);
    }
    if (values.shape().canBroadcastTo(shape))
    {
        return values.broadcastTo(shape, /*copy=*/true);
    }
    return std::nullopt;
}

/**
 * @brief Runs an entity view call, converting its exceptions into failures.
 */
template <class Operation>
auto callView(Operation&& operation) -> decltype(operation())
{
    try
    {
        return operation();
    }
    catch (const std::invalid_argument& error)
    {
        return makeFailure(StatusCode::eInvalidArgument, error.what());
    }
    catch (const std::out_of_range& error)
    {
        return makeFailure(StatusCode::eNotFound, error.what());
    }
    catch (const std::exception& error)
    {
        return makeFailure(StatusCode::eInternalError, error.what());
    }
}

/**
 * @brief Runs a call on a view that serves the name, converting its exceptions into failures.
 * @details Unlike callView(), an index that the engine finds out of range is an engine failure here, since a missing
 * name has already been ruled out; only the context's own "not found" failures report a missing name.
 */
template <class Operation>
auto callEngine(Operation&& operation) -> decltype(operation())
{
    return callView(
        [&]() -> decltype(operation())
        {
            try
            {
                return operation();
            }
            catch (const std::out_of_range& error)
            {
                return makeFailure(StatusCode::eInternalError, error.what());
            }
        });
}

/**
 * @brief Whether values hold at most one entity's row, which a write repeats for every entity, so their order cannot
 * matter.
 */
bool repeatsOneRow(const array::Array& values, const std::vector<int64_t>& shapeHint)
{
    int64_t row = 1;
    for (size_t axis = 1; axis < shapeHint.size(); ++axis)
    {
        if (isUnknownExtent(shapeHint[axis]))
        {
            return values.size() <= 1;
        }
        row *= shapeHint[axis];
    }
    return static_cast<int64_t>(values.size()) <= row;
}

/**
 * @brief Repeats a row of int64 values @p count times, as an (N, K) array.
 */
array::Array repeatRows(const std::vector<int64_t>& row, int64_t count)
{
    std::vector<int64_t> data;
    data.reserve(row.size() * static_cast<size_t>(count));
    for (int64_t index = 0; index < count; ++index)
    {
        data.insert(data.end(), row.begin(), row.end());
    }
    return array::Array(data).reshape(array::Shape(std::vector<int64_t>{ count, static_cast<int64_t>(row.size()) }));
}

/**
 * @brief Repeats a scalar @p count times, as an (N, 1) array.
 */
template <class Scalar>
array::Array repeatScalar(Scalar value, int64_t count)
{
    return array::Array(std::vector<Scalar>(static_cast<size_t>(count), value))
        .reshape(array::Shape(std::vector<int64_t>{ count, 1 }));
}

/**
 * @brief Converts view metadata to values repeated @p count times, or no value for absent metadata.
 */
std::optional<Values> toValues(const registration::Metadata& metadata, int64_t count)
{
    return std::visit(
        [count](const auto& value) -> std::optional<Values>
        {
            using Type = std::decay_t<decltype(value)>;
            if constexpr (std::is_same_v<Type, std::monostate>)
            {
                return std::nullopt;
            }
            else if constexpr (std::is_same_v<Type, std::string>)
            {
                return Values(Values::StringList(static_cast<size_t>(count), value));
            }
            else if constexpr (std::is_same_v<Type, std::vector<std::string>>)
            {
                return Values(Values::NestedStringList(static_cast<size_t>(count), value));
            }
            else if constexpr (std::is_same_v<Type, std::vector<int64_t>>)
            {
                return Values(repeatRows(value, count));
            }
            else
            {
                return Values(repeatScalar(value, count));
            }
        },
        metadata);
}

/**
 * @brief Whether the calling thread's call scope asks for a read's numbers as CPU copies
 * (`isaacsim::common::exceptions::details::CallScopeReads::snapshot`), which snapshotForCaller() makes.
 */
bool callerSnapshots()
{
    const auto* scope = ::isaacsim::common::exceptions::details::currentCallScope();
    return scope && scope->reads.snapshot;
}

/**
 * @brief Gives a read's numbers as copies on the CPU when the calling thread's call scope asks for a snapshot
 * (callerSnapshots()), as for a server that encodes them once the read returned and the engine moved on; otherwise as
 * read, which owns them on the engine's device.
 * @details The copy completes before it returns, so no device copy is still queued once the engine access ends.
 */
Result<Values> snapshotForCaller(Result<Values> values)
{
    if (!values || !callerSnapshots())
    {
        return values;
    }
    auto& storage = values.getValue().getStorage();
    if (auto* data = std::get_if<array::Array>(&storage))
    {
        *data = data->toDevice(array::Device::Cpu(), /*copy=*/true);
    }
    else if (auto* buffers = std::get_if<Values::ArrayList>(&storage))
    {
        for (auto& buffer : *buffers)
        {
            buffer = buffer.toDevice(array::Device::Cpu(), /*copy=*/true);
        }
    }
    return values;
}

/** @brief A copy of a view's tensor of one row per entity, its rows in the order of @p rows, or as is when empty. */
Result<array::Array> entityRows(const manager::EntityView& view, const array::Array& data, const std::vector<int64_t>& rows)
{
    if (data.ndim() == 0 || data.shape()[0] != view.getEntityCount())
    {
        return makeFailure(StatusCode::eInternalError, "The tensor does not contain one row per entity");
    }
    return rows.empty() ? data.copy() : array::take(data, rows, 0);
}

/**
 * @brief Reads a name that a view serves.
 * @param[in] rows The engine row of each requested path, or an empty vector to keep the engine's order. Only prim paths
 * and single tensors with one leading row per entity can be reordered; other operation values fail with
 * StatusCode::eNotSupported. Shapes and metadata repeat one value for every entity, so their order never changes,
 * but they have one row per requested path, as a repeated path repeats its row.
 * @param[in] snapshot Whether to copy tensors that would otherwise share the engine's buffers, so later engine
 * updates do not change them.
 */
Result<Values> readView(const std::shared_ptr<manager::EntityView>& view,
                        const std::string& name,
                        const std::vector<int64_t>& rows = {},
                        bool snapshot = false)
{
    return callEngine(
        [&]() -> Result<Values>
        {
            const int64_t requested = rows.empty() ? view->getEntityCount() : static_cast<int64_t>(rows.size());
            if (name == g_kPrimPathsName)
            {
                auto resolved = view->getResolvedPrimPaths();
                if (rows.empty())
                {
                    return Values(std::move(resolved));
                }
                Values::StringList ordered;
                ordered.reserve(rows.size());
                for (const int64_t row : rows)
                {
                    ordered.push_back(resolved.at(static_cast<size_t>(row)));
                }
                return Values(std::move(ordered));
            }
            if (endsWith(name, g_kShapeSuffix))
            {
                const std::string operation = name.substr(0, name.size() - g_kShapeSuffix.size());
                for (const auto kind : { registration::ImplementationKind::eGet, registration::ImplementationKind::eSet })
                {
                    if (isRegistered(*view, operation, kind))
                    {
                        const std::vector<int64_t> shapeHint =
                            view->getImplementationSpecification(operation, kind).shapeHint;
                        const std::vector<int64_t> row(
                            shapeHint.empty() ? shapeHint.end() : shapeHint.begin() + 1, shapeHint.end());
                        return Values(repeatRows(row, requested));
                    }
                }
            }
            if (isRegistered(*view, name, registration::ImplementationKind::eGet))
            {
                if (!view->hasImplementation(name, registration::ImplementationKind::eGet))
                {
                    return makeFailure(StatusCode::eNotSupported, "Engine does not support reading '" + name + "'");
                }
                std::optional<array::Array> data;
                try
                {
                    data.emplace(view->getData(name));
                }
                catch (const std::out_of_range& single)
                {
                    // A view does not report whether it registered the operation with one buffer or several, so a
                    // multi-buffer read tells. If it is not one either, the single read failed in the engine.
                    std::optional<Values::ArrayList> buffers;
                    try
                    {
                        buffers.emplace(view->getDataMulti(name));
                    }
                    catch (const std::out_of_range& multiple)
                    {
                        // One of the two failures is the engine's own; the other says the view has no such read.
                        return makeFailure(
                            StatusCode::eInternalError, std::string(single.what()) + "; " + multiple.what());
                    }
                    // Multi-buffer buffers need not have one row per entity.
                    if (!rows.empty())
                    {
                        return makeUnorderedFailure(name);
                    }
                    if (snapshot)
                    {
                        for (auto& buffer : *buffers)
                        {
                            buffer = buffer.copy();
                        }
                    }
                    return Values(std::move(*buffers));
                }
                if (rows.empty())
                {
                    return Values(snapshot ? data->copy() : std::move(*data));
                }
                // A path listed more than once repeats a row, so the request can have more rows than the view.
                const auto count = view->getEntityCount();
                if (!hasEntityRows(view->getImplementationSpecification(name, registration::ImplementationKind::eGet),
                                   count,
                                   /*fixed=*/false) ||
                    data->ndim() == 0 || data->shape()[0] != count)
                {
                    return makeUnorderedFailure(name);
                }
                return Values(array::take(*data, rows, 0));
            }
            if (auto metadata = toValues(view->getMetadata(name), requested))
            {
                return std::move(*metadata);
            }
            if (isRegistered(*view, name, registration::ImplementationKind::eSet))
            {
                return makeFailure(StatusCode::eInvalidArgument, "Attribute is write-only: '" + name + "'");
            }
            return makeFailure(StatusCode::eNotFound, "Attribute not found: '" + name + "'");
        });
}

} // namespace

class PhysicsContext::Impl
{
public:
    /**
     * @brief Cached entity types, entity views, and the view that serves an attribute.
     * @details Entity types are keyed by engine and exact path list. Entity views are keyed by engine, entity type,
     * and exact path list. An attribute view is the first view that served that name for the same engine and paths,
     * and it is kept until the simulation is initialized or invalidated. Shared with the lifecycle callbacks, which
     * outlive neither the cache nor the subscription.
     */
    struct Cache
    {
        std::mutex mutex;
        std::map<std::tuple<std::string, std::vector<std::string>>, std::vector<std::string>> entityTypes;
        std::map<std::tuple<std::string, std::string, std::vector<std::string>>, std::shared_ptr<manager::EntityView>> views;
        std::map<std::tuple<std::string, std::vector<std::string>, std::string>,
                 std::pair<std::shared_ptr<manager::EntityView>, std::string>>
            attributeViews;

        /**
         * @brief Request-order rows of each view, keyed by the view, which also guards against a reused address.
         */
        std::map<const manager::EntityView*, std::pair<std::weak_ptr<manager::EntityView>, std::vector<int64_t>>> rows;

        /**
         * @brief Number of times the cache was cleared, to detect a transition while an entry is being created.
         */
        uint64_t generation = 0;

        /**
         * @brief The caches of writes bound to a simulation (EngineProvider), by simulation identifier, apart from the
         * entries of the selected engine.
         */
        std::map<uint64_t, std::shared_ptr<Cache>> bound;

        void clear()
        {
            // The views are destroyed after unlocking: a Python view's finalizer may call a context, which waits for
            // the engine, whose holder may wait for this mutex.
            decltype(views) droppedViews;
            decltype(attributeViews) droppedAttributeViews;
            decltype(bound) droppedBound;
            {
                std::lock_guard<std::mutex> lock(mutex);
                entityTypes.clear();
                droppedViews.swap(views);
                droppedAttributeViews.swap(attributeViews);
                droppedBound.swap(bound);
                rows.clear();
                ++generation;
            }
            // A bound call in progress still holds its cache; clearing it makes the call's new entries stale too.
            for (auto& [simulation, dropped] : droppedBound)
            {
                dropped->clear();
            }
        }
    };

    Impl() : cache(std::make_shared<Cache>())
    {
        // Engine views do not survive a new or invalidated simulation, so drop them on both events.
        const std::weak_ptr<Cache> weakCache = cache;
        const auto clear = [weakCache](const manager::SimulationEventPayload&)
        {
            if (auto strongCache = weakCache.lock())
            {
                strongCache->clear();
            }
        };
        auto& physicsManager = manager::PhysicsManager::getInstance();
        for (const auto event : { manager::PhysicsEvent::ePhysicsInitialized, manager::PhysicsEvent::ePhysicsInvalidated })
        {
            if (const size_t callbackId = physicsManager.registerCallback(clear, event))
            {
                callbackIds.push_back(callbackId);
            }
        }
    }

    ~Impl()
    {
        auto& physicsManager = manager::PhysicsManager::getInstance();
        for (const size_t callbackId : callbackIds)
        {
            physicsManager.deregisterCallback(callbackId);
        }
    }

    /**
     * @brief Gets the cached entity types able to wrap a selection for the active engine, resolving them on first use.
     *
     * @return The entity types, in the engine's order, or StatusCode::eNotFound if the engine has no entity-type
     * resolver.
     */
    Result<std::vector<std::string>> getEntityTypes(const std::string& engine, const std::vector<std::string>& paths) const
    {
        return _getCached(
            &Cache::entityTypes, std::make_tuple(engine, paths),
            [&]() -> Result<std::vector<std::string>>
            {
                try
                {
                    return g_provider ? registration::TensorRegistry::getInstance().resolveEntityTypes(
                                            registration::SimulationId(g_provider->simulationId), paths) :
                                        manager::PhysicsManager::getInstance().resolveEntityTypes(engine, paths);
                }
                catch (const registration::UnscopedSimulationError& error)
                {
                    return makeFailure(StatusCode::eNotSupported, error.what());
                }
                catch (const std::out_of_range&)
                {
                    return makeFailure(StatusCode::eNotFound, "Engine '" + engine + "' has no entity-type resolver");
                }
                catch (const std::invalid_argument& error)
                {
                    return makeFailure(StatusCode::eInvalidArgument,
                                       "Failed to resolve the entity types: " + std::string(error.what()));
                }
                catch (const std::exception& error)
                {
                    return makeFailure(
                        StatusCode::eInternalError, "Failed to resolve the entity types: " + std::string(error.what()));
                }
            });
    }

    /**
     * @brief Gets the cached entity view of a selection, creating it on first use.
     *
     * @return The view, or StatusCode::eNotFound if the engine has no factory for the entity type.
     */
    Result<std::shared_ptr<manager::EntityView>> getView(const std::string& engine,
                                                         const std::string& entity,
                                                         const std::vector<std::string>& paths) const
    {
        return _getCached(
            &Cache::views, std::make_tuple(engine, entity, paths),
            [&]() -> Result<std::shared_ptr<manager::EntityView>>
            {
                // Checked up front, so that a std::out_of_range thrown by the factory is an engine failure.
                if (!registration::TensorRegistry::getInstance().hasEntity(engine, entity))
                {
                    return makeFailure(
                        StatusCode::eNotFound, "Engine '" + engine + "' has no entity type '" + entity + "'");
                }
                std::shared_ptr<manager::EntityView> view;
                try
                {
                    if (!g_provider)
                    {
                        view = manager::PhysicsManager::getInstance().createEntity(engine, entity, paths);
                    }
                    else if (const auto created = registration::TensorRegistry::getInstance().createEntity(
                                 registration::SimulationId(g_provider->simulationId), entity, paths))
                    {
                        view = std::dynamic_pointer_cast<manager::EntityView>(created);
                        if (!view)
                        {
                            return makeFailure(StatusCode::eInternalError,
                                               "The '" + entity + "' factory returned a view that is not an EntityView");
                        }
                    }
                }
                catch (const registration::UnscopedSimulationError& error)
                {
                    return makeFailure(StatusCode::eNotSupported, error.what());
                }
                catch (const std::invalid_argument& error)
                {
                    return makeFailure(StatusCode::eInvalidArgument, "Failed to create the '" + entity +
                                                                         "' entity view: " + std::string(error.what()));
                }
                catch (const std::exception& error)
                {
                    return makeFailure(StatusCode::eInternalError, "Failed to create the '" + entity +
                                                                       "' entity view: " + std::string(error.what()));
                }
                if (!view)
                {
                    return makeFailure(StatusCode::eInternalError,
                                       "Engine '" + engine + "' did not create a '" + entity + "' entity view");
                }
                return view;
            });
    }

    /**
     * @brief Gets the entity view that serves a name for a selection, with the active engine.
     * @details The entity types that can wrap the selection are tried in the engine's order, and the first whose view
     * exposes the name serves it. A type the engine has no factory for is skipped.
     *
     * @return The view, StatusCode::ePreconditionFailed unless exactly one engine is active and it simulates the
     * context's stage (activeEngine()),
     * StatusCode::eInvalidArgument for empty paths, StatusCode::eNotFound if no view exposes the name, or the failure
     * of resolving the types or creating a view.
     */
    Result<std::shared_ptr<manager::EntityView>> findView(const std::vector<std::string>& paths,
                                                          const std::string& attribute,
                                                          std::string* selectedType = nullptr) const
    {
        auto engine = requireEngine(paths);
        if (!engine)
        {
            return Unexpected(std::move(engine.getError()));
        }
        return findView(engine.getValue(), paths, attribute, selectedType);
    }

    Result<std::shared_ptr<manager::EntityView>> findView(const std::string& engine,
                                                          const std::vector<std::string>& paths,
                                                          const std::string& attribute,
                                                          std::string* selectedType = nullptr) const
    {
        // The entity-type walk and the registration scan repeat for every access to the same attribute. The view that
        // served it, and its entity type, stay cached with the other entries.
        auto found = _getCached(
            &Cache::attributeViews, std::make_tuple(engine, paths, attribute),
            [&]() -> Result<std::pair<std::shared_ptr<manager::EntityView>, std::string>>
            {
                const std::string name(operationName(attribute));
                auto entityTypes = getEntityTypes(engine, paths);
                if (!entityTypes)
                {
                    return Unexpected(std::move(entityTypes.getError()));
                }
                for (const std::string& entity : entityTypes.getValue())
                {
                    // A catalog covers every selection of its entity type, so a type it rules out needs no view.
                    if (!mayExpose(engine, attribute, entity))
                    {
                        continue;
                    }
                    auto view = getView(engine, entity, paths);
                    if (!view)
                    {
                        if (view.getError().code == StatusCode::eNotFound)
                        {
                            continue;
                        }
                        return Unexpected(std::move(view.getError()));
                    }
                    // A USD schema name that physics maps to an engine operation is served only by an implementation:
                    // an engine that registers the operation as unsupported leaves the stage attribute to the stage.
                    auto exposed = callView(
                        [&]() -> Result<bool>
                        {
                            return exposes(*view.getValue(), name) &&
                                   (!isRigidField(attribute) ||
                                    view.getValue()->hasImplementation(name, registration::ImplementationKind::eGet) ||
                                    view.getValue()->hasImplementation(name, registration::ImplementationKind::eSet));
                        });
                    if (!exposed)
                    {
                        return Unexpected(std::move(exposed.getError()));
                    }
                    if (exposed.getValue())
                    {
                        return std::make_pair(std::move(view).getValue(), entity);
                    }
                }
                return makeFailure(StatusCode::eNotFound, "Attribute not found: '" + name + "'");
            });
        if (!found)
        {
            return Unexpected(std::move(found.getError()));
        }
        auto& [view, entity] = found.getValue();
        if (selectedType)
        {
            *selectedType = entity;
        }
        return std::move(view);
    }

    Result<void> cacheTypesByPath(const std::string& engine, const std::vector<std::string>& paths) const
    {
        std::vector<std::string> missing;
        uint64_t generation;
        {
            std::lock_guard lock(activeCache()->mutex);
            generation = activeCache()->generation;
            std::unordered_set<std::string_view> unique;
            for (const auto& path : paths)
            {
                if (unique.emplace(path).second &&
                    !activeCache()->entityTypes.count(std::make_tuple(engine, std::vector<std::string>{ path })))
                {
                    missing.push_back(path);
                }
            }
        }
        if (missing.size() < 2)
        {
            return {};
        }
        return callView(
            [&]() -> Result<void>
            {
                auto& registry = registration::TensorRegistry::getInstance();
                auto types = g_provider ? registry.resolveEntityTypesByPath(
                                              registration::SimulationId(g_provider->simulationId), missing) :
                                          registry.resolveEntityTypesByPath(engine, missing);
                if (types)
                {
                    std::lock_guard lock(activeCache()->mutex);
                    if (generation == activeCache()->generation)
                    {
                        for (size_t i = 0; i < missing.size(); ++i)
                        {
                            activeCache()->entityTypes.emplace(
                                std::make_tuple(engine, std::vector<std::string>{ missing[i] }), std::move((*types)[i]));
                        }
                    }
                }
                return {};
            });
    }

    Result<bool> coversAttribute(const std::vector<std::string>& paths, const std::string& attribute, bool any = false) const
    {
        auto engine = requireEngine(paths);
        if (!engine)
        {
            return Unexpected(std::move(engine.getError()));
        }
        if (!mayExpose(engine.getValue(), attribute))
        {
            return false;
        }
        if (attribute == g_kEntityTypesAttribute)
        {
            return true;
        }
        const auto claimed = [&](const std::vector<std::string>& selected) -> Result<bool>
        {
            auto found = findView(engine.getValue(), selected, attribute);
            if (!found)
            {
                return found.getError().code == StatusCode::eNotFound ? Result<bool>(false) :
                                                                        Unexpected(std::move(found.getError()));
            }
            // A view that serves the name but does not match its rows to the paths still owns them: single calls use
            // the engine's order. Only a path the view does not serve leaves the selection unclaimed.
            auto rows = callEngine([&] { return viewRows(found.getValue(), selected); });
            if (rows || rows.getError().code == StatusCode::eNotSupported)
            {
                return true;
            }
            if (interfaces::details::isAbsent(rows.getError()))
            {
                return false;
            }
            return owned(std::move(rows.getError()));
        };
        if (!any)
        {
            auto group = claimed(paths);
            if (!group || group.getValue() || paths.size() == 1)
            {
                return group;
            }
        }
        auto cached = cacheTypesByPath(engine.getValue(), paths);
        if (!cached)
        {
            return Unexpected(std::move(cached.getError()));
        }
        std::optional<bool> first;
        for (const auto& path : paths)
        {
            auto one = claimed({ path });
            if (!one || (any && one.getValue()))
            {
                return one;
            }
            if (first && *first != one.getValue())
            {
                return makeFailure(
                    StatusCode::eNotSupported, "Physics supplies only part of the selection for '" + attribute + "'");
            }
            first = one.getValue();
        }
        return first.value_or(false);
    }

    /**
     * @brief Refuses articulation topology that the engine does not publish, for an articulation it simulates.
     * @details The stage would answer in its own order rather than the engine's order of names and DOF columns, so the
     * refusal carries the physics-owned detail. A selection without a simulated articulation is left to the caller.
     */
    Result<void> refuseUnpublishedTopology(const std::vector<std::string>& paths, std::string_view attribute) const
    {
        auto simulated = coversAttribute(paths, "articulation:" + std::string(g_kPrimPathsName), /*any=*/true);
        if (!simulated)
        {
            return isPhysicsOwned(simulated.getError()) ? Result<void>(Unexpected(std::move(simulated.getError()))) :
                                                          Result<void>{};
        }
        if (!simulated.getValue())
        {
            return {};
        }
        return owned(readFormRefusal("The physics engine does not publish '" + std::string(attribute) +
                                     "' in its articulation order; read it before the simulation starts"));
    }

    template <class T>
    Result<T> keepSelectedFailure(Result<T> result,
                                  const std::vector<std::string>& paths,
                                  const std::string& attribute,
                                  bool claimed = false) const
    {
        if (!result && !claimed && !isPhysicsOwned(result.getError()) && paths.size() > 1 &&
            (interfaces::details::isAbsent(result.getError()) || result.getError().code == StatusCode::eNotFound))
        {
            // A failed aggregate selection may still include live bodies. A whole-selection stage fallback
            // would either return stale values for those bodies or write their stage attributes.
            auto any = coversAttribute(paths, attribute, true);
            if (!any)
            {
                return Unexpected(std::move(any.getError()));
            }
            claimed = any.getValue();
        }
        if (!result && claimed)
        {
            return owned(std::move(result.getError()));
        }
        return result;
    }

    Result<std::vector<std::string>> rigidPaths(const std::vector<std::string>& paths, const std::string& attribute) const
    {
        if (paths.empty())
        {
            return makeEmptyPathsFailure();
        }
        if (areLiteralPaths(paths))
        {
            return paths;
        }
        auto view = findView(paths, attribute);
        if (!view)
        {
            return Unexpected(std::move(view.getError()));
        }
        return callView(
            [&]() -> Result<std::vector<std::string>>
            {
                auto resolved = view.getValue()->getResolvedPrimPaths();
                if (resolved.empty())
                {
                    return makeFailure(StatusCode::eNotFound, "The selection contains no rigid bodies");
                }
                return resolved;
            });
    }

    /**
     * @brief Reads one numeric column of a selection in the order of its paths.
     * @param[in,out] velocities The packed velocities, read once for both velocity components.
     * @param[in] order Whether the rows may follow the engine's order where the view does not match them to the paths.
     * @param[out] claimed Set when the view matches every path to a row.
     * @return The column, an empty value that asks the caller to read each entity separately to recover its true
     * shape, or the failure. Failures after a view serves the name carry the physics-owned detail, except absences.
     */
    Result<std::optional<array::Array>> readColumn(const std::vector<std::string>& paths,
                                                   const std::string& attribute,
                                                   std::optional<array::Array>& velocities,
                                                   RowOrder order = RowOrder::eRequested,
                                                   bool* claimed = nullptr) const
    {
        if (isMasked(attribute))
        {
            return Unexpected(readFormRefusal("A masked update is write-only"));
        }
        if (attribute == g_kPrimTypeAttribute || attribute == g_kEntityTypesAttribute || attribute == g_kPrimPathsName)
        {
            return Unexpected(readFormRefusal("Attribute tables cannot hold '" + attribute + "'"));
        }
        const bool component = isVelocity(attribute);
        if (!component || !velocities)
        {
            auto view = findView(paths, attribute);
            if (!view)
            {
                if (view.getError().code == StatusCode::eNotFound)
                {
                    return Unexpected(interfaces::details::makeAbsent(
                        paths.front(), interfaces::details::Absence::eAttribute, view.getError().message));
                }
                return Unexpected(std::move(view.getError()));
            }
            auto column = callEngine(
                [&]() -> Result<std::optional<array::Array>>
                {
                    const std::string name(operationName(attribute));
                    if (paths.size() > 1 && !isRigidField(attribute))
                    {
                        const auto operation =
                            endsWith(name, g_kShapeSuffix) ? name.substr(0, name.size() - g_kShapeSuffix.size()) : name;
                        if (!isRegistered(*view.getValue(), operation, registration::ImplementationKind::eGet) ||
                            !view.getValue()
                                 ->getImplementationSpecification(operation, registration::ImplementationKind::eGet)
                                 .hasUniformRows)
                        {
                            return std::optional<array::Array>{};
                        }
                    }
                    auto rows = callRows(view.getValue(), paths, order);
                    if (!rows)
                    {
                        return Unexpected(std::move(rows.getError()));
                    }
                    if (claimed)
                    {
                        *claimed = true;
                    }
                    auto values = readView(view.getValue(), name);
                    if (!values)
                    {
                        return Unexpected(std::move(values.getError()));
                    }
                    const auto* data = std::get_if<array::Array>(&values.getValue().getStorage());
                    if (!data)
                    {
                        return Unexpected(
                            readFormRefusal("Attribute tables require a single tensor for '" + attribute + "'"));
                    }
                    auto taken = entityRows(*view.getValue(), *data, rows.getValue());
                    if (!taken)
                    {
                        return Unexpected(std::move(taken.getError()));
                    }
                    auto ordered = std::move(taken).getValue();
                    if (!component && isRigidField(attribute))
                    {
                        // Rigid-body scalar fields use a single column. Engine flags are stored as bytes.
                        ordered = ordered.reshape(array::Shape({ static_cast<int64_t>(paths.size()), int64_t{ 1 } }));
                        if (attribute == "physics:rigidBodyEnabled")
                        {
                            ordered = array::logicalNot(ordered);
                        }
                        else if (attribute == "physxRigidBody:disableGravity")
                        {
                            ordered = ordered.toDtype(array::Dtype::Bool());
                        }
                    }
                    return std::optional<array::Array>(std::move(ordered));
                });
            // The view serves the name, so its failures belong to physics rather than to a stage fallback.
            if (!column || !column.getValue() || !component)
            {
                return ownedUnlessMissing(std::move(column));
            }
            velocities = std::move(*column.getValue());
        }
        return ownedUnlessMissing(
            callEngine([&]() -> Result<std::optional<array::Array>>
                       { return std::optional<array::Array>(velocityValues(*velocities, attribute)); }));
    }

    Result<std::vector<std::optional<array::Array>>> readRows(const std::vector<std::string>& paths,
                                                              const std::string& attribute,
                                                              std::vector<std::optional<array::Array>>& velocities) const
    {
        auto engine = activeEngine();
        if (!engine)
        {
            return Unexpected(std::move(engine.getError()));
        }
        auto cached = cacheTypesByPath(engine.getValue(), paths);
        if (!cached)
        {
            return Unexpected(std::move(cached.getError()));
        }
        velocities.resize(paths.size());
        std::vector<std::optional<array::Array>> rows(paths.size());
        for (size_t index = 0; index < paths.size(); ++index)
        {
            auto value = readColumn({ paths[index] }, attribute, velocities[index]);
            if (value)
            {
                rows[index] = tableRow(*value.getValue(), 0);
            }
            else if (!interfaces::details::isAbsent(value.getError()))
            {
                return Unexpected(std::move(value.getError()));
            }
        }
        return rows;
    }

    /**
     * @brief Gets the engine row of each path a view was created with, or an empty vector if they are in order.
     * @details Only a successful mapping is cached with the view, so the context never holds a view to a failure that
     * its engine might later resolve; a view whose rows the engine does not identify keeps failing.
     * @param[in] paths The paths the view was created with, as every view is cached by its exact path list.
     * @return The rows, the absence of a path the view does not serve, or StatusCode::eNotSupported if the view does
     * not identify one row per path.
     */
    Result<std::vector<int64_t>> viewRows(const std::shared_ptr<manager::EntityView>& view,
                                          const std::vector<std::string>& paths) const
    {
        uint64_t generation;
        {
            std::lock_guard lock(activeCache()->mutex);
            if (const auto found = activeCache()->rows.find(view.get());
                found != activeCache()->rows.end() && found->second.first.lock() == view)
            {
                return found->second.second;
            }
            generation = activeCache()->generation;
        }
        auto rows = engineRows(*view, paths);
        if (!rows)
        {
            return rows;
        }
        std::lock_guard lock(activeCache()->mutex);
        if (generation == activeCache()->generation)
        {
            // Drop the rows of views that no longer exist, such as one created across a simulation transition.
            for (auto entry = activeCache()->rows.begin(); entry != activeCache()->rows.end();)
            {
                entry = entry->second.first.expired() ? activeCache()->rows.erase(entry) : std::next(entry);
            }
            activeCache()->rows[view.get()] = { view, rows.getValue() };
        }
        return rows;
    }

    /**
     * @brief Gets the rows of a call's paths in its view: those of viewRows(), or the engine's order for patterns.
     * @details Where the view has one row per path but the engine does not identify them by prim path, a call whose
     * values cannot be misplaced, as RowOrder::eAny says, uses the engine's order too.
     * An absent path is never ignored.
     */
    Result<std::vector<int64_t>> callRows(const std::shared_ptr<manager::EntityView>& view,
                                          const std::vector<std::string>& paths,
                                          RowOrder order) const
    {
        if (!areLiteralPaths(paths))
        {
            return std::vector<int64_t>{};
        }
        auto rows = viewRows(view, paths);
        if (!rows && order == RowOrder::eAny && !interfaces::details::isAbsent(rows.getError()) &&
            view->getEntityCount() == static_cast<int64_t>(paths.size()))
        {
            return std::vector<int64_t>{};
        }
        return rows;
    }

    /**
     * @brief Gets the name of the only active engine, while it simulates this context's stage.
     * @return The name; or, as without an active engine, StatusCode::ePreconditionFailed when no engine or several are
     * active, or the engine is attached to another stage, whose prims may share this stage's paths, or cannot tell its
     * stage. An engine that reports no stage, as 0, is used.
     */
    Result<std::string> activeEngine() const
    {
        auto engine = getActiveEngine();
        // A bound call uses its simulation, which the run's physics attached to this stage.
        if (!engine || !stageId || g_provider)
        {
            return engine;
        }
        int64_t attached = 0;
        try
        {
            attached = manager::getAttachedStage();
        }
        catch (const std::exception& error)
        {
            return makeFailure(StatusCode::ePreconditionFailed,
                               std::string("The active physics engine's stage is unknown: ") + error.what());
        }
        if (attached != 0 && attached != *stageId)
        {
            return makeFailure(StatusCode::ePreconditionFailed, "The active physics engine simulates stage " +
                                                                    std::to_string(attached) + ", not stage " +
                                                                    std::to_string(*stageId));
        }
        return engine;
    }

    /**
     * @brief Gets the failure of a call that finds the engine busy without waiting for it: activeEngine()'s refusal for
     * a context over a stage that the engine does not simulate, since such a context does not use the engine, or else
     * success, and the call waits, or reports a call from an engine callback busy.
     */
    Result<void> refuseWhileBusy() const
    {
        if (stageId)
        {
            if (auto engine = activeEngine(); !engine)
            {
                return Unexpected(std::move(engine.getError()));
            }
        }
        return {};
    }

    /**
     * @brief Gets the name of the active engine as activeEngine() does, after checking that a selection lists paths.
     */
    Result<std::string> requireEngine(const std::vector<std::string>& paths) const
    {
        auto engine = activeEngine();
        if (engine && paths.empty())
        {
            return makeEmptyPathsFailure();
        }
        return engine;
    }

    /**
     * @brief The cache of the calling thread's call: that of the simulation a bound call uses, or the selected
     * engine's.
     */
    Cache* activeCache() const
    {
        return g_provider && s_boundOwner == this ? s_boundCache.get() : cache.get();
    }

    /** @brief Gets the cache of a bound simulation, creating it on first use. */
    std::shared_ptr<Cache> boundCache(uint64_t simulationId) const
    {
        std::lock_guard lock(cache->mutex);
        auto& bound = cache->bound[simulationId];
        if (!bound)
        {
            bound = std::make_shared<Cache>();
        }
        return bound;
    }

    /** @brief The cache of the bound call of this thread (activeCache()), and the context it belongs to. */
    static thread_local std::shared_ptr<Cache> s_boundCache;
    static thread_local const Impl* s_boundOwner;

    /**
     * @brief Binds the calling thread's call of a context to a simulation (EngineProvider) for the scope's life: the
     * engine name, the views, the types and the caches come from that simulation. A nested scope, such as a resolver's
     * own write, restores the outer binding when it ends.
     */
    class ProviderScope
    {
    public:
        ProviderScope(const Impl& impl, const EngineProvider& provider)
            : m_cache(std::move(s_boundCache)), m_owner(s_boundOwner), m_provider(g_provider)
        {
            s_boundCache = impl.boundCache(provider.simulationId);
            s_boundOwner = &impl;
            g_provider = &provider;
        }
        ~ProviderScope()
        {
            g_provider = m_provider;
            s_boundOwner = m_owner;
            // Swapped last: the released cache may hold the last views of a cleared cache.
            std::swap(s_boundCache, m_cache);
        }
        ProviderScope(const ProviderScope&) = delete;
        ProviderScope& operator=(const ProviderScope&) = delete;

    private:
        std::shared_ptr<Cache> m_cache;
        const Impl* m_owner;
        const EngineProvider* m_provider;
    };

    std::shared_ptr<Cache> cache;
    std::vector<size_t> callbackIds;
    /** @brief Stage whose engine the context uses, or no value to use the active engine whatever its stage. */
    std::optional<int64_t> stageId;

private:
    /**
     * @brief Gets a cache entry, creating it on first use.
     * @details The entry is created outside the lock, since engine resolvers and factories may be slow and may trigger
     * lifecycle events. A failed creation is not cached.
     */
    template <class Value, class Key, class Create>
    Result<Value> _getCached(std::map<Key, Value> Cache::*entries, Key key, Create&& create) const
    {
        uint64_t generation;
        {
            std::lock_guard<std::mutex> lock(activeCache()->mutex);
            const auto& map = (*activeCache()).*entries;
            if (auto iterator = map.find(key); iterator != map.end())
            {
                return iterator->second;
            }
            generation = activeCache()->generation;
        }
        Result<Value> created = create();
        if (!created)
        {
            return created;
        }
        std::lock_guard<std::mutex> lock(activeCache()->mutex);
        if (activeCache()->generation != generation)
        {
            // The simulation was initialized or invalidated meanwhile, so the entry may be stale: use it for this
            // access only, and let the next one create a fresh entry.
            return created;
        }
        // A concurrent access to the same key may have won; use its entry.
        return ((*activeCache()).*entries).emplace(std::move(key), std::move(created).getValue()).first->second;
    }
};

thread_local std::shared_ptr<PhysicsContext::Impl::Cache> PhysicsContext::Impl::s_boundCache;
thread_local const PhysicsContext::Impl* PhysicsContext::Impl::s_boundOwner = nullptr;

PhysicsContext::PhysicsContext() : m_impl(std::make_unique<Impl>())
{
}

PhysicsContext::PhysicsContext(int64_t stageId) : PhysicsContext()
{
    m_impl->stageId = stageId;
}

PhysicsContext::~PhysicsContext() = default;

std::shared_ptr<PhysicsContext> makePhysicsContext()
{
    return std::make_shared<PhysicsContext>();
}

std::shared_ptr<PhysicsContext> makePhysicsContext(int64_t stageId)
{
    return std::make_shared<PhysicsContext>(stageId);
}

Result<Values> PhysicsContext::read(const interfaces::Query& query,
                                    std::string_view attribute,
                                    std::optional<interfaces::Timestamp> time) const
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.context.physics");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "PhysicsContext.read");

    auto selected = interfaces::details::QueryAccess::requirePathList(query);
    if (!selected)
    {
        return Unexpected(selected.getError());
    }
    const std::vector<std::string>& paths = selected.getValue();
    const auto timeFailure = []
    { return makeFailure(StatusCode::eNotSupported, "Reading at an explicit time is not supported"); };
    // Unpublished topology is refused for a simulated articulation at any time, so a caller never takes the stage's
    // order for it.
    if (time && !isUnpublishedTopology(attribute))
    {
        return timeFailure();
    }
    if (attribute == g_kPrimTypeAttribute || isMasked(attribute))
    {
        // The prim-type result and the refusal of write-only masks need no engine access.
        return _read(paths, attribute);
    }
    EngineAccess access([this] { return m_impl->refuseWhileBusy(); });
    if (!access.acquired())
    {
        if (const auto& refused = access.refusal(); !refused)
        {
            return Unexpected(refused.getError());
        }
        if (ruledOutDuringAccess(attribute))
        {
            return Unexpected(interfaces::details::makeAbsent(paths.empty() ? std::string() : paths.front(),
                                                              interfaces::details::Absence::eAttribute,
                                                              "No physics factory exposes this attribute"));
        }
        return EngineAccess::busy();
    }
    if (time)
    {
        auto refused = m_impl->refuseUnpublishedTopology(paths, attribute);
        return refused ? timeFailure() : Unexpected(std::move(refused.getError()));
    }
    // A caller that encodes the values later gets a copy that completes while the engine access is held, so no device
    // buffer outlives it and no other data call changes the values during the copy.
    return snapshotForCaller(_read(paths, attribute));
}

bool details::servesNoneOf(const PhysicsContext& context,
                           const std::vector<std::string>& paths,
                           const std::vector<std::string>& attributes)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.context.physics");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "PhysicsContext.servesNoneOf");
    // Names that read() answers without a view, or whose answer depends on more than the selection's entity types.
    const auto special = [](std::string_view attribute)
    {
        return attribute == g_kPrimTypeAttribute || attribute == g_kEntityTypesAttribute || isMasked(attribute) ||
               isRigidField(attribute) || isUnpublishedTopology(attribute);
    };
    if (paths.empty() || std::any_of(attributes.begin(), attributes.end(), special))
    {
        return false;
    }
    const auto& impl = *context.m_impl;
    EngineAccess access([&impl] { return impl.refuseWhileBusy(); });
    if (!access.acquired())
    {
        // As read() without the engine: a context over a stage the engine does not simulate falls back, and so does a
        // name the active engine's catalogs rule out; physics reports any other name busy.
        if (!access.refusal())
        {
            return true;
        }
        return std::all_of(attributes.begin(), attributes.end(),
                           [](const std::string& attribute) { return ruledOutDuringAccess(attribute); });
    }
    // Without an engine active on the context's stage, read() fails its precondition, which falls back.
    auto engine = impl.requireEngine(paths);
    if (!engine)
    {
        return true;
    }
    const auto& name = engine.getValue();
    // read() tries a scoped name prim by prim when the selection has no view for it, with each prim's own entity types.
    if (std::any_of(attributes.begin(), attributes.end(),
                    [&](const std::string& attribute)
                    { return !entityScope(attribute).empty() && mayExpose(name, attribute); }))
    {
        return false;
    }
    // read() serves a name from the view that first served it until a simulation event drops the context's views, also
    // after its factory's catalog stopped listing the name. A read of the selection uses the view of its paths, and one
    // of a prim of it alone, as a table reads prims that fail together, the view of that prim. Without cached views,
    // as while nothing has been read from physics, there is nothing to probe.
    bool cachedViews = false;
    {
        std::lock_guard<std::mutex> lock(impl.cache->mutex);
        cachedViews = !impl.cache->attributeViews.empty();
    }
    if (cachedViews)
    {
        auto selection = std::make_tuple(name, paths, std::string());
        auto single = std::make_tuple(name, std::vector<std::string>(1), std::string());
        std::lock_guard<std::mutex> lock(impl.cache->mutex);
        const auto& views = impl.cache->attributeViews;
        for (const auto& attribute : attributes)
        {
            std::get<2>(selection) = attribute;
            std::get<2>(single) = attribute;
            if (views.count(selection))
            {
                return false;
            }
            for (size_t index = 0; paths.size() > 1 && index < paths.size(); ++index)
            {
                std::get<1>(single).front() = paths[index];
                if (views.count(single))
                {
                    return false;
                }
            }
        }
    }
    // The resolution read() makes first, which the context caches; an engine without a resolver serves no name.
    auto entityTypes = impl.getEntityTypes(name, paths);
    if (!entityTypes)
    {
        return entityTypes.getError().code == StatusCode::eNotFound;
    }
    const auto& types = entityTypes.getValue();
    return std::none_of(attributes.begin(), attributes.end(),
                        [&](const std::string& attribute)
                        {
                            return std::any_of(types.begin(), types.end(),
                                               [&](const std::string& entity)
                                               { return mayExpose(name, attribute, entity); });
                        });
}

struct PhysicsContext::BatchRead
{
    /** @brief Packed rigid-body velocities, read by the first velocity component and reused by the other. */
    std::optional<array::Array> velocities;
};

Result<Values> PhysicsContext::_read(const std::vector<std::string>& paths, std::string_view attribute, BatchRead* batch) const
{
    if (isMasked(attribute))
    {
        return Unexpected(readFormRefusal("A masked update is write-only"));
    }
    if (attribute == g_kPrimTypeAttribute)
    {
        // Prim types are unknown to the engine; an empty name reports each path as an existing prim.
        if (paths.empty())
        {
            return makeEmptyPathsFailure();
        }
        return Values(Values::StringList(paths.size()));
    }
    // An attribute the engine does not have is absent from every listed prim: the path-list read fails as absent,
    // which is INVALID_ARGUMENT, naming the first prim.
    const auto absent = [&](const Status& status) -> Result<Values>
    {
        return Unexpected(interfaces::details::makeAbsent(
            paths.empty() ? std::string() : paths.front(), interfaces::details::Absence::eAttribute, status.message));
    };
    const auto absentIfNotFound = [&](Status&& status) -> Result<Values>
    { return status.code == StatusCode::eNotFound ? absent(status) : Unexpected(std::move(status)); };
    if (attribute == g_kEntityTypesAttribute)
    {
        auto engine = m_impl->requireEngine(paths);
        if (!engine)
        {
            return Unexpected(std::move(engine.getError()));
        }
        auto entityTypes = m_impl->getEntityTypes(engine.getValue(), paths);
        if (!entityTypes)
        {
            return absentIfNotFound(std::move(entityTypes.getError()));
        }
        return Values(Values::NestedStringList(paths.size(), entityTypes.getValue()));
    }
    if (isUnpublishedTopology(attribute))
    {
        if (paths.empty())
        {
            return makeEmptyPathsFailure();
        }
        if (auto refused = m_impl->refuseUnpublishedTopology(paths, attribute); !refused)
        {
            return Unexpected(std::move(refused.getError()));
        }
    }
    const std::string name(attribute);
    if (isRigidField(attribute))
    {
        auto selectedBodies = m_impl->rigidPaths(paths, name);
        if (!selectedBodies)
        {
            return absentIfNotFound(std::move(selectedBodies.getError()));
        }
        bool claimed = false;
        auto result = callEngine(
            [&]() -> Result<Values>
            {
                std::optional<array::Array> unshared;
                auto& packed = batch ? batch->velocities : unshared;
                std::vector<std::string> distinct;
                const auto& selected = selectedBodies.getValue();
                // A field has one row per body. Read each explicitly named body once, then repeat its row.
                const auto rows = areLiteralPaths(paths) ?
                                      interfaces::details::QueryAccess::uniquePathRows(selected, distinct) :
                                      std::vector<int64_t>{};
                const auto& bodies = rows.empty() ? selected : distinct;
                auto data = m_impl->readColumn(
                    bodies, name, packed, bodies.size() == 1 ? RowOrder::eAny : RowOrder::eRequested, &claimed);
                if (!data)
                {
                    return Unexpected(std::move(data.getError()));
                }
                return Values(rows.empty() ? std::move(*data.getValue()) : array::take(*data.getValue(), rows, 0));
            });
        return m_impl->keepSelectedFailure(std::move(result), selectedBodies.getValue(), name, claimed);
    }
    auto found = m_impl->findView(paths, name);
    if (!found)
    {
        auto result = absentIfNotFound(std::move(found.getError()));
        return entityScope(attribute).empty() ? std::move(result) :
                                                m_impl->keepSelectedFailure(std::move(result), paths, name);
    }
    // The view serves the name, so its failures belong to physics rather than to a stage fallback.
    // Rows read for one path cannot be misplaced.
    auto rows = callEngine(
        [&]
        { return m_impl->callRows(found.getValue(), paths, paths.size() == 1 ? RowOrder::eAny : RowOrder::eRequested); });
    if (!rows)
    {
        return ownedUnlessMissing<Values>(Unexpected(std::move(rows.getError())));
    }
    // Engines may return storage they reuse, which the next data call or step changes, so the caller gets a copy on
    // the engine's device; a caller whose scope asks for a snapshot gets the CPU copy that read() makes instead.
    auto values = readView(found.getValue(), std::string(operationName(attribute)), rows.getValue(),
                           /*snapshot=*/batch != nullptr || !callerSnapshots());
    if (!values)
    {
        return ownedUnlessMissing(absentIfNotFound(std::move(values.getError())));
    }
    return values;
}

Result<void> PhysicsContext::write(const interfaces::Query& query,
                                   std::string_view attribute,
                                   Values values,
                                   std::optional<interfaces::Timestamp> time)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.context.physics");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "PhysicsContext.write");

    EngineAccess access([this] { return m_impl->refuseWhileBusy(); });
    if (!access.acquired())
    {
        if (const auto& refused = access.refusal(); !refused)
        {
            return Unexpected(refused.getError());
        }
        if (ruledOutDuringAccess(attribute))
        {
            return makeFailure(StatusCode::eNotFound, "No physics factory exposes this attribute");
        }
        return EngineAccess::busy();
    }
    return _write(query, attribute, std::move(values), time);
}

Result<void> PhysicsContext::_write(const interfaces::Query& query,
                                    std::string_view attribute,
                                    Values values,
                                    std::optional<interfaces::Timestamp> time,
                                    WriteMode mode)
{
    const bool commit = mode == WriteMode::eCommit;
    auto selected = interfaces::details::QueryAccess::requirePathList(query);
    if (!selected)
    {
        return Unexpected(selected.getError());
    }
    const std::vector<std::string>& paths = selected.getValue();
    if (time)
    {
        return makeFailure(StatusCode::eNotSupported, "Writing at an explicit time is not supported");
    }
    std::unordered_set<std::string_view> written;
    for (const auto& path : paths)
    {
        if (!written.insert(path).second)
        {
            return makeFailure(StatusCode::eWriteConflict, "Prim written more than once: '" + path + "'");
        }
    }
    if (isRigidField(attribute))
    {
        auto selectedBodies = m_impl->rigidPaths(paths, std::string(attribute));
        if (!selectedBodies)
        {
            return Unexpected(std::move(selectedBodies.getError()));
        }
        // Values for one body, or one vector for every body, cannot be misplaced.
        const auto* numeric = std::get_if<array::Array>(&values.getStorage());
        const auto order =
            selectedBodies.getValue().size() == 1 || (numeric && numeric->size() <= (isVelocity(attribute) ? 3 : 1)) ?
                RowOrder::eAny :
                RowOrder::eRequested;
        auto result =
            _writeBatch({ { interfaces::Query(selectedBodies.getValue()), std::string(attribute), std::move(values) } },
                        time, order, mode);
        return m_impl->keepSelectedFailure(std::move(result), selectedBodies.getValue(), std::string(attribute));
    }
    if (attribute == g_kEntityTypesAttribute)
    {
        return makeFailure(StatusCode::eInvalidArgument, "Attribute is read-only: '" + std::string(attribute) + "'");
    }
    const std::string name(operationName(attribute));
    auto found = m_impl->findView(paths, std::string(attribute));
    if (!found)
    {
        Result<void> result = Unexpected(std::move(found.getError()));
        return entityScope(attribute).empty() ?
                   std::move(result) :
                   m_impl->keepSelectedFailure(std::move(result), paths, std::string(attribute));
    }
    const std::shared_ptr<manager::EntityView> view = std::move(found).getValue();
    // The view serves the name, so its failures belong to physics rather than to a stage fallback.
    return ownedUnlessMissing(callEngine(
        [&]() -> Result<void>
        {
            if (!isRegistered(*view, name, registration::ImplementationKind::eSet))
            {
                const bool readable = name == g_kPrimPathsName || endsWith(name, g_kShapeSuffix) ||
                                      isRegistered(*view, name, registration::ImplementationKind::eGet) ||
                                      !std::holds_alternative<std::monostate>(view->getMetadata(name));
                return readable ?
                           makeFailure(StatusCode::eInvalidArgument,
                                       "Attribute is read-only: '" + std::string(attribute) + "'") :
                           makeFailure(StatusCode::eNotFound, "Attribute not found: '" + std::string(attribute) + "'");
            }
            if (!view->hasImplementation(name, registration::ImplementationKind::eSet))
            {
                return makeFailure(StatusCode::eNotSupported, "Engine does not support writing '" + name + "'");
            }
            const auto* numeric = std::get_if<array::Array>(&values.getStorage());
            const auto* arrays = std::get_if<Values::ArrayList>(&values.getStorage());
            if (!numeric && !arrays)
            {
                return makeFailure(StatusCode::eInvalidArgument, "Physics attributes take numeric or multi-array values");
            }
            const auto specification = view->getImplementationSpecification(name, registration::ImplementationKind::eSet);
            // Values for one prim, or one row for every prim, cannot be misplaced. A masked update pairs a value and a
            // flag with every element of every entity, so it never repeats one row.
            const bool partialPose = interfaces::details::isPartialPose(attribute, values);
            const bool masked = isMasked(attribute);
            const bool singleRow = numeric && !masked &&
                                   (partialPose ? numeric->ndim() && numeric->shape()[0] == 1 :
                                                  repeatsOneRow(*numeric, specification.shapeHint));
            const auto order = paths.size() == 1 || singleRow ? RowOrder::eAny : RowOrder::eRequested;
            std::optional<array::Array> fitted;
            const auto rows = m_impl->callRows(view, paths, order);
            if (!rows)
            {
                return Unexpected(rows.getError());
            }
            const auto& engine = rows.getValue();
            std::vector<int64_t> callerRows(engine.size());
            for (size_t row = 0; row < engine.size(); ++row)
            {
                callerRows.at(static_cast<size_t>(engine[row])) = static_cast<int64_t>(row);
            }
            if (!callerRows.empty() && (masked || partialPose) && numeric && numeric->ndim() &&
                numeric->shape()[0] == static_cast<int64_t>(callerRows.size()))
            {
                fitted = array::take(*numeric, callerRows, 0);
                numeric = &*fitted;
            }
            if (partialPose)
            {
                if (!view->hasImplementation(name, registration::ImplementationKind::eGet))
                {
                    return makeFailure(StatusCode::eNotSupported, "A partial world pose requires a readable transform");
                }
                // A prepared write only checks the values, against the engine's rows, so it reads nothing from it.
                const auto entities = static_cast<int64_t>(view->getEntityCount());
                if (numeric->shape()[0] != 1 && numeric->shape()[0] != entities)
                {
                    return makeFailure(
                        StatusCode::eInvalidArgument, "The world pose does not match the selected entities");
                }
                if (!commit)
                {
                    return {};
                }
                auto current = view->getData(name).copy();
                if (current.ndim() != 2 || current.shape()[1] != 7 || current.shape()[0] != entities)
                {
                    return makeFailure(
                        StatusCode::eInvalidArgument, "The world pose does not match the selected entities");
                }
                const int64_t start = numeric->shape()[1] == 3 ? 0 : 3;
                current.at({ array::slice(), array::slice(start, start + numeric->shape()[1]) }).set(*numeric);
                view->setData(name, current);
                return {};
            }
            if (masked)
            {
                if (!numeric || !view->hasImplementation(name, registration::ImplementationKind::eGet))
                {
                    return makeFailure(StatusCode::eNotSupported, "A partial update needs a readable numeric field");
                }
                // A prepared write checks the values against the getter's shape without reading it, unless an extent
                // is unknown.
                if (!commit)
                {
                    const auto getter =
                        view->getImplementationSpecification(name, registration::ImplementationKind::eGet);
                    if (hasEntityRows(getter, view->getEntityCount(), /*fixed=*/true))
                    {
                        auto shape = getter.shapeHint;
                        shape.push_back(2);
                        if (numeric->shape() == array::Shape(shape))
                        {
                            return {};
                        }
                        return makeFailure(
                            StatusCode::eInvalidArgument, "The masked update does not match the field shape");
                    }
                }
                auto merged = interfaces::details::mergeMaskedUpdate(view->getData(name), *numeric);
                if (!merged)
                {
                    return Unexpected(merged.getError());
                }
                if (merged.getValue() && commit)
                {
                    view->setData(name, *merged.getValue());
                }
                return {};
            }
            if (numeric)
            {
                fitted = fitToEntities(*numeric, view->getEntityCount(), specification.shapeHint);
                if (fitted)
                {
                    numeric = &*fitted;
                }
                // A floating setter reads its own lanes, so other numbers are cast to them, as a batch's buffer casts
                // them; a Boolean or integer setter keeps the values it is given, which it reads by their own rules.
                if (specification.dtype.isFloating() && numeric->dtype() != specification.dtype)
                {
                    fitted = numeric->toDtype(specification.dtype);
                    numeric = &*fitted;
                }
            }
            // A setter with one fixed leading row per entity takes values of exactly that shape, in either row order.
            const bool entityRows = hasEntityRows(specification, view->getEntityCount(), /*fixed=*/true);
            if (numeric && entityRows && !(numeric->shape() == array::Shape(specification.shapeHint)))
            {
                return makeFailure(StatusCode::eInvalidArgument,
                                   "Values for '" + std::string(attribute) + "' do not fit one row per entity");
            }
            // Values are in request order. Scatter each caller row to the engine row of its prim.
            if (!callerRows.empty())
            {
                if (!numeric || (!entityRows && (entityScope(attribute).empty() ||
                                                 !matchesEntityRows(*numeric, specification, view->getEntityCount()))))
                {
                    return makeUnorderedFailure(name);
                }
                fitted = array::take(*numeric, callerRows, 0);
                numeric = &*fitted;
            }
            if (!commit)
            {
                return {};
            }
            // The setter takes its values where a packed write stages them: in host memory where it requires that,
            // otherwise on its own device, so values from any device reach every engine, as they reach PhysX.
            if (numeric)
            {
                const auto device = specification.requiresHostData ? array::Device::Cpu() :
                                                                     specification.device.value_or(view->getDevice());
                if (numeric->device() != device)
                {
                    fitted = numeric->toDevice(device);
                    numeric = &*fitted;
                }
            }
            try
            {
                numeric ? view->setData(name, *numeric) : view->setDataMulti(name, *arrays);
            }
            catch (const std::out_of_range& error)
            {
                return makeBufferCountFailure(name, numeric != nullptr, error);
            }
            return {};
        }));
}

bool PhysicsContext::isMaskedField(std::string_view attribute)
{
    return isMasked(attribute);
}

FieldOwner PhysicsContext::classifyField(std::string_view attribute, std::optional<int64_t> stageId)
{
    if (interfaces::details::isStructuralAttribute(attribute))
    {
        return FieldOwner::eStage;
    }
    // The engine resolves the entity types of any selection, even one of no entity, so they are never a prim's.
    if (isRigidField(attribute) || isUnpublishedTopology(attribute) || attribute == g_kEntityTypesAttribute)
    {
        return FieldOwner::eEngine;
    }
    // A name the catalogs of the stage's engines list, as catalogEngines() selects them.
    return classifyWith(attribute, catalogEngines(attachedEngines(stageId)));
}

FieldOwner PhysicsContext::classifyFieldForEngine(std::string_view attribute, const std::string& engine)
{
    if (interfaces::details::isStructuralAttribute(attribute))
    {
        return FieldOwner::eStage;
    }
    if (isRigidField(attribute) || isUnpublishedTopology(attribute) || attribute == g_kEntityTypesAttribute)
    {
        return FieldOwner::eEngine;
    }
    return classifyWith(attribute, { engine });
}

bool PhysicsContext::catalogsListForEntities(const std::vector<std::vector<std::string>>& appliedSchemas,
                                             std::string_view attribute,
                                             std::optional<int64_t> stageId)
{
    // A scoped name names its own entity, so no other entity's catalog decides it.
    if (!entityScope(attribute).empty())
    {
        return false;
    }
    auto& registry = registration::TensorRegistry::getInstance();
    const auto operation = operationName(attribute);
    // Prims share few sets of applied schemas, and each set is looked up once per engine.
    const std::set<std::vector<std::string>> schemaSets(appliedSchemas.begin(), appliedSchemas.end());
    for (const auto& engine : catalogEngines(attachedEngines(stageId)))
    {
        for (const auto& schemas : schemaSets)
        {
            for (const auto& entityType : registry.entityTypesOfSchemas(engine, schemas))
            {
                if (catalogsListOperation(engine, entityType, operation))
                {
                    return true;
                }
            }
        }
    }
    return false;
}

Result<bool> PhysicsContext::hasAttribute(const interfaces::Query& query, std::string_view attribute) const
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.context.physics");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "PhysicsContext.hasAttribute");

    EngineAccess access([this] { return m_impl->refuseWhileBusy(); });
    if (!access.acquired())
    {
        if (const auto& refused = access.refusal(); !refused)
        {
            return Unexpected(refused.getError());
        }
        if (ruledOutDuringAccess(attribute))
        {
            return false;
        }
        return EngineAccess::busy();
    }

    auto paths = interfaces::details::QueryAccess::requirePathList(query);
    if (!paths)
    {
        return Unexpected(std::move(paths.getError()));
    }
    return m_impl->coversAttribute(paths.getValue(), std::string(attribute));
}

Result<std::vector<Values>> PhysicsContext::readBatch(const interfaces::Query& query,
                                                      const std::vector<std::string>& attributes,
                                                      std::optional<interfaces::Timestamp> time) const
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.context.physics");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "PhysicsContext.readBatch");

    EngineAccess access([this] { return m_impl->refuseWhileBusy(); });
    if (!access.acquired())
    {
        if (const auto& refused = access.refusal(); !refused)
        {
            return Unexpected(refused.getError());
        }
        return EngineAccess::busy();
    }

    auto paths = readPaths(query, attributes, time);
    if (!paths)
    {
        return Unexpected(std::move(paths.getError()));
    }
    if (paths.getValue().empty() || attributes.empty())
    {
        return makeFailure(StatusCode::eInvalidArgument, "Batch reads require at least one path and attribute");
    }
    // Each attribute reads as read() reads it, but into arrays of its own, so later engine updates do not change them.
    // The engine access keeps other calls out until every attribute is read, and both velocity components share one
    // read of the packed tensor.
    std::vector<Values> result;
    result.reserve(attributes.size());
    BatchRead batch;
    for (const auto& attribute : attributes)
    {
        auto values = _read(paths.getValue(), attribute, &batch);
        if (!values)
        {
            return Unexpected(std::move(values.getError()));
        }
        result.push_back(std::move(values).getValue());
    }
    return result;
}

struct details::PreparedRead::Plan
{
    struct Column
    {
        std::shared_ptr<manager::EntityView> view;
        std::string operation;
        /** @brief Engine row of each path, or empty when they are in order. */
        std::vector<int64_t> rows;
        /** @brief The velocity component the column reads from the packed velocities, or empty. */
        std::string velocity;
    };

    std::string engine;
    uint64_t generation = 0;
    /** @brief One per attribute, or none when the selection has no plan in this generation. */
    std::vector<Column> columns;
};

details::PreparedRead::PreparedRead(std::shared_ptr<const PhysicsContext> context,
                                    std::vector<std::string> paths,
                                    std::vector<std::string> attributes)
    : m_context(std::move(context)), m_paths(std::move(paths)), m_attributes(std::move(attributes))
{
}

details::PreparedRead::~PreparedRead() = default;

Result<std::vector<Values>> details::PreparedRead::read()
{
    if (auto planned = _readPlanned())
    {
        return std::move(*planned);
    }
    auto values = m_context->readBatch(interfaces::Query(m_paths), m_attributes);
    if (values)
    {
        _prepare(values.getValue());
    }
    return values;
}

std::optional<std::vector<Values>> details::PreparedRead::_readPlanned()
{
    if (!m_plan || m_plan->columns.empty())
    {
        return std::nullopt;
    }
    const auto& impl = *m_context->m_impl;
    EngineAccess access([&impl] { return impl.refuseWhileBusy(); });
    if (!access.acquired())
    {
        return std::nullopt;
    }
    {
        std::lock_guard lock(impl.cache->mutex);
        if (impl.cache->generation != m_plan->generation)
        {
            return std::nullopt;
        }
    }
    if (auto engine = impl.activeEngine(); !engine || engine.getValue() != m_plan->engine)
    {
        return std::nullopt;
    }
    auto values = callEngine(
        [&]() -> Result<std::vector<Values>>
        {
            // As readBatch() reads them (_read() and readColumn()): into arrays of their own, with both velocity
            // components from one tensor.
            std::vector<Values> result;
            result.reserve(m_plan->columns.size());
            std::optional<array::Array> packed;
            for (const auto& column : m_plan->columns)
            {
                if (column.velocity.empty())
                {
                    auto values = readView(column.view, column.operation, column.rows, /*snapshot=*/true);
                    if (!values)
                    {
                        return Unexpected(std::move(values.getError()));
                    }
                    result.push_back(std::move(values).getValue());
                    continue;
                }
                if (!packed)
                {
                    auto values = readView(column.view, column.operation);
                    if (!values)
                    {
                        return Unexpected(std::move(values.getError()));
                    }
                    const auto* data = std::get_if<array::Array>(&values.getValue().getStorage());
                    auto taken = data ? entityRows(*column.view, *data, column.rows) :
                                        Result<array::Array>(makeFailure(StatusCode::eInternalError, "Not one tensor"));
                    if (!taken)
                    {
                        return Unexpected(std::move(taken.getError()));
                    }
                    packed = std::move(taken).getValue();
                }
                result.emplace_back(velocityValues(*packed, column.velocity));
            }
            return result;
        });
    if (!values)
    {
        return std::nullopt;
    }
    return std::move(values).getValue();
}

void details::PreparedRead::_prepare(const std::vector<Values>& values)
{
    // A replaced plan's views are released after the engine access, as the cache releases its own.
    std::unique_ptr<Plan> replaced;
    const auto& impl = *m_context->m_impl;
    EngineAccess access([&impl] { return impl.refuseWhileBusy(); });
    if (!access.acquired())
    {
        return;
    }
    auto plan = std::make_unique<Plan>();
    {
        std::lock_guard lock(impl.cache->mutex);
        plan->generation = impl.cache->generation;
    }
    if (m_plan && m_plan->columns.empty() && m_plan->generation == plan->generation)
    {
        return;
    }
    auto engine = impl.activeEngine();
    if (!engine)
    {
        return;
    }
    plan->engine = engine.getValue();
    // The rows as readBatch() orders them: rows read for one path cannot be misplaced.
    const auto order = m_paths.size() == 1 ? PhysicsContext::RowOrder::eAny : PhysicsContext::RowOrder::eRequested;
    for (size_t index = 0; areLiteralPaths(m_paths) && index < m_attributes.size(); ++index)
    {
        const auto& attribute = m_attributes[index];
        const bool velocity = isVelocity(attribute);
        const std::string operation(operationName(attribute));
        // Only names that readBatch() reads as one engine tensor, either whole or by entity rows.
        if (!std::holds_alternative<array::Array>(values[index].getStorage()) || (isRigidField(attribute) && !velocity) ||
            isMasked(attribute) || isUnpublishedTopology(attribute) || attribute == g_kPrimTypeAttribute ||
            attribute == g_kEntityTypesAttribute || operation == g_kPrimPathsName || endsWith(operation, g_kShapeSuffix))
        {
            break;
        }
        auto view = impl.findView(plan->engine, m_paths, attribute);
        if (!view)
        {
            break;
        }
        auto rows = callEngine(
            [&]() -> Result<std::vector<int64_t>>
            {
                const auto& served = *view.getValue();
                if (!isRegistered(served, operation, registration::ImplementationKind::eGet) ||
                    !served.hasImplementation(operation, registration::ImplementationKind::eGet))
                {
                    return makeFailure(StatusCode::eNotSupported, "Not a tensor read");
                }
                return impl.callRows(view.getValue(), m_paths, order);
            });
        if (!rows)
        {
            break;
        }
        plan->columns.push_back({ std::move(view.getValue()), operation, std::move(rows.getValue()),
                                  velocity ? attribute : std::string() });
    }
    if (plan->columns.size() != m_attributes.size())
    {
        plan->columns.clear();
    }
    replaced = std::exchange(m_plan, std::move(plan));
}

Result<interfaces::AttributeTable> PhysicsContext::readAttributes(const interfaces::Query& query,
                                                                  const std::vector<std::string>& attributes,
                                                                  std::optional<interfaces::Timestamp> time) const
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.context.physics");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "PhysicsContext.readAttributes");

    EngineAccess access([this] { return m_impl->refuseWhileBusy(); });
    if (!access.acquired())
    {
        if (const auto& refused = access.refusal(); !refused)
        {
            return Unexpected(refused.getError());
        }
        return EngineAccess::busy();
    }

    auto paths = readPaths(query, attributes, time);
    if (!paths)
    {
        return Unexpected(std::move(paths.getError()));
    }
    auto engine = m_impl->activeEngine();
    if (!engine)
    {
        return Unexpected(std::move(engine.getError()));
    }
    // Failures of names that views serve carry the physics-owned detail from readColumn(). Failures before a view
    // serves a name do not.
    return callView(
        [&]() -> Result<interfaces::AttributeTable>
        {
            interfaces::AttributeTable table;
            table.paths = std::move(paths).getValue();
            table.time = manager::PhysicsManager::getInstance().getDataTimestamp(engine.getValue());
            std::optional<array::Array> velocities;
            std::vector<std::optional<array::Array>> rowVelocities;
            for (const auto& attribute : attributes)
            {
                auto& column = table.columns.emplace_back();
                column.attribute = attribute;
                if (table.paths.empty())
                {
                    continue;
                }
                auto dense = m_impl->readColumn(table.paths, attribute, velocities);
                if (dense && dense.getValue())
                {
                    const auto host = dense.getValue()->toDevice(array::Device::Cpu());
                    for (size_t row = 0; row < table.paths.size(); ++row)
                    {
                        column.rows.emplace_back(tableRow(host, static_cast<int64_t>(row)));
                    }
                    continue;
                }
                if (!dense && !interfaces::details::isAbsent(dense.getError()))
                {
                    return Unexpected(std::move(dense.getError()));
                }
                // A heterogeneous selection may have a different view type or row shape on each prim.
                auto rows = m_impl->readRows(table.paths, attribute, rowVelocities);
                if (!rows)
                {
                    return Unexpected(std::move(rows.getError()));
                }
                column.rows = std::move(rows).getValue();
                for (auto& row : column.rows)
                {
                    if (row)
                    {
                        row = row->toDevice(array::Device::Cpu());
                    }
                }
            }
            return table;
        });
}

Result<void> PhysicsContext::writeBatch(const std::vector<interfaces::AttributeWrite>& writes,
                                        std::optional<interfaces::Timestamp> time)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.context.physics");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "PhysicsContext.writeBatch");

    if (time)
    {
        return makeFailure(StatusCode::eNotSupported, "Writing at an explicit time is not supported");
    }
    if (writes.empty())
    {
        return {};
    }
    EngineAccess access([this] { return m_impl->refuseWhileBusy(); });
    if (!access.acquired())
    {
        if (const auto& refused = access.refusal(); !refused)
        {
            return Unexpected(refused.getError());
        }
        return EngineAccess::busy();
    }
    return _writeBatch(writes, time);
}

Result<void> PhysicsContext::_writeBatch(const std::vector<interfaces::AttributeWrite>& writes,
                                         std::optional<interfaces::Timestamp> time,
                                         RowOrder order,
                                         WriteMode mode)
{
    // Both callers reject an explicit time and pass at least one write.

    // One native setter is the commit point. Build the union selection in caller order and check every destination.
    const std::string& first = writes.front().attribute;
    const bool components = isVelocity(first);
    std::set<std::pair<std::string, std::string>> destinations;
    std::vector<std::string> paths;
    std::unordered_map<std::string, int64_t> pathRows;
    std::vector<std::vector<int64_t>> writeRows;
    for (const auto& write : writes)
    {
        auto selection = batchPaths(write.paths);
        if (!selection)
        {
            return Unexpected(std::move(selection.getError()));
        }
        if (selection.getValue().empty() || write.attribute.empty())
        {
            return makeFailure(StatusCode::eInvalidArgument, "A physics write requires paths and an attribute name");
        }
        if (write.attribute != first && !(components && isVelocity(write.attribute)))
        {
            return makeFailure(
                StatusCode::eNotSupported, "The physics engine cannot commit independent setters together");
        }
        auto& rows = writeRows.emplace_back();
        for (const auto& path : selection.getValue())
        {
            if (!destinations.emplace(path, write.attribute).second)
            {
                return makeFailure(
                    StatusCode::eWriteConflict, "Repeated destination '" + path + "." + write.attribute + "'");
            }
            const auto [it, added] = pathRows.emplace(path, static_cast<int64_t>(paths.size()));
            if (added)
            {
                paths.push_back(path);
            }
            rows.push_back(it->second);
        }
    }
    if (std::any_of(writes.begin(), writes.end(),
                    [](const auto& item) {
                        return isMasked(item.attribute) ||
                               interfaces::details::isPartialPose(item.attribute, item.values);
                    }))
    {
        if (writes.size() == 1)
        {
            return _write(writes.front().paths, writes.front().attribute, writes.front().values, time, mode);
        }
        return makeFailure(StatusCode::eNotSupported, "Multiple partial updates cannot share one physics write");
    }
    std::string selectedType;
    auto found = m_impl->findView(paths, first, &selectedType);
    if (!found)
    {
        return Unexpected(std::move(found.getError()));
    }
    const auto& viewPointer = found.getValue();
    auto& view = *viewPointer;
    const std::string name(operationName(first));
    auto result = callEngine(
        [&]() -> Result<void>
        {
            auto indices = m_impl->callRows(viewPointer, paths, order);
            if (!indices)
            {
                return Unexpected(std::move(indices.getError()));
            }
            if (!isRegistered(view, name, registration::ImplementationKind::eSet))
            {
                return makeFailure(StatusCode::eInvalidArgument, "Attribute is read-only: '" + first + "'");
            }
            if (!view.hasImplementation(name, registration::ImplementationKind::eSet))
            {
                return makeFailure(StatusCode::eNotSupported, "Engine does not support writing '" + first + "'");
            }
            const auto spec = view.getImplementationSpecification(name, registration::ImplementationKind::eSet);
            if (!components && writes.size() > 1)
            {
                // The type selected for a group can differ from the first common type of its union with another group.
                for (const auto& write : writes)
                {
                    const auto& selected = *interfaces::details::QueryAccess::pathList(write.paths);
                    std::string type;
                    auto group = m_impl->findView(selected, write.attribute, &type);
                    if (!group)
                    {
                        return Unexpected(std::move(group.getError()));
                    }
                    if (type != selectedType)
                    {
                        return makeFailure(
                            StatusCode::eNotSupported,
                            "The selected groups resolve to different physics setters for '" + first + "'");
                    }
                    auto groupRows = m_impl->viewRows(group.getValue(), selected);
                    if (!groupRows)
                    {
                        return Unexpected(std::move(groupRows.getError()));
                    }
                    if (!group.getValue()->hasImplementation(name, registration::ImplementationKind::eSet))
                    {
                        return makeFailure(
                            StatusCode::eNotSupported,
                            "An input group does not support the selected physics setter for '" + first + "'");
                    }
                    const auto groupSpec =
                        group.getValue()->getImplementationSpecification(name, registration::ImplementationKind::eSet);
                    const auto& groupShape = groupSpec.shapeHint;
                    if (spec.dtype != groupSpec.dtype || spec.shapeHint.size() != groupShape.size() ||
                        (!groupShape.empty() &&
                         !std::equal(groupShape.begin() + 1, groupShape.end(), spec.shapeHint.begin() + 1)))
                    {
                        return makeFailure(StatusCode::eNotSupported,
                                           "The selected groups have different setter layouts for '" + first + "'");
                    }
                }
            }
            const auto count = static_cast<int64_t>(paths.size());
            std::vector<int64_t> shape = components ? std::vector<int64_t>{ count, 6 } : spec.shapeHint;
            const bool dynamic = shape.empty() || std::any_of(shape.begin() + 1, shape.end(), isUnknownExtent);
            const auto& firstValue = writes.front().values.getStorage();
            const bool scopedNumeric = !entityScope(first).empty() && std::holds_alternative<array::Array>(firstValue);
            if (!isRigidField(first) && writes.size() == 1 && (indices.getValue().empty() || scopedNumeric) &&
                (dynamic || std::holds_alternative<Values::ArrayList>(firstValue)))
            {
                return _write(writes.front().paths, first, writes.front().values, time, mode);
            }
            if (!indices.getValue().empty() &&
                std::any_of(writes.begin(), writes.end(),
                            [](const auto& write)
                            { return std::holds_alternative<Values::ArrayList>(write.values.getStorage()); }))
            {
                // Multi-array buffers need not have one row per entity.
                return makeUnorderedFailure(first);
            }
            if (dynamic)
            {
                return makeFailure(
                    StatusCode::eNotSupported, "The engine does not specify a fixed row shape for '" + first + "'");
            }
            shape[0] = count;
            const bool partial = components && destinations.size() < 2 * paths.size();
            if (partial && !view.hasImplementation(name, registration::ImplementationKind::eGet))
            {
                return makeFailure(StatusCode::eNotSupported, "Partial velocity writes require readable velocities");
            }
            // The getter can lend mutable engine storage. Preserve unwritten components in a private buffer. A prepared
            // write only checks the values, so it reads nothing from the engine.
            auto packed =
                partial && mode == WriteMode::eCommit ?
                    view.getData(name).copy() :
                    array::empty(array::Shape(shape), spec.dtype,
                                 spec.requiresHostData ? array::Device::Cpu() : spec.device.value_or(view.getDevice()));
            if (packed.shape() != array::Shape(shape))
            {
                return makeFailure(StatusCode::eInternalError, "Invalid packed tensor shape for '" + first + "'");
            }
            for (size_t field = 0; field < writes.size(); ++field)
            {
                const auto& item = writes[field];
                const auto* numeric = std::get_if<array::Array>(&item.values.getStorage());
                if (!numeric)
                {
                    return makeFailure(StatusCode::eInvalidArgument, "Coalesced physics writes require a numeric array");
                }
                auto target = components ? velocityComponent(packed, item.attribute) : packed;
                auto sourceShape = target.shape().shape();
                sourceShape[0] = static_cast<int64_t>(writeRows[field].size());
                const array::Shape expected(sourceShape);
                auto source =
                    numeric->size() == expected.size() ? numeric->reshape(expected) : numeric->broadcastTo(expected);
                if (item.attribute == g_kAngularVelocity)
                {
                    source = source.toDtype(packed.dtype()) * g_kDegreesToRadians;
                }
                else if (item.attribute == "physics:rigidBodyEnabled")
                {
                    source = array::logicalNot(source);
                }
                const auto& rows = writeRows[field];
                const bool contiguous = indices.getValue().empty() &&
                                        rows.back() - rows.front() + 1 == static_cast<int64_t>(rows.size()) &&
                                        std::is_sorted(rows.begin(), rows.end());
                if (contiguous)
                {
                    target.at(array::slice(rows.front(), rows.back() + 1)).set(source);
                }
                else if (indices.getValue().empty())
                {
                    target.set(rows, source);
                }
                else
                {
                    std::vector<int64_t> engine;
                    engine.reserve(rows.size());
                    for (const int64_t row : rows)
                    {
                        engine.push_back(indices.getValue()[static_cast<size_t>(row)]);
                    }
                    target.set(engine, source);
                }
            }
            if (mode != WriteMode::eCommit)
            {
                return {};
            }
            try
            {
                view.setData(name, packed);
            }
            catch (const std::out_of_range& error)
            {
                return makeBufferCountFailure(first, /*single=*/true, error);
            }
            return {};
        });
    // The view serves the name, so its failures belong to physics rather than to a stage fallback.
    return ownedUnlessMissing(std::move(result));
}

Result<void> PhysicsContext::prepareWrite(const EngineProvider& provider,
                                          const interfaces::Query& query,
                                          std::string_view attribute,
                                          const Values& values)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.context.physics");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "PhysicsContext.prepareWrite");

    const Impl::ProviderScope scope(*m_impl, provider);
    EngineAccess access([this] { return m_impl->refuseWhileBusy(); });
    if (!access.acquired())
    {
        if (const auto& refused = access.refusal(); !refused)
        {
            return Unexpected(refused.getError());
        }
        if (ruledOutDuringAccess(attribute))
        {
            return makeFailure(StatusCode::eNotFound, "No physics factory exposes this attribute");
        }
        return EngineAccess::busy();
    }
    return _write(query, attribute, values, std::nullopt, WriteMode::ePrepare);
}

Result<void> PhysicsContext::prepareBatch(const EngineProvider& provider,
                                          const std::vector<interfaces::AttributeWrite>& writes)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.context.physics");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "PhysicsContext.prepareBatch");

    if (writes.empty())
    {
        return {};
    }
    const Impl::ProviderScope scope(*m_impl, provider);
    EngineAccess access([this] { return m_impl->refuseWhileBusy(); });
    if (!access.acquired())
    {
        if (const auto& refused = access.refusal(); !refused)
        {
            return Unexpected(refused.getError());
        }
        return EngineAccess::busy();
    }
    return _writeBatch(writes, std::nullopt, RowOrder::eRequested, WriteMode::ePrepare);
}

Result<void> PhysicsContext::commitWrite(const EngineProvider& provider,
                                         const interfaces::Query& query,
                                         std::string_view attribute,
                                         Values values)
{
    const Impl::ProviderScope scope(*m_impl, provider);
    return write(query, attribute, std::move(values), std::nullopt);
}

Result<void> PhysicsContext::commitBatch(const EngineProvider& provider,
                                         const std::vector<interfaces::AttributeWrite>& writes)
{
    const Impl::ProviderScope scope(*m_impl, provider);
    return writeBatch(writes, std::nullopt);
}

Result<bool> PhysicsContext::hasAttribute(const EngineProvider& provider,
                                          const interfaces::Query& query,
                                          std::string_view attribute) const
{
    const Impl::ProviderScope scope(*m_impl, provider);
    return hasAttribute(query, attribute);
}

Result<void> PhysicsContext::create()
{
    return makeStageFailure();
}

Result<void> PhysicsContext::create(const interfaces::StageSource& /*source*/)
{
    return makeStageFailure();
}

Result<void> PhysicsContext::close()
{
    return makeStageFailure();
}

Result<void> PhysicsContext::save() const
{
    return makeStageFailure();
}

Result<void> PhysicsContext::save(const interfaces::StageSink& /*sink*/) const
{
    return makeStageFailure();
}

Result<void> PhysicsContext::addReferenceToStage(std::string_view /*usdPath*/,
                                                 const interfaces::Query& /*paths*/,
                                                 std::string_view /*typeName*/)
{
    return makeStageFailure();
}

Result<void> PhysicsContext::setParameter(std::string_view /*provider*/,
                                          std::string_view /*name*/,
                                          interfaces::Parameter /*value*/)
{
    return makeStageFailure();
}

Result<interfaces::Parameter> PhysicsContext::getParameter(std::string_view /*provider*/, std::string_view /*name*/) const
{
    return makeStageFailure();
}

Result<std::vector<interfaces::VariantSets>> PhysicsContext::getVariantSets(const interfaces::Query& /*paths*/) const
{
    return makeStageFailure();
}

Result<std::vector<interfaces::VariantSelection>> PhysicsContext::getVariantSelection(const interfaces::Query& /*paths*/) const
{
    return makeStageFailure();
}

Result<void> PhysicsContext::setVariantSelection(const interfaces::Query& /*paths*/,
                                                 const interfaces::VariantSelection& /*variants*/)
{
    return makeStageFailure();
}

Result<std::vector<bool>> PhysicsContext::applyApi(const interfaces::Query& /*paths*/,
                                                   std::string_view /*schemaType*/,
                                                   std::optional<std::string_view> /*instanceName*/)
{
    return makeStageFailure();
}

Result<std::vector<bool>> PhysicsContext::removeApi(const interfaces::Query& /*paths*/,
                                                    std::string_view /*schemaType*/,
                                                    std::optional<std::string_view> /*instanceName*/)
{
    return makeStageFailure();
}

Result<std::vector<bool>> PhysicsContext::isA(const interfaces::Query& query, std::string_view schemaType) const
{
    if (schemaType != g_kXformableSchema)
    {
        return makeStageFailure();
    }
    auto selected = interfaces::details::QueryAccess::requirePathList(query);
    if (!selected)
    {
        return Unexpected(selected.getError());
    }
    const size_t pathCount = selected.getValue().size();
    if (pathCount == 0)
    {
        return makeEmptyPathsFailure();
    }
    return std::vector<bool>(pathCount, true);
}

Result<std::vector<bool>> PhysicsContext::hasApi(const interfaces::Query& /*paths*/,
                                                 std::string_view /*schemaType*/,
                                                 std::optional<std::string_view> /*instanceName*/) const
{
    return makeStageFailure();
}

Result<void> PhysicsContext::definePrim(const interfaces::Query& /*paths*/, std::string_view /*typeName*/)
{
    return makeStageFailure();
}

Result<void> PhysicsContext::removePrim(const interfaces::Query& /*paths*/)
{
    return makeStageFailure();
}

Result<void> PhysicsContext::movePrim(std::string_view /*from*/, std::string_view /*to*/)
{
    return makeStageFailure();
}

Result<void> PhysicsContext::createPrimAttribute(const interfaces::Query& /*paths*/,
                                                 std::string_view /*attribute*/,
                                                 std::string_view /*typeName*/)
{
    return makeStageFailure();
}

Result<void> PhysicsContext::removePrimAttribute(const interfaces::Query& /*paths*/, std::string_view /*attribute*/)
{
    return makeStageFailure();
}

Result<std::vector<interfaces::AttributeConnections>> PhysicsContext::getPrimAttributeConnections(
    const interfaces::Query& /*paths*/, std::string_view /*attribute*/) const
{
    return makeStageFailure();
}

Result<void> PhysicsContext::setPrimAttributeConnections(const interfaces::Query& /*paths*/,
                                                         std::string_view /*attribute*/,
                                                         const std::vector<interfaces::AttributeConnections>& /*sources*/)
{
    return makeStageFailure();
}

} // namespace physics
} // namespace context
} // namespace isaacsim
