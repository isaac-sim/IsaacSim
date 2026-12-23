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

#include "PhysicsPublisher.hpp"
#include "RunCommandFiling.hpp"

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Device.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/exceptions/Exceptions.hpp>
#include <isaacsim/common/exceptions/details/CallScope.hpp>
#include <isaacsim/common/interfaces/AttributeTable.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/IPrim.hpp>
#include <isaacsim/common/interfaces/IStage.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>
#include <isaacsim/common/interfaces/details/IRunBoundData.hpp>
#include <isaacsim/common/interfaces/details/PhysicsFields.hpp>
#include <isaacsim/common/interfaces/details/ProgressionSchema.hpp>
#include <isaacsim/common/interfaces/details/QueryAccess.hpp>
#include <isaacsim/common/interfaces/details/SimulationRunning.hpp>
#include <isaacsim/common/interfaces/details/TypeNaming.hpp>
#include <isaacsim/common/ovstage/details/BodyFields.hpp>
#include <isaacsim/common/ovstage/details/TransformAccess.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>
#include <isaacsim/context/local/LocalContext.hpp>
#include <isaacsim/context/local/details/PublishSet.hpp>
#include <isaacsim/context/local/details/SchemaFallbacks.hpp>
#include <isaacsim/context/physics/PhysicsContext.hpp>
#include <isaacsim/context/usd/Backend.hpp>
#include <isaacsim/context/usd/UsdContext.hpp>
#include <isaacsim/context/usd/details/ArticulationAttributes.hpp>
#include <isaacsim/context/usd/details/GeneratedAttributes.hpp>
#include <isaacsim/context/usd/details/RunInputRelease.hpp>
#include <isaacsim/context/usd/details/StoredTable.hpp>
#include <isaacsim/physics/manager/PhysicsManager.hpp>
#include <isaacsim/usd/openusd/Usd.hpp>
#include <isaacsim/usd/ovstage/RunAccess.hpp>
#include <isaacsim/usd/ovstage/RunCommands.hpp>
#include <isaacsim/usd/ovstage/StageLayout.hpp>
#include <isaacsim/usd/ovstage/Usd.hpp>
#include <isaacsim/usd/ovstage/WorldState.hpp>

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <shared_mutex>
#include <string>
#include <string_view>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace context
{
namespace local
{

namespace
{

using interfaces::Result;
using interfaces::StatusCode;
using interfaces::Values;

constexpr std::string_view g_kPrimTypeAttribute = "usd-prim-type";
constexpr std::string_view g_kSchemasAttribute = "usd-schemas";

/** @brief Status detail of an absent read that physics could not serve: the physics precondition failure message. */
constexpr std::string_view g_kPhysicsPreconditionDetail = "physics_precondition";

/**
 * @brief Whether a result failed because the attribute or operation is missing.
 */
template <class Value>
bool isMissing(const Result<Value>& result)
{
    return !result &&
           (result.getError().code == StatusCode::eNotFound || interfaces::details::isAbsent(result.getError()));
}

/**
 * @brief Chooses the result to return after physics failed and the OVStage stage was tried as a fallback, without
 * keeping a physics precondition failure.
 * @details Physics errors other than "not found", "not supported" and "precondition failed" describe a real failure of
 * a call that physics handles, so they are kept when the fallback fails too. Physics fails its preconditions, such as
 * when no single engine is active or it simulates another stage, for any attribute, including those it does not handle,
 * so the stage decides.
 */
template <class Value>
Result<Value> chooseFallback(Result<Value> physicsResult, Result<Value> stageResult)
{
    if (stageResult)
    {
        return stageResult;
    }
    const StatusCode code = physicsResult.getError().code;
    if (code == StatusCode::eNotSupported || code == StatusCode::ePreconditionFailed || isMissing(physicsResult))
    {
        return stageResult;
    }
    return physicsResult;
}

/**
 * @brief Keeps a physics precondition failure over a result that reports the attribute or operation as missing.
 * @details When physics failed its preconditions, a stage that lacks the attribute as well tells nothing, while the
 * physics failure explains why physics data, such as an engine attribute, is unavailable. An absence
 * (interfaces::details::isAbsent) stays an absence, since callers rely on it to tell a missing value apart from a
 * failure, such as a render product that has not published a frame yet. The physics failure extends its message, and
 * its message is kept in the g_kPhysicsPreconditionDetail detail, so callers can tell a missing engine apart.
 */
template <class Value, class PhysicsValue>
Result<Value> keepPhysicsPrecondition(const Result<PhysicsValue>& physicsResult, Result<Value> result)
{
    if (!physicsResult && physicsResult.getError().code == StatusCode::ePreconditionFailed && isMissing(result))
    {
        if (interfaces::details::isAbsent(result.getError()))
        {
            interfaces::Status absence = result.getError();
            const std::string& physicsMessage = physicsResult.getError().message;
            absence.message += absence.message.empty() ? physicsMessage : "; physics: " + physicsMessage;
            absence.details[std::string(g_kPhysicsPreconditionDetail)] = physicsMessage;
            return interfaces::Unexpected(std::move(absence));
        }
        return interfaces::Unexpected(physicsResult.getError());
    }
    return result;
}

/**
 * @brief Chooses the result to return after physics failed and the OVStage stage was tried as a fallback.
 * @see chooseFallback, keepPhysicsPrecondition
 */
template <class Value>
Result<Value> resolveFallback(Result<Value> physicsResult, Result<Value> stageResult)
{
    auto chosen = chooseFallback(physicsResult, std::move(stageResult));
    return keepPhysicsPrecondition(physicsResult, std::move(chosen));
}

namespace runs = ::isaacsim::usd::ovstage;

/**
 * @brief The stage of a simulation whose lease or counted call the calling thread holds for a context call.
 * @details A context call made inside another, such as a schema-fallback read inside a read or a write, reuses the
 * outer call's: taking a second lease could wait for a start that waits for the first.
 */
struct HeldRouteRecord
{
    int64_t stageId; //!< Stage of the simulation.
    bool running; //!< Whether the route serves the published state while a run is in progress.
};

/** @brief The routes the calling thread holds, innermost last (HeldRoute). */
thread_local std::vector<HeldRouteRecord> g_heldRoutes;

/**
 * @brief Records a stage's lease or counted call that the calling thread holds, until destroyed.
 * @details Routes live on the stack of the call that took them, so records end in reverse order, on the same thread.
 */
class HeldRoute
{
public:
    /**
     * @param[in] stageId Stage of the simulation.
     * @param[in] running Whether the route serves the published state while a run is in progress.
     */
    HeldRoute(int64_t stageId, bool running)
    {
        g_heldRoutes.push_back(HeldRouteRecord{ stageId, running });
    }
    ~HeldRoute()
    {
        if (m_held)
        {
            g_heldRoutes.pop_back();
        }
    }
    HeldRoute(HeldRoute&& other) noexcept : m_held(std::exchange(other.m_held, false))
    {
    }
    HeldRoute(const HeldRoute&) = delete;
    HeldRoute& operator=(const HeldRoute&) = delete;
    HeldRoute& operator=(HeldRoute&&) = delete;

private:
    bool m_held = true;
};

/**
 * @brief Finds the lease or counted call of a stage's simulation that the calling thread holds for a context call.
 * @return Whether the outer call's route serves a run in progress; no value if the thread holds none.
 */
std::optional<bool> findHeldRoute(int64_t stageId)
{
    const auto found = std::find_if(
        g_heldRoutes.begin(), g_heldRoutes.end(), [stageId](const auto& held) { return held.stageId == stageId; });
    return found == g_heldRoutes.end() ? std::nullopt : std::optional<bool>(found->running);
}

/**
 * @brief The run that serves a stage's calls: the run access of a simulation that publishes into the stage, as its
 * own interfaces::details::IRunBoundData::servedRun() gives it when it has one, so a simulation whose close() has begun
 * serves none.
 * @return The access, owned, at the address of its runs::IRunAccess, or null.
 */
std::shared_ptr<const void> findServingRun(const runs::RunAccessLookup& found)
{
    if (!found.access || found.publication != runs::RunPublication::eStage)
    {
        return nullptr;
    }
    if (const auto* bound = dynamic_cast<const interfaces::details::IRunBoundData*>(found.access.get()))
    {
        return bound->servedRun();
    }
    return std::shared_ptr<const runs::IRunAccess>(found.access);
}

/** @brief Refusal of a call whose expected run no longer serves the stage; nothing was applied. */
interfaces::Unexpected refuseRetiredRun(std::string_view reason)
{
    return interfaces::Unexpected(interfaces::details::makeRunRetired(
        "The simulation that the call expects no longer serves the stage, so nothing was applied: " +
        std::string(reason)));
}

namespace bodies = ::isaacsim::common::ovstage::details;
namespace manager = ::isaacsim::physics::manager;

/** @brief Rigid-body poses, the one engine field that the transforms a simulation publishes determine. */
constexpr std::string_view g_kRigidBodyPoses = "rigid-body:transforms";

/**
 * @brief Whether an attribute is the rigid-body poses that a context derives from the transforms a simulation
 * published to a stage.
 * @param[in] stageId Stage the simulation publishes to.
 * @param[in] attribute Attribute name.
 * @return True for rigid-body poses while physics writes transforms to the stage
 * (manager::details::publishesTransforms()); without them, the run published no poses.
 */
bool derivesPoses(int64_t stageId, std::string_view attribute)
{
    return attribute == g_kRigidBodyPoses && manager::details::publishesTransforms(stageId);
}

/** @brief Refusal of a derived pose in a call that serves several attributes, which reads it on its own. */
interfaces::Status derivedAlone(std::string_view attribute)
{
    return interfaces::Status{ StatusCode::eNotSupported,
                               "'" + std::string(attribute) + "' is derived; read it on its own",
                               {} };
}

/** @brief Refusal of a write to published simulation data. */
Result<void> readOnly()
{
    return interfaces::Unexpected(
        interfaces::Status{ StatusCode::eNotSupported, "Published simulation data is read-only", {} });
}

/**
 * @brief Refusal of engine data where a context serves the published state outside a run in progress, at a time or
 * with publication times: the simulation does not publish it, so it has no value then and no publication time.
 */
interfaces::Status unpublishedEngineData(std::string_view attribute)
{
    return interfaces::Status{ StatusCode::eNotSupported,
                               "'" + std::string(attribute) +
                                   "' is engine data, which the simulation does not publish, so it has no value at a "
                                   "time and no publication time; read it without a time, in a participant or while "
                                   "nothing runs",
                               { { std::string(interfaces::details::g_kUnpublishedDetail), true } } };
}

/**
 * @brief Refusal of engine data where a context serves the published state: `simulation_running` for a read without a
 * time while a run is in progress, unpublishedEngineData() otherwise.
 */
interfaces::Status refuseEngineData(std::string_view attribute, std::optional<interfaces::Timestamp> time, bool running)
{
    return running && !time ? interfaces::details::makeSimulationRunning(attribute) : unpublishedEngineData(attribute);
}

/**
 * @brief Refusal of a transform attribute that a USD context generates from the transforms the stage stores, where a
 * context serves the published state, which holds only those.
 * @return The refusal for a generated `xform:` attribute, such as `xform:local:translation`; no value otherwise.
 */
std::optional<interfaces::Status> refuseGeneratedTransform(std::string_view attribute)
{
    if (!usd::details::isGeneratedTransform(attribute))
    {
        return std::nullopt;
    }
    return interfaces::Status{
        StatusCode::eNotSupported,
        "'" + std::string(attribute) +
            "' is generated from the transforms the stage stores, which is all a simulation publishes; read the local "
            "matrix 'omni:xform', the world matrix 'omni:fabric:worldMatrix', or 'rigid-body:transforms', or read it "
            "while nothing runs",
        { { std::string(interfaces::details::g_kUnpublishedDetail), true } }
    };
}

/**
 * @brief Whether every prim of @p prims holds @p attribute on the stage that @p structure reads.
 * @details A filtered read lists the holders; a prim it omits, such as a typeless prim, which some providers list
 * without a path, is asked for the attribute itself.
 * @return The answer, or the failure of a read.
 */
Result<bool> allHold(const std::vector<std::string>& prims, std::string_view attribute, const interfaces::IData& structure)
{
    interfaces::Query holding(prims);
    holding.has(attribute);
    std::set<std::string> holders;
    if (auto held = structure.read(holding, "usd-path"))
    {
        const auto& listed = std::get<Values::StringList>(held.getValue().getStorage());
        holders.insert(listed.begin(), listed.end());
    }
    else if (!interfaces::details::isAbsent(held.getError()))
    {
        return interfaces::Unexpected(std::move(held.getError()));
    }
    for (const auto& prim : prims)
    {
        if (holders.count(prim) != 0)
        {
            continue;
        }
        auto own = structure.read(interfaces::Query(prim), attribute);
        if (!own)
        {
            if (interfaces::details::getAbsence(own.getError()) == interfaces::details::Absence::eAttribute)
            {
                return false;
            }
            return interfaces::Unexpected(std::move(own.getError()));
        }
    }
    return true;
}

/**
 * @brief Whether a name that an engine's catalog lists without an entity scope, such as `velocities`, or that only a
 * factory without a catalog may expose, is the selected prims' stage attribute: no selected prim is an entity whose
 * engine's catalog lists the name, as a rigid body's lists `velocities`, and every one declares the attribute through
 * its type or applied schemas or holds it on the stage that @p structure reads.
 * @details A selection of no prim holds nothing to refuse. Only a positive answer makes the name engine data: the
 * failure to read the selection, such as a missing prim or a time beyond the published state, is the call's failure.
 * A listed prim that the stage lists without a path, as World State lists a typeless prim, is selected.
 * @return The answer, or the failure of a read of the selection.
 */
Result<bool> isStageAttributeOf(int64_t stageId,
                                const interfaces::Query& paths,
                                std::string_view attribute,
                                const interfaces::IData& structure,
                                const interfaces::IPrim& schemas)
{
    const auto* listed = interfaces::details::QueryAccess::pathList(paths);
    auto selected = structure.read(paths, "usd-path");
    if (!selected)
    {
        if (!listed && interfaces::details::isAbsent(selected.getError()))
        {
            return true; // the filters select no prim
        }
        if (!listed || interfaces::details::getAbsence(selected.getError()) != interfaces::details::Absence::eAttribute)
        {
            return interfaces::Unexpected(std::move(selected.getError()));
        }
    }
    else if (std::get<Values::StringList>(selected.getValue().getStorage()).empty())
    {
        return true;
    }
    auto found = details::findSchemaDeclarations(paths, attribute, structure, schemas);
    if (!found)
    {
        return interfaces::Unexpected(std::move(found.getError()));
    }
    if (physics::PhysicsContext::catalogsListForEntities(found.getValue().appliedSchemas, attribute, stageId))
    {
        return false;
    }
    std::vector<std::string> lacking;
    for (size_t index = 0; index < found.getValue().prims.size(); ++index)
    {
        if (!found.getValue().declared[index])
        {
            lacking.push_back(found.getValue().prims[index]);
        }
    }
    return lacking.empty() ? Result<bool>(true) : allHold(lacking, attribute, structure);
}

/** @brief How many of the selected prims have an attribute (holdingOf()). */
struct Holding
{
    /** @brief Whether every selected prim has it, as a selection of no prim does. */
    bool all = true;
    /** @brief Whether some selected prim has it. */
    bool some = false;
    /** @brief A selected prim that lacks it, unless every one has it. */
    std::string lacking;
};

/**
 * @brief How many of the selected prims have @p attribute: declare it through their type or applied schemas, or store
 * it on the stage, with or without a value, as createPrimAttribute() leaves it.
 * @return The answer, or the failure of a read of the selection.
 */
Result<Holding> holdingOf(int64_t stageId,
                          const interfaces::Query& paths,
                          std::string_view attribute,
                          const interfaces::IData& structure,
                          const interfaces::IPrim& schemas)
{
    auto found = details::findSchemaDeclarations(paths, attribute, structure, schemas);
    if (!found)
    {
        return interfaces::Unexpected(std::move(found.getError()));
    }
    Holding holding;
    for (size_t index = 0; index < found.getValue().prims.size(); ++index)
    {
        const auto& prim = found.getValue().prims[index];
        bool has = found.getValue().declared[index];
        if (!has)
        {
            try
            {
                static_cast<void>(runs::getPrimAttributeTypeName(stageId, prim, std::string(attribute)));
                has = true;
            }
            catch (const ::isaacsim::common::exceptions::AttributeNameError&)
            {
            }
            catch (const std::exception& error)
            {
                return interfaces::Unexpected(interfaces::Status{ StatusCode::eInvalidArgument, error.what(), {} });
            }
        }
        holding.some = holding.some || has;
        if (!has && holding.all)
        {
            holding.all = false;
            holding.lacking = prim;
        }
    }
    return holding;
}

/**
 * @brief Who owns an attribute's data on the selected prims: an unscoped name that an engine's catalog lists, such as
 * `velocities`, is engine data on entities whose catalog lists it and on prims that neither declare nor hold it, and a
 * stage attribute elsewhere, such as on points. A name that only a factory without a catalog may expose is decided the
 * same way, so it is engine data where no selected prim declares or holds it.
 * @return The owner, never physics::FieldOwner::eBody or physics::FieldOwner::eUnknown, or the failure of a read of
 * the selection.
 */
Result<physics::FieldOwner> classifyFor(int64_t stageId,
                                        std::string_view attribute,
                                        const interfaces::Query& paths,
                                        const interfaces::IData& structure,
                                        const interfaces::IPrim& schemas)
{
    const auto owner = physics::PhysicsContext::classifyField(attribute, stageId);
    if (owner != physics::FieldOwner::eBody && owner != physics::FieldOwner::eUnknown)
    {
        return owner;
    }
    const auto stage = isStageAttributeOf(stageId, paths, attribute, structure, schemas);
    if (!stage)
    {
        return interfaces::Unexpected(stage.getError());
    }
    return stage.getValue() ? physics::FieldOwner::eStage : physics::FieldOwner::eEngine;
}

/**
 * @brief Whether an attribute is engine data on the selected prims, as classifyFor() decides it, or a write-only
 * masked field, which is the engine's also where no engine is registered. Where the selection cannot be read, the
 * name alone decides, so the write gets the refusal it would get without a simulation.
 */
bool isEngineData(int64_t stageId,
                  std::string_view attribute,
                  const interfaces::Query& paths,
                  const interfaces::IData& structure,
                  const interfaces::IPrim& schemas)
{
    if (physics::PhysicsContext::isMaskedField(attribute))
    {
        return true;
    }
    const auto owner = classifyFor(stageId, attribute, paths, structure, schemas);
    return owner ? owner.getValue() == physics::FieldOwner::eEngine :
                   physics::PhysicsContext::classifyField(attribute, stageId) == physics::FieldOwner::eEngine;
}

/**
 * @brief Who owns the data a write hands to a run: as classifyFor() decides it, except that a write-only masked field
 * (physics::PhysicsContext::isMaskedField()), which no prim can be read for, is decided by its name alone: engine data
 * where an engine's catalog names it, and otherwise the stage's, which converts it.
 */
Result<physics::FieldOwner> classifyWrite(int64_t stageId,
                                          std::string_view attribute,
                                          const interfaces::Query& paths,
                                          const interfaces::IData& structure,
                                          const interfaces::IPrim& schemas)
{
    if (physics::PhysicsContext::isMaskedField(attribute))
    {
        return physics::PhysicsContext::classifyField(attribute, stageId) == physics::FieldOwner::eEngine ?
                   physics::FieldOwner::eEngine :
                   physics::FieldOwner::eStage;
    }
    return classifyFor(stageId, attribute, paths, structure, schemas);
}

/**
 * @brief Who owns an attribute's data in what a run published: the stage for the rigid-body poses stored in, or
 * derived from, the published state, the engine for those poses when physics publishes no transforms, and otherwise as
 * classifyFor() classifies the attribute on the selected prims.
 */
Result<physics::FieldOwner> publishedOwner(int64_t stageId,
                                           std::string_view attribute,
                                           const interfaces::Query& paths,
                                           const interfaces::IData& structure,
                                           const interfaces::IPrim& schemas)
{
    if (attribute == g_kRigidBodyPoses)
    {
        return manager::details::publishesTransforms(stageId) ? physics::FieldOwner::eStage :
                                                                physics::FieldOwner::eEngine;
    }
    return classifyFor(stageId, attribute, paths, structure, schemas);
}

/**
 * @brief Refusal of a query with a predicate that a USD context resolves itself rather than testing a stored attribute,
 * such as `has("xform:local:translation")`, which selects every Xformable prim (usd::details::isConvertedForRun()),
 * where a context serves the published state: World State would test a stored attribute of that name instead.
 * @return The refusal; no value for a query without such a predicate.
 */
std::optional<interfaces::Status> refuseResolvedPredicate(const interfaces::Query& paths)
{
    for (const auto& predicate : interfaces::details::QueryAccess::predicates(paths))
    {
        if (predicate.operation == interfaces::details::QueryOperation::eHas &&
            usd::details::isConvertedForRun(predicate.attribute))
        {
            return interfaces::Status{ StatusCode::eNotSupported,
                                       "A query on '" + predicate.attribute +
                                           "', which the stage resolves itself, cannot select from the state a "
                                           "simulation published; select the prims by path",
                                       {} };
        }
    }
    return std::nullopt;
}

/**
 * @brief The failure of a read of a name that the published state cannot serve: a transform attribute a USD context
 * generates, or engine data on the selected prims (publishedOwner()), refused as refuseEngineData() describes.
 * @return The failure, which is also that of a read of the selection; no value when the published state serves the
 * name.
 */
std::optional<interfaces::Status> refusePublished(int64_t stageId,
                                                  std::string_view attribute,
                                                  const interfaces::Query& paths,
                                                  const interfaces::IData& structure,
                                                  const interfaces::IPrim& schemas,
                                                  std::optional<interfaces::Timestamp> time,
                                                  bool running)
{
    if (auto generated = refuseGeneratedTransform(attribute))
    {
        return generated;
    }
    const auto owner = publishedOwner(stageId, attribute, paths, structure, schemas);
    if (!owner)
    {
        return owner.getError();
    }
    if (owner.getValue() == physics::FieldOwner::eEngine)
    {
        return refuseEngineData(attribute, time, running);
    }
    return std::nullopt;
}

/**
 * @brief Values that World State read, in the layout of a stage read and of its kind for a selection of no prim: an
 * empty string list, as a USD context returns for the attributes that the published state serves.
 */
Result<Values> inStageLayout(Result<Values> values)
{
    if (values)
    {
        const auto* numbers = std::get_if<isaacsim::common::array::Array>(&values.getValue().getStorage());
        if (numbers && numbers->ndim() > 0 && numbers->shape().shape().front() == 0)
        {
            return Values(Values::StringList{});
        }
    }
    return runs::toStageLayout(std::move(values));
}

/**
 * @brief A dense read of World State with its rows' types checked (details::checkRowTypes()): one read can give a row
 * another prim's type, which the prims' declarations refuse.
 */
Result<Values> checkPublishedRows(Result<Values> values,
                                  int64_t stageId,
                                  const interfaces::Query& paths,
                                  std::string_view attribute,
                                  std::optional<interfaces::Timestamp> time,
                                  const interfaces::IData& structure,
                                  const interfaces::IPrim& schemas)
{
    return details::checkRowTypes(
        std::move(values), paths, attribute, structure, schemas,
        [&](const interfaces::Query& prims)
        { return runs::toStageLayout(runs::readPublished(stageId, prims, attribute, time)); },
        details::RowLayout::ePublished);
}

/**
 * @brief Refusal of a value that a table cannot hold: text, or several arrays per prim, as a table of the published
 * state refuses them.
 */
interfaces::Unexpected refuseTableValue(const std::string& attribute)
{
    return interfaces::Unexpected(interfaces::Status{ StatusCode::eNotSupported,
                                                      "Multi-attribute reads do not support attribute '" + attribute +
                                                          "', which is not one numeric array per prim",
                                                      { { "attribute", attribute } } });
}

/**
 * @brief Refuse a write of a name reserved for simulation input (`isaacsim:input:`) at the call, on every route.
 * @return Success, or StatusCode::eInvalidArgument naming the attribute.
 */
Result<void> refuseReservedInput(std::string_view attribute)
{
    namespace progression = interfaces::details::progression;
    if (!progression::isReservedInputName(attribute))
    {
        return {};
    }
    return interfaces::Unexpected(interfaces::Status{ interfaces::StatusCode::eInvalidArgument,
                                                      progression::reservedInputMessage(attribute),
                                                      { { "attribute", std::string(attribute) } } });
}

/**
 * @brief Whether a table may serve a column of an attribute from the values the stage stores under its name: not
 * structure (`usd-`), not an attribute that the context converts or generates from others
 * (usd::details::isConvertedForRun()), not a progression value of a simulation, and not a native selector pattern.
 */
bool servesStoredValues(const std::string& attribute)
{
    return !interfaces::details::isStructuralAttribute(attribute) && !usd::details::isConvertedForRun(attribute) &&
           !interfaces::details::progression::isReservedAttributeName(attribute) &&
           attribute.find('*') == std::string::npos;
}

/**
 * @brief Checks that a table selects each prim and names each attribute once, as a table of the published state
 * requires.
 * @return Success, or StatusCode::eInvalidArgument naming the repeated path or attribute.
 */
Result<void> checkTableSelection(const std::vector<std::string>& paths, const std::vector<std::string>& attributes)
{
    std::set<std::string_view> seen;
    for (const auto& path : paths)
    {
        if (!seen.insert(path).second)
        {
            return interfaces::Unexpected(
                interfaces::Status{ StatusCode::eInvalidArgument, "Path '" + path + "' is repeated", {} });
        }
    }
    seen.clear();
    for (const auto& attribute : attributes)
    {
        if (attribute.empty() || !seen.insert(attribute).second)
        {
            return interfaces::Unexpected(interfaces::Status{
                StatusCode::eInvalidArgument, "Attribute '" + attribute + "' is empty or repeated", {} });
        }
    }
    return {};
}

/**
 * @brief Finds the type that every prim of a selection that stores an attribute stores it with, as the stage names it.
 * @param[in] stageId Stage of the prims.
 * @param[in] paths The prims.
 * @param[in] attribute The attribute.
 * @param[out] mixed When given, set to whether the prims store different types.
 * @param[in] forWrite True to name the stored layout as writers lay values out by it, a declared string's ids as
 * `uint64` (getStoredPrimAttributeTypeName()); false to name it as reads present it.
 * @return The type name; an empty one when no prim stores the attribute; no value when the prims store different types,
 * or a type that cannot be looked up or has no name.
 */
std::optional<std::string> findStoredType(int64_t stageId,
                                          const std::vector<std::string>& paths,
                                          const std::string& attribute,
                                          bool* mixed = nullptr,
                                          bool forWrite = false)
{
    std::string shared;
    for (const auto& path : paths)
    {
        std::string stored;
        try
        {
            stored = forWrite ? runs::getStoredPrimAttributeTypeName(stageId, path, attribute) :
                                runs::getPrimAttributeTypeName(stageId, path, attribute);
        }
        catch (const ::isaacsim::common::exceptions::AttributeNameError&)
        {
            continue; // a schema fallback, if any
        }
        catch (const std::exception&)
        {
            return std::nullopt;
        }
        if (stored.empty() || (!shared.empty() && stored != shared))
        {
            if (mixed)
            {
                *mixed = !stored.empty();
            }
            return std::nullopt;
        }
        shared = std::move(stored);
    }
    return shared;
}

/**
 * @brief Whether untyped values hold several numbers per row, which a run that creates the attribute from them stores
 * as an array whatever type the prims' schemas declare.
 */
bool hasSeveralNumbersPerRow(const Values& values)
{
    const auto* numbers = std::get_if<isaacsim::common::array::Array>(&values.getStorage());
    return numbers && numbers->size() != values.getBatchSize();
}

/**
 * @brief Whether every listed prim that stores an attribute stores it with a type, so that a write named with it is
 * not refused for the type: also when no prim stores it.
 * @param[in] typeName The type, in OV Sim Data API spelling, such as `float3`.
 */
bool storesOnly(int64_t stageId,
                const std::vector<std::string>& paths,
                const std::string& attribute,
                const std::string& typeName)
{
    const auto stored = findStoredType(stageId, paths, attribute, nullptr, true);
    return stored && (stored->empty() || details::toValuesTypeName(*stored) == typeName);
}

/**
 * @brief Whether a row read for a column holds a value of the type its prims store, as a stage read gives one: numbers
 * that the type names without converting them, as many as one value of the type has components, or, for an array type,
 * a multiple of them. Physics can serve an attribute in another type than the stage stores.
 * @param[in] row The row of one prim.
 * @param[in] typeName The stored type, in OV Sim Data API spelling, such as `float3_array`.
 */
bool holdsType(const isaacsim::common::array::Array& row, const std::string& typeName)
{
    constexpr std::string_view arraySuffix = "_array";
    const std::string_view name(typeName);
    const bool array = name.size() > arraySuffix.size() && name.substr(name.size() - arraySuffix.size()) == arraySuffix;
    const auto components = runs::valueComponents(array ? name.substr(0, name.size() - arraySuffix.size()) : name);
    const auto typed = interfaces::details::nameValuesType(Values(row), typeName);
    const auto* numbers = typed ? std::get_if<isaacsim::common::array::Array>(&typed->getStorage()) : nullptr;
    if (!components || *components <= 0 || !numbers || !(numbers->dtype() == row.dtype()))
    {
        return false;
    }
    const auto count = static_cast<size_t>(*components);
    return array ? row.size() % count == 0 : row.size() == count;
}

/**
 * @brief Names live values of listed prims with the type that every prim stores the attribute with, for a call scope
 * that asks for it (`isaacsim::common::exceptions::details::CallScopeReads::nameStoredTypes`), as a table names a
 * column (LocalContext::readAttributes()): not for rows that schema fallbacks fill alone, nor for the `uint64` layout,
 * nor for values that do not hold the type.
 * @param[in] values The values read, or the read's failure, which is returned as it is.
 * @param[in] stageId Stage of the prims.
 * @param[in] paths The listed prims.
 * @param[in] attribute The attribute.
 * @return The values, named when the prims store one type that they hold; StatusCode::eInvalidArgument when the prims
 * store the attribute with different types of one layout, which one dense read returns as one unnamed array.
 */
Result<Values> nameStoredType(Result<Values> values,
                              int64_t stageId,
                              const std::vector<std::string>& paths,
                              const std::string& attribute)
{
    if (!values)
    {
        return values;
    }
    bool mixed = false;
    const auto stored = findStoredType(stageId, paths, attribute, &mixed);
    if (mixed)
    {
        return interfaces::Unexpected(interfaces::Status{
            StatusCode::eInvalidArgument, "The prims store '" + attribute + "' with different types", {} });
    }
    if (!stored || stored->empty() || *stored == "uint64" || *stored == "uint64[]")
    {
        return values;
    }
    const auto typeName = details::toValuesTypeName(*stored);
    const auto* numbers = std::get_if<isaacsim::common::array::Array>(&values.getValue().getStorage());
    const bool holds = numbers ? numbers->ndim() == 0 ? holdsType(*numbers, typeName) :
                                                        numbers->shape()[0] > 0 && holdsType(numbers->at(0), typeName) :
                                 !std::holds_alternative<Values::ArrayList>(values.getValue().getStorage()) &&
                                     interfaces::details::nameValuesType(values.getValue(), typeName).has_value();
    if (holds)
    {
        values.getValue().setTypeName(typeName);
    }
    return values;
}

/**
 * @brief The time of the latest state that the simulation over a stage published, which bounds a table composed from
 * the stage while nothing runs from below: its latest completed time while paused, the activation's time inside one.
 * @return The time; zero before the first start, or without a simulation that publishes into the stage.
 */
interfaces::Timestamp readPublishedTime(int64_t stageId)
{
    // A table of no prim and no attribute reads only the published state's time.
    const auto table = runs::readPublishedAttributes(stageId, interfaces::Query(std::vector<std::string>{}), {}, {});
    return table ? table.getValue().time : 0;
}

/**
 * @brief Whether a write outside a participant during a run is for the engine, which the stage does not take as input:
 * engine data, or a world pose, which the running engine does not take from the stage.
 */
bool isEngineWrite(std::string_view attribute, physics::FieldOwner owner)
{
    return interfaces::details::isPackedWorldPose(attribute) || owner == physics::FieldOwner::eEngine;
}

/**
 * @brief Refusal of a batch of engine data written outside a participant during a run that physics does not take as one
 * write, with the `simulation_running` detail and without the scalar-fallback detail: split, its columns could be
 * applied at different physics steps, or as input to the run.
 */
interfaces::Status refuseRunningBatch(std::string message)
{
    auto status = interfaces::details::makeSimulationRunning({});
    status.message = std::move(message);
    return status;
}

/**
 * @brief Whether physics did not find what a read outside a participant during a run asked for, physics-owned or not,
 * which a caller could otherwise take for an attribute to derive from the stage.
 */
bool missesLive(const interfaces::Status& status)
{
    return status.code == StatusCode::eNotFound || interfaces::details::isAbsent(status);
}

/**
 * @brief The failure of a read of engine data outside a participant during a run from the engine's current state: what
 * physics does not find is refused with the `simulation_running` detail, as the published state refuses engine data;
 * other failures are returned as they are.
 */
interfaces::Status refuseLiveRead(std::string_view attribute, interfaces::Status status)
{
    return missesLive(status) ? interfaces::details::makeSimulationRunning(attribute) : std::move(status);
}

/**
 * @brief The failure of a group of engine data read outside a participant during a run as one read: one that physics
 * does not find, or does not read as one (StatusCode::eNotSupported), is refused with the `simulation_running` detail
 * and without the scalar-fallback detail, since its columns read one at a time could come from different physics steps,
 * and the stage would answer engine data with its own values; a refusal of the read's form
 * (physics::refusesReadForm()), which no state resolves, and other failures are returned as they are.
 */
interfaces::Status refuseLiveGroup(interfaces::Status status)
{
    const bool unread = missesLive(status) || interfaces::details::allowsScalarFallback(status) ||
                        (status.code == StatusCode::eNotSupported && !physics::refusesReadForm(status));
    if (!unread)
    {
        return status;
    }
    return refuseRunningBatch("Physics does not read these attributes as one read while the simulation runs: " +
                              status.message + "; read them in a participant, or once the simulation is paused");
}

/**
 * @brief Refusal of a run input of a structural (`usd-`) attribute, which is read-only.
 * @return StatusCode::eInvalidArgument for a structural attribute; no value otherwise.
 */
std::optional<interfaces::Status> refuseStructuralInput(std::string_view attribute)
{
    if (!interfaces::details::isStructuralAttribute(attribute))
    {
        return std::nullopt;
    }
    return interfaces::Status{ StatusCode::eInvalidArgument,
                               "Attribute '" + std::string(attribute) + "' is read-only",
                               {} };
}

/**
 * @brief Refusal of a batch column that the run takes only on its own, as a single write takes it: a column that a
 * single write converts, or ragged values.
 * @return StatusCode::eNotSupported with the scalar-fallback detail.
 */
Result<void> refuseBatchColumn(std::string_view attribute)
{
    return interfaces::Unexpected(interfaces::details::allowScalarFallback(interfaces::Status{
        StatusCode::eNotSupported,
        "A batch takes '" + std::string(attribute) + "' only as the stage stores it; write it on its own",
        {} }));
}

/**
 * @brief Whether the simulation over a stage has fixed its run's mapping from times to input positions, as it does at
 * its first start; before, the run takes untimed writes from outside its activations as the stage takes them.
 */
bool hasRunMapping(int64_t stageId)
{
    const auto name = interfaces::details::progression::getAttributeSchema(
                          interfaces::details::progression::Attribute::eTimeZeroOrdinal)
                          .name;
    const auto value = runs::readProgression(
        stageId, interfaces::Query(std::string(interfaces::details::progression::g_kRootPrimPath)), name, std::nullopt);
    return value && value->hasValue();
}

/**
 * @brief Whether the simulation registered for a stage, @p access, has not started a run over it yet and still can:
 * an untimed write then authors the stage, or is the run's input at time zero where no selected prim has the
 * attribute.
 */
bool beforeFirstStart(int64_t stageId, const runs::IRunAccess& access)
{
    return isaacsim::usd::ovstage::runInputId(stageId) == 0 && !hasRunMapping(stageId) && access.beforeFirstStart();
}

/** @brief Whether a simulation that publishes into a stage has not started a run over it yet and still can. */
bool beforeFirstStart(int64_t stageId)
{
    const auto found = runs::lookupRunAccess(stageId);
    return found.access && found.publication == runs::RunPublication::eStage && beforeFirstStart(stageId, *found.access);
}

/**
 * @brief Refusal of numbers handed to a run whose rows do not match the paths it writes, which the run would repeat.
 * @param[in] paths Number of paths written.
 * @param[in] rows The rows given, such as their count.
 * @return StatusCode::eInvalidArgument.
 */
Result<void> refuseRunInputRows(size_t paths, const std::string& rows)
{
    return interfaces::Unexpected(
        interfaces::Status{ StatusCode::eInvalidArgument,
                            "Expected " + std::to_string(paths) + " values, got " + rows +
                                "; numeric values are not broadcast while a simulation runs over the stage",
                            {} });
}

/**
 * @brief Checks that values handed to a run as input hold one row per path, as UsdContext::write() requires of a write
 * during a run, which would otherwise repeat a single row for every path: text one entry per path, or one string for
 * every path, and numbers one row per path.
 * @details The row count alone does not tell a column of one number per prim, in any shape, such as `(3,)` or `(3, 1)`,
 * from one vector of as many numbers as there are prims, which the run repeats for every prim of a vector attribute,
 * such as three numbers for the `float3` of three prims; the first prim's stored value, or the type it was declared
 * with when it holds none yet, tells them apart. A caller holds the route, so the read does not overlap a
 * publication.
 * @param[in] paths Prims written.
 * @param[in] attribute Attribute name.
 * @param[in] values Values written.
 * @param[in] stage Stage the run publishes into.
 * @param[in] asGiven Whether the run stores the attribute as given, as at an explicit time, also one that a write
 * without a time converts (usd::details::isConvertedForRun()).
 * @return Success, or StatusCode::eInvalidArgument for values whose rows do not match the explicit path list.
 */
Result<void> checkRunInputRows(const interfaces::Query& paths,
                               std::string_view attribute,
                               const Values& values,
                               const usd::UsdContext& stage,
                               bool asGiven)
{
    const auto* listed = interfaces::details::QueryAccess::pathList(paths);
    // Text has one entry per path; one string is taken for every path of a path list that has any, as a single write
    // takes it.
    const auto* single = std::get_if<std::string>(&values.getStorage());
    const auto* strings = std::get_if<Values::StringList>(&values.getStorage());
    const auto* nested = std::get_if<Values::NestedStringList>(&values.getStorage());
    if (listed && (single || strings || nested))
    {
        const auto count = single ? size_t{ 1 } : strings ? strings->size() : nested->size();
        if (count != listed->size() && !(!nested && count == 1 && !listed->empty()))
        {
            return interfaces::Unexpected(interfaces::Status{ StatusCode::eInvalidArgument,
                                                              "Expected " + std::to_string(listed->size()) +
                                                                  " values, got " + std::to_string(count),
                                                              {} });
        }
        return {};
    }
    const auto* input = std::get_if<isaacsim::common::array::Array>(&values.getStorage());
    // A write that the stage converts, such as of a local translation, takes the rows its conversion takes.
    const bool converted = usd::details::isConvertedForRun(attribute);
    if (!listed || !input || (converted && !asGiven))
    {
        return {};
    }
    if (values.getBatchSize() != listed->size())
    {
        return refuseRunInputRows(listed->size(), std::to_string(values.getBatchSize()));
    }
    if (listed->size() < 2)
    {
        return {};
    }
    // The run lays the numbers out by the type the prim stores under the name, or declares when it holds no value yet;
    // an attribute the prim lacks the run creates from the values.
    const auto checkStoredType = [&]() -> Result<void>
    {
        std::optional<int64_t> components;
        try
        {
            components = runs::valueComponents(
                runs::getStoredPrimAttributeTypeName(stage.getStageId(), listed->front(), std::string(attribute)));
        }
        catch (const std::exception&)
        {
            return {};
        }
        if (!components || *components != static_cast<int64_t>(input->size()))
        {
            return {};
        }
        return refuseRunInputRows(listed->size(), "one value of " + std::to_string(input->size()) + " numbers");
    };
    // The stage reads a converted name as it generates it, not as the column stored under that name.
    if (converted)
    {
        return checkStoredType();
    }
    const auto stored = stage.read(interfaces::Query(listed->front()), attribute);
    const auto* sample = stored ? std::get_if<isaacsim::common::array::Array>(&stored.getValue().getStorage()) : nullptr;
    // An attribute that createPrimAttribute() declared without a value reads no row.
    if (!stored || (sample && sample->ndim() > 0 && sample->shape()[0] == 0))
    {
        return checkStoredType();
    }
    // One prim's stored vector reads as one row of its lanes, (1, lanes); an array attribute reads with its elements on
    // a further axis, which the run does not repeat, and a scalar as one number.
    if (!sample || sample->ndim() != 2 || sample->shape()[0] != 1 || sample->size() != input->size())
    {
        return {};
    }
    return refuseRunInputRows(listed->size(), "one value of " + std::to_string(input->size()) + " numbers");
}

/**
 * @brief Refusal of run input of a transform attribute that a USD context generates from the transforms the stage
 * stores, which the run takes only as they are; checked before the attribute is classified, which would read it.
 * @param[in] attribute Attribute name.
 * @return StatusCode::eNotSupported naming what to write instead; no value for another attribute.
 */
std::optional<interfaces::Status> refuseGeneratedInput(std::string_view attribute)
{
    if (!usd::details::isGeneratedTransform(attribute))
    {
        return std::nullopt;
    }
    const bool reset = attribute == "xform:op-order:reset";
    return interfaces::Status{ StatusCode::eNotSupported,
                               "'" + std::string(attribute) +
                                   "' is generated from the transforms the stage stores, which the run takes only as "
                                   "they are; " +
                                   (reset ? "the stage keeps no operation order, so there is nothing to write in "
                                            "its place" :
                                            "write the local matrix 'omni:xform'"),
                               {} };
}

/**
 * @brief Refusal of a one-step force that the engine of the stage's run does not apply, such as `forces` where Newton
 * applies `apply-forces`, written while the run is in progress, paused or not: the stage would take it as input that
 * nothing applies.
 * @details A force is an unscoped or entity-scoped name (`rigid-body:`, `articulation:`, ...) whose operation
 * details::isForce() names; a name in another namespace, such as `controller:forces`, is the stage's. The engine is the
 * one the run bound its engine writes to (physics::PhysicsContext::classifyFieldForEngine()); without a bound run, as
 * before the first step, after the run ends or when physics joined from another process, nothing is refused. The check
 * relies on the engine's attribute catalogs: a name that only a factory without a catalog may expose is not refused. A
 * name that every selected prim declares or holds is the stage's own attribute. The caller holds the context's write
 * lock shared.
 * @param[in] paths Selected prims.
 * @param[in] attribute Attribute name.
 * @param[in] boundEngine Returns the registered name of the engine the run bound its engine writes to, if any; called
 * only for a force name.
 * @param[in] stageId Stage the run simulates.
 * @param[in] structure Data that the selection is read from.
 * @param[in] schemas Context whose schema registry gives declarations.
 * @return StatusCode::eNotSupported, or the failure of a read of the selection; success for any other write.
 */
template <typename BoundEngine>
Result<void> refuseUnservedForce(const interfaces::Query& paths,
                                 std::string_view attribute,
                                 const BoundEngine& boundEngine,
                                 int64_t stageId,
                                 const interfaces::IData& structure,
                                 const interfaces::IPrim& schemas)
{
    const auto scope = interfaces::details::entityScope(attribute);
    const auto operation = scope.empty() ? attribute : attribute.substr(scope.size() + 1);
    if (operation.find(':') != std::string_view::npos || !details::isForce(operation))
    {
        return {};
    }
    const std::optional<std::string> engine = boundEngine();
    if (!engine || physics::PhysicsContext::classifyFieldForEngine(attribute, *engine) != physics::FieldOwner::eStage)
    {
        return {};
    }
    const auto holding = holdingOf(stageId, paths, attribute, structure, schemas);
    if (!holding || holding.getValue().all)
    {
        return holding ? Result<void>() : Result<void>(interfaces::Unexpected(holding.getError()));
    }
    return interfaces::Unexpected(interfaces::Status{
        StatusCode::eNotSupported,
        "The physics engine simulating the stage does not apply the force '" + std::string(attribute) +
            "'; write a force that its engine lists, such as 'apply-forces' or 'apply-forces-and-torques-at-position'",
        {} });
}

/**
 * @brief The time the published state of a simulation over a stage completes: the time of the latest state it
 * published once that time's whole cycle is sealed, the time before while the cycle is still being published. A
 * caller holds the route, so the state does not change meanwhile.
 * @details While the simulation pauses, this is the time its Simulation::getCurrentTime() reports. During a run it can
 * be later: the simulation confirms a time only after the cycle that publishes it is sealed and its lease released.
 * @param[in] stageId Stage the simulation publishes into.
 * @return The time; no value while it is zero, as before the first start, or without a simulation that publishes into
 * the stage.
 */
std::optional<interfaces::Timestamp> readCompletedTime(int64_t stageId)
{
    const auto latest = readPublishedTime(stageId);
    // A table at a time reads the end of that time's cycle, so it fails while the cycle is still being published.
    const bool complete =
        latest > 0 && runs::readPublishedAttributes(stageId, interfaces::Query(std::vector<std::string>{}), {}, latest);
    const auto completed = complete ? latest : latest - 1;
    return completed > 0 ? std::optional<interfaces::Timestamp>(completed) : std::nullopt;
}

/**
 * @brief The time of the published state that a write handed to the run is planned over, other than a whole world pose
 * written alone that the engine declines: the completed time (readCompletedTime()) for a body field, the only write
 * planned over published data, and no value otherwise.
 */
std::optional<interfaces::Timestamp> readPlanSource(int64_t stageId, std::string_view attribute)
{
    return bodies::isBodyField(attribute) ? readCompletedTime(stageId) : std::nullopt;
}

/**
 * @brief Copies values that may borrow a caller's buffer, such as a Python array's, so that a change of the buffer
 * while a write waits, without the interpreter lock, leaves the write as it was called.
 * @param[in] values Values to copy.
 * @return The values with their arrays copied, and text as it is, which they always own.
 */
Values ownValues(const Values& values)
{
    if (const auto* numbers = std::get_if<isaacsim::common::array::Array>(&values.getStorage()))
    {
        Values copy(numbers->copy());
        copy.setTypeName(values.getTypeName());
        return copy;
    }
    if (const auto* arrays = std::get_if<Values::ArrayList>(&values.getStorage()))
    {
        Values::ArrayList copies;
        copies.reserve(arrays->size());
        for (const auto& item : *arrays)
        {
            copies.push_back(item.copy());
        }
        Values copy(std::move(copies));
        copy.setTypeName(values.getTypeName());
        return copy;
    }
    return values;
}

/**
 * @brief The published types and applied schemas (`usd-prim-type`, `usd-schemas`) of explicit prims at the latest
 * published state of a stage, kept so that reads of several attributes of a prim read its structure once.
 * @details A read is kept only when it succeeded at a state that was the latest sealed one (its ordinal is the write
 * floor) while no tracked structural write was unsealed (the stage's structure watermark is at or below that floor).
 * It answers a later read of the same prims only while that is still so at the same ordinal, as the state each read
 * selects shows: no later state was sealed, and the native state at a sealed ordinal does not change. A miss is the
 * read an unkept read makes. Exact for every writer that keeps the simulation's writer contract, except within the
 * brief window between another writer's native write and its seal or its report of foreign output, and under injected
 * native faults. Raw native use of the stage outside that contract, such as a write map held open on a structure
 * column, is not tracked: a kept read keeps answering with the last sealed structure. Thread-safe; the lock is held
 * only to find, copy or store a read.
 */
class StructureMemo
{
public:
    /**
     * @brief Reads @p attribute, `usd-prim-type` or `usd-schemas`, of a nonempty explicit path list @p listed, as
     * runs::readPublished() does.
     */
    Result<Values> read(int64_t stageId,
                        const interfaces::Query& paths,
                        const std::vector<std::string>& listed,
                        std::string_view attribute,
                        std::optional<interfaces::Timestamp> time)
    {
        if (m_bypass.load(std::memory_order_relaxed) || listed.size() > s_kMaximumPaths)
        {
            return runs::readPublished(stageId, paths, attribute, time);
        }
        // The state the read selects decides whether a kept read answers it; a miss reads that same state.
        bool hit = false;
        std::optional<runs::details::PublishedState> state;
        auto values = runs::details::readPublished(
            stageId, paths, attribute, time, state,
            [&](const runs::details::PublishedState& selected)
            {
                auto kept = _answers(selected) ? _find(stageId, selected.ordinal, listed, attribute) : std::nullopt;
                hit = kept.has_value();
                return kept;
            });
        if (hit)
        {
            m_hits.fetch_add(1, std::memory_order_relaxed);
            return values;
        }
        m_misses.fetch_add(1, std::memory_order_relaxed);
        if (values && state && _answers(*state) && _holdsRows(values.getValue(), attribute, listed.size()))
        {
            _store(stageId, state->ordinal, listed, attribute, values.getValue());
        }
        return values;
    }

    /** @brief Forgets every kept read. */
    void clear()
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_entries.clear();
        m_paths = 0;
        m_stageId = -1;
    }

    /** @brief Sets whether reads skip the memo and read as runs::readPublished() does; for tests. */
    void bypass(bool skip)
    {
        m_bypass.store(skip, std::memory_order_relaxed);
    }

    /** @brief The reads answered from the memo and the reads it made; for tests. */
    std::pair<size_t, size_t> counts() const
    {
        return { m_hits.load(std::memory_order_relaxed), m_misses.load(std::memory_order_relaxed) };
    }

private:
    /** @brief Whether reads at a state may be kept and answered: the latest sealed one, with no tracked change open. */
    static bool _answers(const runs::details::PublishedState& state)
    {
        return state.floor > 0 && state.ordinal == state.floor && state.structureWatermark <= state.floor;
    }

    /** @brief Whether @p values hold one row per prim, of the kind a read of @p attribute gives. */
    static bool _holdsRows(const Values& values, std::string_view attribute, size_t prims)
    {
        if (attribute == g_kPrimTypeAttribute)
        {
            const auto* types = std::get_if<Values::StringList>(&values.getStorage());
            return types && types->size() == prims;
        }
        const auto* schemas = std::get_if<Values::NestedStringList>(&values.getStorage());
        return schemas && schemas->size() == prims;
    }

    /** @brief The kept reads of one path list: its types and its applied schemas, each once it has been read. */
    struct Kept
    {
        std::optional<Values> types;
        std::optional<Values> schemas;

        std::optional<Values>& of(std::string_view attribute)
        {
            return attribute == g_kPrimTypeAttribute ? types : schemas;
        }
    };

    /** @brief A copy of the kept read of @p attribute of @p listed at @p ordinal of @p stageId, or no value. */
    std::optional<Values> _find(int64_t stageId,
                                uint64_t ordinal,
                                const std::vector<std::string>& listed,
                                std::string_view attribute)
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (m_stageId != stageId || m_ordinal != ordinal)
        {
            return std::nullopt;
        }
        const auto found = m_entries.find(listed);
        return found == m_entries.end() ? std::nullopt : found->second.of(attribute);
    }

    /**
     * @brief Keeps a read of a state, replacing the kept reads of another state or, past the bounds, all of them.
     * @details A read of an older state than the kept ones is dropped: it could not answer, since a kept read answers
     * only at the latest sealed state and floors only grow. A path list counts once toward the bounds, however many
     * of its reads are kept.
     */
    void _store(int64_t stageId,
                uint64_t ordinal,
                const std::vector<std::string>& listed,
                std::string_view attribute,
                Values values)
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (m_stageId == stageId && ordinal < m_ordinal)
        {
            return;
        }
        if (m_stageId != stageId || ordinal != m_ordinal)
        {
            m_entries.clear();
            m_paths = 0;
            m_stageId = stageId;
            m_ordinal = ordinal;
        }
        if (const auto found = m_entries.find(listed); found != m_entries.end())
        {
            found->second.of(attribute) = std::move(values);
            return;
        }
        if (m_entries.size() >= s_kMaximumEntries || m_paths + listed.size() > s_kMaximumPaths)
        {
            m_entries.clear();
            m_paths = 0;
        }
        m_entries.emplace(listed, Kept{}).first->second.of(attribute) = std::move(values);
        m_paths += listed.size();
    }

    /** @brief Most path lists kept, and most paths of all kept path lists together. */
    static constexpr size_t s_kMaximumEntries = 4096;
    static constexpr size_t s_kMaximumPaths = 65536;

    std::mutex m_mutex;
    int64_t m_stageId = -1;
    uint64_t m_ordinal = 0;
    std::map<std::vector<std::string>, Kept> m_entries;
    size_t m_paths = 0;
    std::atomic<size_t> m_hits{ 0 };
    std::atomic<size_t> m_misses{ 0 };
    std::atomic<bool> m_bypass{ false };
};

/**
 * @brief The data that a simulation published, as World State stores it, at one time or the latest.
 * @details Serves derived poses, schema fallbacks and classification the structure and values they need. The caller
 * holds the route's lease, or is in an activation, so its reads see one published state. The types and applied schemas
 * of explicit prims are read through the context's StructureMemo.
 */
class StoredData final : public interfaces::IData
{
public:
    StoredData(int64_t stageId, std::optional<interfaces::Timestamp> time, StructureMemo& memo)
        : m_stageId(stageId), m_time(time), m_memo(memo)
    {
    }

    Result<Values> read(const interfaces::Query& paths,
                        std::string_view attribute,
                        std::optional<interfaces::Timestamp> /*time*/ = std::nullopt) const override
    {
        const auto* listed = interfaces::details::QueryAccess::pathList(paths);
        if ((attribute == g_kPrimTypeAttribute || attribute == g_kSchemasAttribute) && listed && !listed->empty() &&
            !interfaces::details::progression::selectsReservedPrim(paths))
        {
            return m_memo.read(m_stageId, paths, *listed, attribute, m_time);
        }
        return runs::readPublished(m_stageId, paths, attribute, m_time);
    }

    Result<interfaces::AttributeTable> readAttributes(const interfaces::Query& paths,
                                                      const std::vector<std::string>& attributes,
                                                      std::optional<interfaces::Timestamp> /*time*/) const override
    {
        return runs::readPublishedAttributes(m_stageId, paths, attributes, m_time);
    }

    Result<void> write(const interfaces::Query& /*paths*/,
                       std::string_view /*attribute*/,
                       Values /*values*/,
                       std::optional<interfaces::Timestamp> /*time*/ = std::nullopt) override
    {
        return readOnly();
    }

private:
    int64_t m_stageId;
    std::optional<interfaces::Timestamp> m_time;
    StructureMemo& m_memo;
};

/**
 * @brief The data that a simulation published, as a context reads it while a run is in progress or at a time: in the
 * stage's layout, with a rigid-body pose as stored, or derived from the published transforms where none is, and the
 * schema fallbacks of unauthored attributes, refusing the engine data that the run does not publish.
 */
class PublishedData final : public interfaces::IData
{
public:
    /**
     * @param[in] schemas Context whose schema registry gives declarations and fallbacks.
     * @param[in] stageId Stage the simulation publishes to.
     * @param[in] running Whether a run is in progress, which refuses engine data with the `simulation_running`
     * detail.
     */
    PublishedData(const interfaces::IPrim& schemas, int64_t stageId, bool running, StructureMemo& memo, bool checked = true)
        : m_schemas(schemas), m_stageId(stageId), m_running(running), m_memo(memo), m_checked(checked)
    {
    }

    /**
     * @copydoc interfaces::IData::readColumns
     * @details The rows' types are not checked (details::checkRowTypes()) for a read of some columns.
     */
    Result<Values> readColumns(const interfaces::Query& paths,
                               std::string_view attribute,
                               const std::vector<int64_t>& columns,
                               std::optional<interfaces::Timestamp> time = std::nullopt) const override
    {
        const PublishedData unchecked(m_schemas, m_stageId, m_running, m_memo, false);
        return unchecked.interfaces::IData::readColumns(paths, attribute, columns, time);
    }

    /** @copydoc interfaces::IData::read */
    Result<Values> read(const interfaces::Query& paths,
                        std::string_view attribute,
                        std::optional<interfaces::Timestamp> time = std::nullopt) const override
    {
        if (auto refused = refuseResolvedPredicate(paths))
        {
            return interfaces::Unexpected(std::move(*refused));
        }
        const StoredData stored(m_stageId, time, m_memo);
        if (derivesPoses(m_stageId, attribute))
        {
            ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.context.local");
            ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "LocalContext.readPublishedPoses");
            const bodies::BodyFieldData poses(
                stored,
                [this](const interfaces::Query& selection, std::string_view name, auto at)
                { return runs::readPublished(m_stageId, selection, name, at); },
                time);
            return poses.readField(paths, attribute);
        }
        if (auto refused = refusePublished(m_stageId, attribute, paths, stored, m_schemas, time, m_running))
        {
            return interfaces::Unexpected(std::move(*refused));
        }
        auto values = inStageLayout(runs::readPublished(m_stageId, paths, attribute, time));
        if (values)
        {
            return m_checked ?
                       checkPublishedRows(std::move(values), m_stageId, paths, attribute, time, stored, m_schemas) :
                       values;
        }
        if (!interfaces::details::isAbsent(values.getError()))
        {
            return values;
        }
        // World State stores only the authored attributes of some prims, where OpenUSD reads the schema fallback.
        return details::readSchemaFallbacks(
            std::move(values), paths, attribute, stored, m_schemas,
            [&](const interfaces::Query& prim)
            { return runs::toStageLayout(runs::readPublished(m_stageId, prim, attribute, time)); },
            details::RowLayout::ePublished);
    }

    Result<void> write(const interfaces::Query& /*paths*/,
                       std::string_view /*attribute*/,
                       Values /*values*/,
                       std::optional<interfaces::Timestamp> /*time*/ = std::nullopt) override
    {
        return readOnly();
    }

private:
    const interfaces::IPrim& m_schemas;
    int64_t m_stageId;
    bool m_running;
    StructureMemo& m_memo;
    bool m_checked;
};

/** @brief Reads the stage through a function that takes the context's lock for each read, as a structure provider. */
class StageReads final : public interfaces::IData
{
public:
    explicit StageReads(std::function<Result<Values>(const interfaces::Query&, std::string_view)> read)
        : m_read(std::move(read))
    {
    }

    /** @copydoc interfaces::IData::read */
    Result<Values> read(const interfaces::Query& paths,
                        std::string_view attribute,
                        std::optional<interfaces::Timestamp> /*time*/ = std::nullopt) const override
    {
        return m_read(paths, attribute);
    }

    Result<void> write(const interfaces::Query& /*paths*/,
                       std::string_view /*attribute*/,
                       Values /*values*/,
                       std::optional<interfaces::Timestamp> /*time*/ = std::nullopt) override
    {
        return readOnly();
    }

private:
    std::function<Result<Values>(const interfaces::Query&, std::string_view)> m_read;
};

} // namespace

class LocalContext::Impl
{
public:
    /// The context, as a call scope names the provider that a call was issued to
    /// (exceptions::details::CallTarget::provider).
    const void* provider = nullptr;
    std::shared_ptr<usd::UsdContext> openUsd = usd::makeUsdContext(usd::Backend::eOpenUsd);
    std::shared_ptr<usd::UsdContext> ovStage = usd::makeUsdContext(usd::Backend::eOvStage);
    /// Set in the simulation phase only. Read through physicsContext() and replaced atomically, since close() may
    /// overlap other calls.
    std::shared_ptr<physics::PhysicsContext> physics;
    /// The publisher of the stage's physics state, which every context in the simulation phase over the stage shares;
    /// set with physics, and replaced atomically.
    std::shared_ptr<details::PhysicsPublisher> publisher;
    /// The published structure reads of the context's stage, which its published reads share.
    mutable StructureMemo structureMemo;
    std::mutex schemaMutex; ///< Guards schemaAttributes.
    /// Held shared by the context's OVStage operations, and exclusively by a write that creates schema attributes,
    /// retries and rolls back, and by close().
    mutable std::shared_mutex writeMutex;
    /** @brief Types that writes during a run name, for the attributes the run creates; a thread-safe cache. */
    mutable details::CreationTypes creationTypes;
    /// The schema attributes of each prim type and applied API schemas looked up, by the schema registry.
    std::map<std::pair<std::string, std::vector<std::string>>, Result<std::vector<interfaces::SchemaAttribute>>> schemaAttributes;

    ~Impl()
    {
        releasePublication();
    }

    std::shared_ptr<physics::PhysicsContext> physicsContext() const
    {
        return std::atomic_load(&physics);
    }

    /** @brief Enters the simulation phase over the OVStage stage: physics data, and publication of physics state. */
    void enterSimulation(int64_t stageId)
    {
        std::atomic_store(&publisher, details::sharePhysicsPublisher(stageId));
        std::atomic_store(&physics, physics::makePhysicsContext(stageId));
    }

    /** @brief Drops the context's entries in the stage's publish set, and its share of the stage's publisher. */
    void releasePublication()
    {
        if (const auto released = std::atomic_exchange(&publisher, std::shared_ptr<details::PhysicsPublisher>{}))
        {
            released->getSet().release(provider);
        }
    }

    bool isSimulating() const noexcept
    {
        return physicsContext() != nullptr;
    }

    /**
     * @brief Gets the USD stage of the current phase.
     */
    usd::UsdContext& getStage() const noexcept
    {
        return isSimulating() ? *ovStage : *openUsd;
    }

    /**
     * @brief Calls an operation on the OpenUSD stage when authoring, or on physics with the OVStage stage as fallback
     * when simulating.
     * @details The call receives the concrete context, so it can use any interface that the context implements. A
     * physics failure that carries the physics::g_kPhysicsOwnedDetail detail is returned without the fallback.
     * @param[in] call Operation to call.
     * @param[in] keepPrecondition Whether a physics precondition failure is returned when the stage reports the
     * attribute or operation as missing; a caller that tries further fallbacks keeps it itself.
     */
    template <class Call>
    auto forward(const Call& call, bool keepPrecondition = true) const
    {
        const auto engine = physicsContext();
        if (!engine)
        {
            return call(*openUsd);
        }
        auto result = call(*engine);
        if (result || physics::isPhysicsOwned(result.getError()))
        {
            return result;
        }
        std::shared_lock<std::shared_mutex> shared(writeMutex);
        return keepPrecondition ? resolveFallback(std::move(result), call(*ovStage)) :
                                  chooseFallback(std::move(result), call(*ovStage));
    }

    /**
     * @brief Calls an operation on the USD stage of the current phase, holding the OVStage lock when simulating.
     */
    template <class Call>
    auto onStage(const Call& call) const
    {
        if (!isSimulating())
        {
            return call(*openUsd);
        }
        std::shared_lock<std::shared_mutex> shared(writeMutex);
        return call(*ovStage);
    }

    /**
     * @brief Checks that physics serves every column of a batch; no other provider takes batches.
     * @details Fails with StatusCode::eNotSupported outside the simulation phase, at an explicit time, for a column
     * without an explicit path list and for an attribute that physics does not serve, and with any failure of
     * PhysicsContext::hasAttribute(). A column with an empty path list is left for physics to accept or refuse.
     * @tparam Columns Range of batch columns.
     * @tparam Selection Callable that maps a column to a tuple of its paths and attribute name.
     * @param[in] columns Columns of the batch.
     * @param[in] time Requested time, if any.
     * @param[in] selection Returns the paths and attribute name of a column.
     * @param[in] provider The simulation a run's engine writes are bound to (boundProvider()), whose engine is asked
     * instead of the selected one; null to ask the selected engine.
     * @return The physics data context to take the batch.
     */
    template <class Columns, class Selection>
    Result<std::shared_ptr<physics::PhysicsContext>> checkPhysicsBatch(const Columns& columns,
                                                                       std::optional<interfaces::Timestamp> time,
                                                                       const Selection& selection,
                                                                       const physics::EngineProvider* provider = nullptr) const
    {
        const auto unsupported = [](std::string message)
        {
            return interfaces::Unexpected(interfaces::details::allowScalarFallback(
                interfaces::Status{ StatusCode::eNotSupported, std::move(message) }));
        };
        auto engine = physicsContext();
        if (!engine)
        {
            return unsupported("Grouped reads and writes need the simulation phase");
        }
        if (time)
        {
            return unsupported("Grouped reads and writes do not support an explicit time");
        }
        for (const auto& column : columns)
        {
            const auto [paths, attribute] = selection(column);
            const auto* listed = interfaces::details::QueryAccess::pathList(paths);
            if (!listed)
            {
                return unsupported("Grouped reads and writes need explicit paths");
            }
            if (listed->empty())
            {
                continue;
            }
            auto served =
                provider ? engine->hasAttribute(*provider, paths, attribute) : engine->hasAttribute(paths, attribute);
            if (!served)
            {
                auto error = std::move(served.getError());
                if (!physics::isPhysicsOwned(error) && error.code == StatusCode::ePreconditionFailed)
                {
                    error = interfaces::details::allowScalarFallback(std::move(error));
                }
                return interfaces::Unexpected(std::move(error));
            }
            if (!served.getValue())
            {
                return unsupported("Physics does not serve '" + std::string(attribute) + "'; read or write it on its own");
            }
        }
        return engine;
    }

    /**
     * @brief Keeps a data call synchronized with the simulation over the OVStage stage, for the life of the call.
     * @details Members are released in reverse: the record of the route, then the lease.
     */
    struct Route
    {
        /// The simulation's lease or counted call; none without a simulation, or inside another call of this thread.
        std::optional<runs::RunLease> lease;
        /// Records the lease for calls nested on this thread.
        std::optional<HeldRoute> held;
        /// The run access of the simulation that publishes into the stage, which takes writes at a time; null without.
        std::shared_ptr<runs::IRunAccess> access;
        /// A simulation publishes its data into the stage, so reads at a time and of its progression values go
        /// through World State (runs::readPublished()).
        bool published = false;
        /// A run is in progress and the call is outside its activations, so the call serves the published state, reads
        /// engine data from the engine's current state where the engine simulates the stage in this process
        /// (readEngineLive()) and refuses it elsewhere, and files engine writes for physics' next step.
        bool running = false;
        /// The call took the simulation's lease from outside its activations, not nested in another call.
        bool outside = false;

        /**
         * @brief Whether a read serves the published state: while a run is in progress, at a time, or without one when
         * the call scope asks for it (common::exceptions::details::CallScopeReads::published).
         */
        bool servesPublished(std::optional<interfaces::Timestamp> time) const noexcept
        {
            const auto* scope = ::isaacsim::common::exceptions::details::currentCallScope();
            return running || (published && (time || (scope && scope->reads.published)));
        }
    };

    /**
     * @brief Reads a progression value of the simulation over the stage, which World State serves from the mapping the
     * simulation records, in every state and without its lease.
     * @return No value outside the simulation phase, without a simulation that publishes into the stage, for a name
     * outside the progression protocol (`__sp:`), which a read serves as any other, or for a read of no progression
     * prim; otherwise the read's result.
     */
    std::optional<Result<Values>> readProgression(const interfaces::Query& paths,
                                                  std::string_view attribute,
                                                  std::optional<interfaces::Timestamp> time) const
    {
        if (!isSimulating() || !interfaces::details::progression::isReservedAttributeName(attribute))
        {
            return std::nullopt;
        }
        return runs::readProgression(ovStage->getStageId(), paths, attribute, time);
    }

    /**
     * @brief The engine that serves a read outside a participant during a run from its current state, under the call's
     * lease: where the engine simulates the stage in this process (manager::details::simulatesInProcess()), for a read
     * without a time whose call scope does not ask for the published state, of listed prims, whose every attribute is
     * engine data on them as the published state classifies it (publishedOwner()).
     * @details Any other read takes the published route, which reports its failures in its own order, so an attribute
     * this cannot classify only sends the read there.
     * @return The engine, or null for a read that takes the published route.
     */
    std::shared_ptr<physics::PhysicsContext> liveEngine(const Route& route,
                                                        std::optional<interfaces::Timestamp> time,
                                                        const interfaces::Query& paths,
                                                        const std::vector<std::string_view>& attributes,
                                                        const interfaces::IPrim& schemas) const
    {
        const auto* scope = ::isaacsim::common::exceptions::details::currentCallScope();
        if (!route.running || time || (scope && scope->reads.published) || attributes.empty() ||
            !interfaces::details::QueryAccess::pathList(paths))
        {
            return nullptr;
        }
        auto engine = physicsContext();
        const int64_t stageId = ovStage->getStageId();
        if (!engine || !manager::details::simulatesInProcess(stageId))
        {
            return nullptr;
        }
        const StoredData stored(stageId, std::nullopt, structureMemo);
        for (const auto attribute : attributes)
        {
            if (refuseGeneratedTransform(attribute))
            {
                return nullptr;
            }
            const auto owner = publishedOwner(stageId, attribute, paths, stored, schemas);
            if (!owner || owner.getValue() != physics::FieldOwner::eEngine)
            {
                return nullptr;
            }
        }
        return engine;
    }

    /**
     * @brief The publish set of the context's stage, for reads of physics output names of distinct listed prims, each
     * name once; null for any other read, or outside the simulation phase.
     */
    std::shared_ptr<details::PhysicsPublisher> publisherFor(const interfaces::Query& paths,
                                                            const std::vector<std::string>& fields) const
    {
        const auto* listed = interfaces::details::QueryAccess::pathList(paths);
        if (!listed || listed->empty() || !interfaces::details::QueryAccess::hasDistinctNames(*listed) ||
            !interfaces::details::QueryAccess::hasDistinctNames(fields) ||
            !std::all_of(listed->begin(), listed->end(), interfaces::details::isLiteralPath) ||
            !std::all_of(fields.begin(), fields.end(), interfaces::details::isPhysicsOutputName))
        {
            return nullptr;
        }
        return std::atomic_load(&publisher);
    }

    /**
     * @brief Reads physics output names of listed prims from the rows that physics published into the stage, where
     * those rows are the engine's state now (a fresh hit): a read that liveEngine() sends to the engine gets the same
     * values from them, so it takes them instead.
     * @details The engine generation is sampled before the store reads and checked after them, so an engine change
     * meanwhile is a miss. A selection whose pairs are not all stamped at that generation (PublishSet::isStamped()) is
     * a miss before the store is read. Every row must be the current attachment's publication at that generation, at
     * the ordinal its pair was stamped with (PublishSet::isFresh()), so a pending write, a participant's or a view's
     * write, or an older value is never served as engine state. Every row of a name must have the same nonzero width,
     * since the engine pads a selection of articulations of different DOF counts to the widest. A publisher whose
     * engine does not read on the CPU never stamps a pair, so reads of its stage always miss.
     * @param[out] time When not null, set on a hit to the engine data time of the rows' publication.
     * @return One array of shape (prims, width) per name, on the CPU and unnamed, as the engine reads it; no value for
     * a miss.
     */
    std::optional<std::vector<Values>> readFresh(const interfaces::Query& paths,
                                                 const std::vector<std::string>& fields,
                                                 interfaces::Timestamp* time = nullptr) const
    {
        const auto shared = publisherFor(paths, fields);
        if (!shared)
        {
            return std::nullopt;
        }
        auto& set = shared->getSet();
        const auto& listed = *interfaces::details::QueryAccess::pathList(paths);
        const auto generation = manager::details::engineGeneration();
        // A selection the set cannot serve, which hits being off makes every selection, is a miss before any stage
        // read.
        if (!std::all_of(fields.begin(), fields.end(),
                         [&](const auto& field) { return set.isStamped(field, listed, generation); }))
        {
            return std::nullopt;
        }
        std::vector<Values> columns;
        int64_t published = 0;
        for (const auto& field : fields)
        {
            std::vector<uint64_t> ordinals;
            uint64_t state = 0;
            auto stored = runs::details::readPublished(ovStage->getStageId(), paths, field, ordinals, state);
            if (!stored || !set.isFresh(field, listed, generation, ordinals, &published))
            {
                return std::nullopt;
            }
            // The rows as stored, without the stage's layout: one row of floats per prim. Rows of different widths, as
            // of articulations of different DOF counts, are no array of rank two; the publisher stores no empty row.
            const auto* rows = std::get_if<isaacsim::common::array::Array>(&stored.getValue().getStorage());
            if (!rows || !rows->device().isCpu() || !(rows->dtype() == isaacsim::common::array::Dtype::Float32()) ||
                rows->ndim() != 2)
            {
                return std::nullopt;
            }
            columns.emplace_back(*rows);
        }
        if (manager::details::engineGeneration() != generation)
        {
            return std::nullopt;
        }
        for (const auto& field : fields)
        {
            set.touch(provider, listed, field);
        }
        if (time)
        {
            *time = published;
        }
        return columns;
    }

    /** @brief Adds the selection of a read that physics served to the publish set of the context's stage. */
    void joinRead(const interfaces::Query& paths, const std::vector<std::string>& fields) const
    {
        if (const auto shared = publisherFor(paths, fields))
        {
            for (const auto& field : fields)
            {
                shared->getSet().joinMiss(provider, *interfaces::details::QueryAccess::pathList(paths), field);
            }
        }
    }

    /**
     * @brief Reads engine data outside a participant during a run from the engine's current state, where liveEngine()
     * gives an engine: its state after its last step, with the engine writes applied since, which physics, stepping
     * only under the run's exclusive lease, does not change during the call. The values are copies on the CPU that the
     * call owns, taken while the engine access is held, so a later step or engine call leaves them as read. A call
     * scope that asks for stored types gets them named as a read while nothing runs does. What physics does not find is
     * refused with the `simulation_running` detail (refuseLiveRead()), never read from the stage.
     * @param[in] columns The articulation property's columns to keep, or null for the whole attribute.
     * @param[in] schemas Context whose schema registry gives declarations.
     * @return No value for a read that takes the published route; otherwise the read's result.
     */
    std::optional<Result<Values>> readEngineLive(const Route& route,
                                                 const interfaces::Query& paths,
                                                 std::string_view attribute,
                                                 std::optional<interfaces::Timestamp> time,
                                                 const std::vector<int64_t>* columns,
                                                 const interfaces::IPrim& schemas) const
    {
        const auto engine = liveEngine(route, time, paths, { attribute }, schemas);
        if (!engine)
        {
            return std::nullopt;
        }
        namespace calls = ::isaacsim::common::exceptions::details;
        const auto* outer = calls::currentCallScope();
        const std::vector<std::string> fields{ std::string(attribute) };
        const auto readEngine = [&]
        {
            // The scope keeps the call's own and asks for the copies (PhysicsContext's snapshot), which IData's
            // readColumns() then gathers from.
            auto reads = outer ? outer->reads : calls::CallScopeReads{};
            reads.snapshot = true;
            const auto read = [&]
            {
                return columns ? engine->readColumns(paths, attribute, *columns, std::nullopt) :
                                 engine->read(paths, attribute, std::nullopt);
            };
            // A scope is neither copied nor moved, so each branch holds its own for the read.
            if (outer)
            {
                const auto scope = calls::enterCallScope(outer->deadline, outer->cancelled, outer->target, reads);
                return read();
            }
            const auto scope = calls::enterCallScope(std::nullopt, nullptr, std::nullopt, reads);
            return read();
        };
        // A fresh hit is the engine's read. Only articulation properties are read by columns here, and they are no
        // physics output names, so neither has a hit nor joins the set.
        auto hit = readFresh(paths, fields);
        auto values = hit ? Result<Values>(std::move(hit->front())) : readEngine();
        if (!values)
        {
            return Result<Values>(interfaces::Unexpected(refuseLiveRead(attribute, std::move(values.getError()))));
        }
        if (!hit)
        {
            joinRead(paths, fields);
        }
        if (!outer)
        {
            return values;
        }
        outer->reads.servedLive = true;
        if (!outer->reads.nameStoredTypes || columns || interfaces::details::isStructuralAttribute(attribute))
        {
            return values;
        }
        // The types are looked up while no write declares one, as a paused read's are.
        std::shared_lock<std::shared_mutex> shared(writeMutex);
        return nameStoredType(std::move(values), ovStage->getStageId(),
                              *interfaces::details::QueryAccess::pathList(paths), std::string(attribute));
    }

    /**
     * @brief The engine that reads a group of engine data outside a participant during a run from its current state as
     * one read, where liveEngine() gives one, checked as while the simulation pauses (checkPhysicsBatch()).
     * @return No value for a group that takes the published route; otherwise the engine, or the refusal, with the
     * `simulation_running` detail, of a group that physics does not read as one, also one it serves for part of the
     * selection only (refuseLiveGroup()).
     */
    std::optional<Result<std::shared_ptr<physics::PhysicsContext>>> liveGroupEngine(
        const Route& route,
        std::optional<interfaces::Timestamp> time,
        const interfaces::Query& paths,
        const std::vector<std::string>& attributes,
        const interfaces::IPrim& schemas) const
    {
        if (!liveEngine(route, time, paths, { attributes.begin(), attributes.end() }, schemas))
        {
            return std::nullopt;
        }
        auto engine = checkPhysicsBatch(attributes, time, [&](const auto& name) { return std::tie(paths, name); });
        if (!engine)
        {
            return Result<std::shared_ptr<physics::PhysicsContext>>(
                interfaces::Unexpected(refuseLiveGroup(std::move(engine.getError()))));
        }
        return engine;
    }

    /**
     * @brief Whether the stage's run files engine writes (its journal's state): no value without a run in progress
     * that registered a journal, which is also the state once the run ended; otherwise whether its physics attachment
     * is bound (true), or attached without a binding, so that engine writes are refused (false), or neither yet, or
     * any more (no binding: see fileEngineWrite()).
     */
    enum class RunBinding
    {
        eNone, ///< No run in progress registered a journal, or the run ended: writes take the route without a run.
        eUnbound, ///< Physics has not bound yet, or detached: writes take the route of a run without physics here.
        eBound, ///< Engine writes are filed.
        eRefused, ///< Physics attached without a binding: engine writes are refused.
    };

    /** @brief The stage's run journal and its binding, read once for a write. */
    struct RunJournal
    {
        std::shared_ptr<runs::details::RunCommands> journal;
        runs::details::RunCommandsBinding binding;
    };

    RunJournal runJournal() const
    {
        auto journal = runs::details::findRunCommands(ovStage->getStageId());
        auto binding = journal ? journal->binding() : runs::details::RunCommandsBinding{};
        return { std::move(journal), std::move(binding) };
    }

    static RunBinding runBinding(const RunJournal& run)
    {
        const auto& binding = run.binding;
        return !run.journal || !binding.open ? RunBinding::eNone :
               binding.bound                 ? RunBinding::eBound :
               binding.refused               ? RunBinding::eRefused :
                                               RunBinding::eUnbound;
    }

    /**
     * @brief The simulation the engine writes of the stage's run are bound to, while a run is in progress and its
     * physics attachment bound the run's journal; no value otherwise.
     */
    static std::optional<physics::EngineProvider> boundProvider(const RunJournal& run)
    {
        if (!run.journal || !run.binding.open || !run.binding.bound)
        {
            return std::nullopt;
        }
        return physics::EngineProvider{ run.binding.engine, run.binding.simulationId };
    }

    /** @brief The registered name of the simulation the stage's run bound its engine writes to (boundProvider()). */
    std::optional<std::string> boundEngine() const
    {
        const auto provider = boundProvider(runJournal());
        return provider ? std::optional<std::string>(provider->engine) : std::nullopt;
    }

    /**
     * @brief Files an untimed engine write in the run's journal, for physics to apply before its next step, while a
     * run is in progress and its physics attachment is bound.
     * @details Every check of the write runs first, under the engine access, against the bound simulation
     * (PhysicsContext::prepareWrite()), so a write physics would refuse fails here with the same failure, and nothing
     * is filed. The command owns a copy of the values. Nothing waits for physics to apply it.
     * @param[in] columns The write, or the columns of a batch.
     * @param[in] batch Whether physics applies the columns as one batch.
     * @param[in] run The stage's journal and its binding, read once for the write (runJournal()).
     * @param[out] unbound Optional. Set when nothing is filed because the run's physics has not bound its journal yet,
     * or detached (RunBinding::eUnbound), rather than because no run is in progress.
     * @return No value when nothing is filed because no run's journal is open and bound: the caller writes as it does
     * without a run, which is the route after a run ends, before physics attaches and after it detaches. Otherwise
     * success once filed, the check's failure, or the refusal with the `simulation_running` detail of a run whose
     * physics attached without a binding.
     */
    std::optional<Result<void>> fileEngineWrite(physics::PhysicsContext& engine,
                                                const std::vector<interfaces::AttributeWrite>& columns,
                                                bool batch,
                                                const RunJournal& run,
                                                bool* unbound = nullptr) const
    {
        const auto& journal = run.journal;
        if (!journal)
        {
            return std::nullopt;
        }
        const auto& binding = run.binding;
        if (!binding.open)
        {
            return std::nullopt;
        }
        if (columns.empty())
        {
            return Result<void>{};
        }
        if (!binding.bound)
        {
            if (!binding.refused)
            {
                if (unbound)
                {
                    *unbound = true;
                }
                return std::nullopt;
            }
            // Only engine data is refused: a stage attribute takes the route without a run.
            const auto& attribute = columns.front().attribute;
            if (!batch && !interfaces::details::isPackedWorldPose(attribute) &&
                physics::PhysicsContext::classifyField(attribute, ovStage->getStageId()) == physics::FieldOwner::eStage)
            {
                return std::nullopt;
            }
            auto refused = interfaces::details::makeSimulationRunning(columns.front().attribute);
            refused.message = "'" + columns.front().attribute +
                              "' is refused during this run: its physics engine attached without a simulation that "
                              "engine writes can be bound to, or after another physics attachment";
            return Result<void>(interfaces::Unexpected(std::move(refused)));
        }
        ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.context.local");
        ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "LocalContext.fileEngineWrite");
        const physics::EngineProvider provider{ binding.engine, binding.simulationId };
        const auto& first = columns.front();
        auto prepared = batch ? engine.prepareBatch(provider, columns) :
                                engine.prepareWrite(provider, first.paths, first.attribute, first.values);
        if (!prepared)
        {
            return Result<void>(interfaces::Unexpected(std::move(prepared.getError())));
        }
        auto write = std::make_shared<details::FiledWrite>();
        write->batch = batch;
        write->columns.reserve(columns.size());
        for (const auto& column : columns)
        {
            write->columns.push_back({ column.paths, column.attribute, ownValues(column.values) });
        }
        auto command = details::makeRunCommand(std::move(write));
        // A command this one supersedes is destroyed here, outside the journal's lock.
        std::shared_ptr<void> superseded;
        const auto appended = journal->tryAppend(command, binding.generation, superseded);
        if (appended == runs::details::RunCommandAppend::eAppended)
        {
            return Result<void>{};
        }
        // The run ended, or physics detached, since the binding was read: the write takes the route for that state.
        if (unbound && appended != runs::details::RunCommandAppend::eClosed)
        {
            *unbound = true;
        }
        return std::nullopt;
    }

    /**
     * @brief Writes engine data or a world pose (isEngineWrite()) outside a participant during a run: while the run's
     * physics attachment is bound, it is filed (fileEngineWrite()) for physics to apply before its next step; once the
     * run's journal closed, nothing steps any more, and it goes to the engine at once, under the call's lease. Before
     * physics binds, after it detaches, where the engine does not simulate the stage in this process
     * (manager::details::simulatesInProcess()), or once the context has closed, it is declined, as it is where physics
     * does not find the selected prims (StatusCode::eNotFound without the physics-owned detail), before physics applies
     * anything. A declined world pose
     * is input to the run (writeTimedInput()): a whole pose at the earliest open input position, planned over the
     * latest published state at the call, and a position or orientation alone at the input position after the
     * completed state (readCompletedTime()), planned over that state, which the run refuses once it is sealed. Other
     * declined data is refused with the `simulation_running` detail, since the stage does not take it during a run
     * either. Other failures of physics are returned as they are.
     * @details Lock order: the lease, then the engine (PhysicsContext's one call at a time), then, in an engine or view
     * implemented in Python, the interpreter lock; both waits release a Python caller's interpreter lock.
     * @param[in] access The run access of the simulation that publishes into the stage.
     * @param[in] values Values, owned by the call for a world pose (LocalContext::write()).
     */
    Result<void> writeEngineField(runs::IRunAccess& access,
                                  const interfaces::Query& paths,
                                  std::string_view attribute,
                                  Values values) const
    {
        const bool pose = interfaces::details::isPackedWorldPose(attribute);
        const auto declined = [&]() -> Result<void>
        {
            if (!pose)
            {
                return interfaces::Unexpected(interfaces::details::makeSimulationRunning(attribute));
            }
            // A whole pose is planned over the latest published state, which reads at the write floor serve while
            // the call's lease is held: nothing is retained above it. A state before the floor, such as the completed
            // state while a step is in progress, can no longer hold a value that the step changed since.
            if (!interfaces::details::isPartialPose(attribute, values))
            {
                return writeTimedInput(access, paths, attribute, std::move(values), /*time=*/std::nullopt,
                                       /*source=*/std::nullopt);
            }
            // A position or orientation alone is merged into the completed state, so it takes the next input
            // position, which a run that sealed it refuses, rather than a later one, where it would restore the other
            // component over input queued in between. Before any step completed, that is position 1, for the same
            // reason, rather than the earliest open position.
            const auto completed = readCompletedTime(ovStage->getStageId());
            return writeTimedInput(access, paths, attribute, std::move(values), completed.value_or(0) + 1, completed);
        };
        const auto engine = physicsContext();
        bool unbound = false;
        if (engine)
        {
            if (auto filed = fileEngineWrite(
                    *engine, { { paths, std::string(attribute), values } }, false, runJournal(), &unbound))
            {
                if (!*filed && filed->getError().code == StatusCode::eNotFound &&
                    !physics::isPhysicsOwned(filed->getError()))
                {
                    return declined();
                }
                return std::move(*filed);
            }
        }
        if (!engine || unbound || !manager::details::simulatesInProcess(ovStage->getStageId()))
        {
            return declined();
        }
        // Physics receives a copy of a pose, so the values are still available for the run's input.
        auto written = engine->write(paths, attribute, pose ? values : std::move(values), std::nullopt);
        if (!written && written.getError().code == StatusCode::eNotFound && !physics::isPhysicsOwned(written.getError()))
        {
            return declined();
        }
        return written;
    }

    /**
     * @brief Files a batch of engine data and world poses outside a participant during a run as one command, which
     * physics applies as one write before its next step (checkPhysicsBatch()); a batch whose columns
     * physics does not serve at every listed path is refused with the `simulation_running` detail, without the
     * scalar-fallback detail, since its columns written one at a time could be applied at different physics steps.
     * Other failures of physics, such as setters that cannot commit together, are returned as while the simulation
     * pauses.
     */
    Result<void> writeEngineBatch(const std::vector<interfaces::AttributeWrite>& writes) const
    {
        const auto run = runJournal();
        const auto provider = boundProvider(run);
        auto engine = checkPhysicsBatch(
            writes, std::nullopt, [](const auto& write) { return std::tie(write.paths, write.attribute); },
            provider ? &*provider : nullptr);
        if (!engine)
        {
            if (interfaces::details::allowsScalarFallback(engine.getError()))
            {
                return interfaces::Unexpected(refuseRunningBatch(
                    "Physics does not take this batch of engine data as one write while the simulation runs: " +
                    engine.getError().message + "; write it in a participant, or once the simulation is paused"));
            }
            return interfaces::Unexpected(engine.getError());
        }
        bool unbound = false;
        if (auto filed = fileEngineWrite(*engine.getValue(), writes, true, run, &unbound))
        {
            return std::move(*filed);
        }
        if (unbound)
        {
            return interfaces::Unexpected(refuseRunningBatch(
                "Physics no longer takes engine data during this run; write it once the simulation is paused"));
        }
        return engine.getValue()->writeBatch(writes);
    }

    /**
     * @brief Writes a batch outside a participant during a run: a batch of stage attributes is handed to the run as one
     * input, and a batch of engine data and world poses (isEngineWrite()) is filed as one command for physics' next
     * step (writeEngineBatch()), where physics in this process bound the run's writes.
     * @details The columns are checked in order, and the first one refused decides the refusal, before anything is
     * queued or written: structural columns and values without one row per path with StatusCode::eInvalidArgument,
     * generated transforms and forces that the run's engine does not apply (refuseUnservedForce()) with
     * StatusCode::eNotSupported, engine data other than world poses with the
     * `simulation_running` detail where the engine does not simulate the stage here, a column of the stage and one for
     * the engine in one
     * batch with the `simulation_running` detail, as the stage takes its columns at the run's next input and physics
     * its engine columns as a command, and other stage columns that a single write converts, other than articulation
     * properties, and ragged columns, with StatusCode::eNotSupported and the scalar-fallback detail. An articulation
     * property is converted into the joint and link attributes the stage stores, as its single write converts it
     * (convertArticulationInput()). Where the engine does not simulate the stage here, a world pose is stage input, as
     * its single write is: once the stage's lock is released, it is planned over the published state its single write
     * reads (planRunInput()), and a batch that poses a prim while another column moves it or an ancestor is refused
     * (refusePosesOfMovedPrims()); a batch with a position or orientation alone is input at the next input position,
     * as that single write is, and otherwise at the earliest open one. The stage columns are typed as a single write
     * types them (writeTypedInput()).
     * @param[in] access The run access of the simulation that runs.
     * @param[in] writes The batch.
     * @param[in] schemas Context whose schema registry gives declarations.
     */
    Result<void> writeRunningBatch(runs::IRunAccess& access,
                                   const std::vector<interfaces::AttributeWrite>& writes,
                                   const interfaces::IPrim& schemas)
    {
        auto& stage = *ovStage;
        std::vector<interfaces::AttributeWrite> input;
        // World poses that no engine here takes, which are planned as their single writes are, once the lock is
        // released.
        std::vector<interfaces::AttributeWrite> poses;
        bool engineColumns = false;
        bool stageColumns = false;
        // Decided before the stage's lock, as for a single write.
        const auto binding = runBinding(runJournal());
        const auto bound = [this] { return boundEngine(); };
        const bool live = binding == RunBinding::eBound || binding == RunBinding::eRefused ||
                          (binding == RunBinding::eNone && manager::details::simulatesInProcess(stage.getStageId()));
        const auto mixed = []
        {
            return interfaces::Unexpected(refuseRunningBatch(
                "A batch that writes stage attributes and engine data while the simulation runs is refused: the stage "
                "takes its columns as input to the run, and physics its engine columns as a command; write them "
                "separately"));
        };
        {
            std::shared_lock<std::shared_mutex> shared(writeMutex);
            // The columns are checked in order, so the first one refused here decides the refusal; the run checks the
            // values of the whole batch after these.
            // Whether a column after the one at an index is engine data, which a batch with stage columns cannot be
            // split around, as the stage and physics take their columns by different routes.
            const auto engineLater = [&](size_t index)
            {
                return std::any_of(
                    writes.begin() + static_cast<std::ptrdiff_t>(index) + 1, writes.end(),
                    [&](const interfaces::AttributeWrite& later)
                    {
                        // Structure and generated transforms are refused on their own, never engine data.
                        if (refuseStructuralInput(later.attribute) || refuseGeneratedInput(later.attribute))
                        {
                            return false;
                        }
                        const auto owner =
                            classifyWrite(stage.getStageId(), later.attribute, later.paths, stage, schemas);
                        return owner && isEngineWrite(later.attribute, owner.getValue());
                    });
            };
            input.reserve(writes.size());
            for (size_t index = 0; index < writes.size(); ++index)
            {
                const auto& write = writes[index];
                if (auto structural = refuseStructuralInput(write.attribute))
                {
                    return interfaces::Unexpected(std::move(*structural));
                }
                if (auto generated = refuseGeneratedInput(write.attribute))
                {
                    return interfaces::Unexpected(std::move(*generated));
                }
                const auto owner = classifyWrite(stage.getStageId(), write.attribute, write.paths, stage, schemas);
                if (!owner)
                {
                    return interfaces::Unexpected(owner.getError());
                }
                // A force that no engine of the stage applies would be stage input that nothing applies.
                if (auto refused =
                        refuseUnservedForce(write.paths, write.attribute, bound, stage.getStageId(), stage, schemas);
                    !refused)
                {
                    return refused;
                }
                if (isEngineWrite(write.attribute, owner.getValue()))
                {
                    if (!live)
                    {
                        // Without an engine here, a world pose is stage input, as its single write is
                        // (writeEngineField()); other engine data is refused.
                        if (!interfaces::details::isPackedWorldPose(write.attribute))
                        {
                            return interfaces::Unexpected(interfaces::details::makeSimulationRunning(write.attribute));
                        }
                        stageColumns = true;
                        poses.push_back(write);
                        continue;
                    }
                    if (stageColumns)
                    {
                        return mixed();
                    }
                    engineColumns = true;
                    continue;
                }
                if (engineColumns)
                {
                    return mixed();
                }
                stageColumns = true;
                if (usd::details::isConvertedArticulationWrite(write.attribute))
                {
                    auto converted = convertArticulationInput(write);
                    if (!converted)
                    {
                        return interfaces::Unexpected(std::move(converted.getError()));
                    }
                    for (auto& column : converted.getValue())
                    {
                        input.push_back(std::move(column));
                    }
                    continue;
                }
                // A masked articulation field is left for the run, which refuses it, ragged or not, as it refuses the
                // single write.
                if (interfaces::details::isMaskedArticulationField(write.attribute))
                {
                    input.push_back(write);
                    continue;
                }
                // A single write converts these columns into the attributes the stage stores, or keeps a row of each
                // length; one input of columns takes them as they are.
                if (usd::details::isConvertedForRun(write.attribute) ||
                    std::holds_alternative<Values::ArrayList>(write.values.getStorage()))
                {
                    if (live && engineLater(index))
                    {
                        return mixed();
                    }
                    return refuseBatchColumn(write.attribute);
                }
                if (auto rows = checkRunInputRows(write.paths, write.attribute, write.values, stage, false); !rows)
                {
                    return rows;
                }
                input.push_back(write);
            }
        }
        if (engineColumns)
        {
            return writeEngineBatch(writes);
        }
        if (poses.empty())
        {
            return writeTypedInput(access, input, std::nullopt, schemas);
        }
        // Each pose is planned over the published state its single write reads, a whole pose over the latest and a
        // position or orientation alone over the completed state, so a pose of a prim that another column moves would
        // be placed under the old transform. A batch has one input time: a position or orientation alone takes the
        // next input position, as its single write does, and the batch with it.
        if (auto moved = refusePosesOfMovedPrims(writes); !moved)
        {
            return moved;
        }
        const auto completed = readCompletedTime(ovStage->getStageId());
        bool partial = false;
        for (const auto& pose : poses)
        {
            const bool alone = interfaces::details::isPartialPose(pose.attribute, pose.values);
            partial = partial || alone;
            auto planned = planRunInput(pose, alone ? completed : std::nullopt);
            if (!planned)
            {
                return interfaces::Unexpected(std::move(planned.getError()));
            }
            for (auto& column : planned.getValue())
            {
                input.push_back(std::move(column));
            }
        }
        const auto at = partial ? std::optional<interfaces::Timestamp>(completed.value_or(0) + 1) : std::nullopt;
        return writeTypedInput(access, input, at, schemas);
    }

    /**
     * @brief Hands a batch to the run as one input, all or none, with the types that the prims' schemas declare named
     * as a single write names them (details::CreationTypes), since the run creates the attributes it lacks from the
     * values; a column of several numbers per row keeps its named type only where no prim stores the attribute with
     * another type. When the run refuses the named types before queuing anything, as a prim stores an attribute of text
     * or one number per row with another type than declared, the batch is written again as given, as a single write
     * is.
     * @param[in] access The run access of the simulation that publishes into the stage.
     * @param[in] input The batch, whose values the caller owns.
     * @param[in] time Time at which the run takes the batch, or no value for its earliest open input position.
     * @param[in] schemas Context whose schema registry gives the declarations.
     * @return Success, or the run's refusal.
     */
    Result<void> writeTypedInput(runs::IRunAccess& access,
                                 const std::vector<interfaces::AttributeWrite>& input,
                                 std::optional<interfaces::Timestamp> time,
                                 const interfaces::IPrim& schemas) const
    {
        const auto run = isaacsim::usd::ovstage::runInputId(ovStage->getStageId());
        if (!run)
        {
            return access.writeInputBatch(input, time);
        }
        std::vector<interfaces::AttributeWrite> typed;
        bool named = false;
        {
            std::shared_lock<std::shared_mutex> shared(writeMutex);
            typed.reserve(input.size());
            for (const auto& write : input)
            {
                auto values = creationTypes.name(write.paths, write.attribute, write.values, *ovStage, schemas, run);
                // Refused for a column of several numbers per row, the batch would be written as given, and the
                // other columns would lose their declared types.
                if (values && hasSeveralNumbersPerRow(write.values) &&
                    !storesOnly(ovStage->getStageId(), *interfaces::details::QueryAccess::pathList(write.paths),
                                write.attribute, *values->getTypeName()))
                {
                    values.reset();
                }
                named = named || values.has_value();
                typed.push_back({ write.paths, write.attribute, values ? std::move(*values) : write.values });
            }
        }
        if (!named)
        {
            return access.writeInputBatch(input, time);
        }
        auto queued = access.writeInputBatch(typed, time);
        if (!queued && queued.getError().code == StatusCode::eInvalidArgument &&
            queued.getError().details.count("mutation_started") == 0)
        {
            return access.writeInputBatch(input, time);
        }
        return queued;
    }

    /**
     * @brief The prims a write selects, for a conversion that takes them by path: its path list, or the prims the
     * stage selects for its query.
     */
    Result<std::vector<std::string>> selectedPaths(const interfaces::Query& paths) const
    {
        if (const auto* listed = interfaces::details::QueryAccess::pathList(paths))
        {
            return *listed;
        }
        auto selected = ovStage->read(paths, "usd-path");
        if (!selected)
        {
            return interfaces::Unexpected(std::move(selected.getError()));
        }
        const auto* names = std::get_if<Values::StringList>(&selected.getValue().getStorage());
        if (!names)
        {
            return interfaces::Unexpected(interfaces::Status{ StatusCode::eInternalError, "Expected prim paths", {} });
        }
        return *names;
    }

    /**
     * @brief Converts a write of an articulation property (usd::details::isConvertedArticulationWrite()) into the joint
     * and link attributes the stage stores, as an untimed write during a run converts it, before its rows are checked:
     * the conversion repeats one row of a whole field, and checks the shape of a masked one. Each attribute it yields
     * is checked as a stored column (checkRunInputRows()). The caller holds writeMutex.
     * @return The writes, none for an edit that selects no cell; or the error of the conversion or of a row check.
     */
    Result<std::vector<interfaces::AttributeWrite>> convertArticulationInput(const interfaces::AttributeWrite& write) const
    {
        auto paths = selectedPaths(write.paths);
        if (!paths)
        {
            return interfaces::Unexpected(std::move(paths.getError()));
        }
        auto converted = usd::details::convertArticulationWrite(
            ovStage->getStageId(), paths.getValue(), write.attribute, write.values);
        if (!converted)
        {
            return converted;
        }
        for (const auto& column : converted.getValue())
        {
            if (auto rows = checkRunInputRows(column.paths, column.attribute, column.values, *ovStage, true); !rows)
            {
                return interfaces::Unexpected(std::move(rows.getError()));
            }
        }
        return converted;
    }

    /**
     * @brief The writes the run takes for one write handed to it as input (usd::ovstage::IRunAccess::writeInput()):
     * an articulation property, whole or masked (usd::details::isConvertedArticulationWrite()), converted into the
     * joint and link attributes the stage stores, as an untimed write during a run converts it; a body field
     * (bodies::isBodyField()), a packed world pose or an authored mass field, planned into the attribute it changes,
     * over the state the simulation published at @p source; anything else as given.
     * @details Numbers have one row per path (checkRunInputRows()), a body field's too: one row for every path, or
     * every path a selection selects, with no row repeated. A converted property's rows are
     * those its conversion takes, and the attributes it yields are checked as stored columns. The rows are checked
     * before the plan, so a wrong row count is refused before the plan's own refusals.
     * @param[in] write The write, whose values the caller owns.
     * @param[in] source Time of the published state a body field is planned over, as readPlanSource() gives it, or no
     * value for the latest published state.
     * @return The writes, none for a plan or conversion that changes nothing; or the error of the row check, the
     * conversion or the plan.
     */
    Result<std::vector<interfaces::AttributeWrite>> planRunInput(const interfaces::AttributeWrite& write,
                                                                 std::optional<interfaces::Timestamp> source) const
    {
        const auto& attribute = write.attribute;
        if (usd::details::isConvertedArticulationWrite(attribute))
        {
            std::shared_lock<std::shared_mutex> shared(writeMutex);
            return convertArticulationInput(write);
        }
        const bool bodyField = bodies::isBodyField(attribute);
        {
            std::shared_lock<std::shared_mutex> shared(writeMutex);
            if (auto rows = checkRunInputRows(write.paths, attribute, write.values, *ovStage, !bodyField); !rows)
            {
                return interfaces::Unexpected(std::move(rows.getError()));
            }
        }
        if (!bodyField)
        {
            return std::vector<interfaces::AttributeWrite>{ write };
        }
        const auto stageId = ovStage->getStageId();
        const StoredData stored(stageId, source, structureMemo);
        bodies::BodyFieldData data(
            stored,
            [stageId](const interfaces::Query& selection, std::string_view name, auto at)
            { return runs::readPublished(stageId, selection, name, at); },
            source);
        // A body field has one row, a pose row being the 3, 4 or 7 numbers it takes, for every path the plan selects,
        // which it reads as the plan reads them; a selection that cannot be read fails in the plan.
        if (std::holds_alternative<isaacsim::common::array::Array>(write.values.getStorage()))
        {
            std::optional<size_t> count;
            if (const auto* listed = interfaces::details::QueryAccess::pathList(write.paths))
            {
                count = listed->size();
            }
            else if (const auto selected = data.read(write.paths, "usd-path"))
            {
                if (const auto* names = std::get_if<Values::StringList>(&selected.getValue().getStorage()))
                {
                    count = names->size();
                }
            }
            if (count && write.values.getBatchSize() != *count)
            {
                return interfaces::Unexpected(
                    refuseRunInputRows(*count, std::to_string(write.values.getBatchSize())).getError());
            }
        }
        if (auto planned = data.planWrite(write.paths, attribute, write.values); !planned)
        {
            return interfaces::Unexpected(std::move(planned.getError()));
        }
        if (!data.edit)
        {
            return std::vector<interfaces::AttributeWrite>{};
        }
        return std::vector<interfaces::AttributeWrite>{ *data.edit };
    }

    /**
     * @brief Hands a write to the run (usd::ovstage::IRunAccess::writeInput()) at a time the context chooses, planned
     * or converted as planRunInput() gives it: one write as the run's write, several as one input, all or none.
     * @param[in] access The run access of the simulation that publishes into the stage.
     * @param[in] paths Prims to write.
     * @param[in] attribute Attribute name.
     * @param[in] values Values, owned by the call.
     * @param[in] time Time at which the run takes the write, or no value for its earliest open input position.
     * @param[in] source Time of the published state the plan reads (planRunInput()).
     * @param[in] schemas Context whose schema registry names the declared types of untyped values, as an untimed write
     * names them (writeTypedInput() for several writes); no value hands the writes over as planned.
     * @return Success, or the error of the plan or the run.
     */
    Result<void> writeTimedInput(runs::IRunAccess& access,
                                 const interfaces::Query& paths,
                                 std::string_view attribute,
                                 Values values,
                                 std::optional<interfaces::Timestamp> time,
                                 std::optional<interfaces::Timestamp> source,
                                 const interfaces::IPrim* schemas = nullptr) const
    {
        auto planned = planRunInput({ paths, std::string(attribute), std::move(values) }, source);
        if (!planned)
        {
            return interfaces::Unexpected(std::move(planned.getError()));
        }
        const auto& writes = planned.getValue();
        if (writes.size() != 1)
        {
            return schemas ? writeTypedInput(access, writes, time, *schemas) : access.writeInputBatch(writes, time);
        }
        const auto& write = writes.front();
        if (const auto run = isaacsim::usd::ovstage::runInputId(ovStage->getStageId()); schemas && run)
        {
            std::optional<Values> typed;
            {
                std::shared_lock<std::shared_mutex> shared(writeMutex);
                typed = creationTypes.name(write.paths, write.attribute, write.values, *ovStage, *schemas, run);
            }
            // Refused before it is queued, as a prim stores the attribute with another type, it is written as given,
            // as an untimed write is.
            if (typed)
            {
                auto queued = access.writeInput(write.paths, write.attribute, *typed, time);
                if (queued || queued.getError().code != StatusCode::eInvalidArgument ||
                    queued.getError().details.count("mutation_started") != 0)
                {
                    return queued;
                }
            }
        }
        return access.writeInput(write.paths, write.attribute, write.values, time);
    }

    /**
     * @brief Refuses a batch that poses a prim in one column while another column changes the transform of that prim or
     * of an ancestor: its packed world pose, its local matrix `omni:xform` or the name the stage stores it under,
     * `omni:fabric:localMatrix`, its world matrix `omni:fabric:worldMatrix`, its `omni:resetXformStack` or
     * `omni:fabric:resetXformStack`, or its `xformOp` attributes or their order. Each pose is planned over the state
     * before the batch, so it would be placed under the old transform; one column plans a prim and its ancestors
     * together.
     * @details Checks each posed prim and its ancestors against the prims the other columns move, in time proportional
     * to the posed prims and their depth; a batch with fewer than two such columns, or none of packed poses, is not
     * read.
     * @return Success; StatusCode::eInvalidArgument for such a batch; or the failure to select a column's prims.
     */
    Result<void> refusePosesOfMovedPrims(const std::vector<interfaces::AttributeWrite>& writes) const
    {
        const auto movesPrims = [](std::string_view attribute)
        {
            return interfaces::details::isPackedWorldPose(attribute) || attribute == "omni:xform" ||
                   attribute == "omni:fabric:localMatrix" || attribute == "omni:fabric:worldMatrix" ||
                   attribute == "omni:resetXformStack" || attribute == "omni:fabric:resetXformStack" ||
                   attribute == "xformOpOrder" || attribute.substr(0, 8) == "xformOp:";
        };
        const auto moving =
            std::count_if(writes.begin(), writes.end(), [&](const auto& write) { return movesPrims(write.attribute); });
        const bool posing =
            std::any_of(writes.begin(), writes.end(),
                        [](const auto& write) { return interfaces::details::isPackedWorldPose(write.attribute); });
        if (moving < 2 || !posing)
        {
            return {};
        }
        constexpr size_t kSeveral = std::numeric_limits<size_t>::max();
        std::unordered_map<std::string, size_t> moved;
        std::vector<std::pair<size_t, std::string>> posed;
        for (size_t column = 0; column < writes.size(); ++column)
        {
            if (!movesPrims(writes[column].attribute))
            {
                continue;
            }
            auto paths = selectedPaths(writes[column].paths);
            if (!paths)
            {
                return interfaces::Unexpected(std::move(paths.getError()));
            }
            for (auto& path : paths.getValue())
            {
                const auto [entry, added] = moved.emplace(path, column);
                if (!added && entry->second != column)
                {
                    entry->second = kSeveral;
                }
                if (interfaces::details::isPackedWorldPose(writes[column].attribute))
                {
                    posed.emplace_back(column, std::move(path));
                }
            }
        }
        for (const auto& [column, path] : posed)
        {
            // The prim itself, then each ancestor.
            for (size_t end = path.size(); end != std::string::npos && end > 0; end = path.rfind('/', end - 1))
            {
                const auto found = moved.find(path.substr(0, end));
                if (found != moved.end() && found->second != column)
                {
                    return interfaces::Unexpected(interfaces::Status{
                        StatusCode::eInvalidArgument,
                        "A batch poses '" + path + "' while another column changes the transform of '" + found->first +
                            "', which places it; write the poses in one column, or in another batch",
                        {} });
                }
            }
        }
        return {};
    }

    /**
     * @brief Hands a batch to the run as one input at its earliest open input position, all or none, each write planned
     * or converted as its single write is (planRunInput()).
     * @details A batch that poses a prim while another column changes its transform or an ancestor's is refused
     * (refusePosesOfMovedPrims()).
     * @param[in] access The run access of the simulation that publishes into the stage.
     * @param[in] writes The batch, whose values the caller owns.
     * @param[in] schemas Context whose schema registry names the declared types of untyped values
     * (writeTypedInput()); no value hands the columns over as planned.
     * @return Success; StatusCode::eInvalidArgument for a pose of a prim another column moves; or the error of a plan
     * or the run.
     */
    Result<void> writeInputBatch(runs::IRunAccess& access,
                                 const std::vector<interfaces::AttributeWrite>& writes,
                                 const interfaces::IPrim* schemas = nullptr)
    {
        if (auto moved = refusePosesOfMovedPrims(writes); !moved)
        {
            return moved;
        }
        std::vector<interfaces::AttributeWrite> input;
        input.reserve(writes.size());
        for (const auto& write : writes)
        {
            auto planned = planRunInput(write, readPlanSource(ovStage->getStageId(), write.attribute));
            if (!planned)
            {
                return interfaces::Unexpected(std::move(planned.getError()));
            }
            for (auto& column : planned.getValue())
            {
                input.push_back(std::move(column));
            }
        }
        return schemas ? writeTypedInput(access, input, std::nullopt, *schemas) :
                         access.writeInputBatch(input, std::nullopt);
    }

    /**
     * @brief Synchronizes a data call with the simulation that runs over the OVStage stage, if any.
     * @details Inside an activation of the simulation, the call is counted, so the simulation's close() waits for it;
     * the activation already excludes its publication. Elsewhere the call takes the simulation's lease, which waits
     * for a publication in progress, and for one, such as a physics step, that waits for the leases held unless this
     * thread holds one, holds off the start of a run while nothing runs, and waits for a close() in progress; a run
     * that pauses or ends while the call waits leaves it a lease taken while nothing runs. Once close() has begun, a
     * call inside an activation takes the lease too, as the activation is ending. A simulation that closed meanwhile
     * and released the stage leaves the call to the stage. The stage of a participant that joined a simulation hosted
     * elsewhere is used as without a simulation. A lease taken during a run makes the call serve the published state; a
     * call nested in another on the same thread serves what the outer call serves.
     *
     * Under a call scope of the calling thread (exceptions::details::enterCallScope()), the simulation's waits are
     * bounded by its budget, whatever provider the scope targets, and no call is routed again after its lease timed out
     * or was cancelled. A scope whose target names this context refuses the call, with the
     * interfaces::details::g_kRunRetiredDetail detail, before any lease once the context no longer uses the target's
     * stage, or once the expected run no longer serves it (findServingRun()); after a refused lease if the run retired
     * meanwhile; and after a granted lease or counted call, which it releases, if either happened while it was taken.
     * Such a call is never routed to another simulation or to a stage directly. A call routed under a scope whose
     * target names this context, or without a target, is admitted (exceptions::details::admitCallScope()), so its
     * nested waits are not bounded.
     * @return The route; the simulation's refusal, such as StatusCode::ePreconditionFailed when a native participant
     * failed to close and the simulation keeps the stage.
     */
    Result<Route> route() const
    {
        // The budget bounds the call's waits whichever provider it was issued to; the target, and admission, are that
        // provider's only.
        const auto* current = ::isaacsim::common::exceptions::details::currentCallScope();
        const bool targeted = current && current->target && current->target->provider == provider;
        const auto* scope = current && (!current->target || targeted) ? current : nullptr;
        // One snapshot of the phase and stage, so a close() on another thread cannot pass the check below and then find
        // no simulation here; a later change of stage is caught by the expected run, which serves no other stage.
        const bool simulating = isSimulating();
        const int64_t stageId = simulating ? ovStage->getStageId() : -1;
        // The context left the stage of the call's run, as when it was closed and finalized again over another stage.
        if (targeted && (!simulating || stageId != current->target->stageId))
        {
            return refuseRetiredRun("the context no longer uses its stage");
        }
        Route route;
        if (!simulating)
        {
            return route;
        }
        const auto expected = targeted ? std::optional<const void*>(current->target->expectedRun) : std::nullopt;
        const auto admitted = [scope]
        {
            if (scope)
            {
                ::isaacsim::common::exceptions::details::admitCallScope();
            }
        };
        auto found = runs::lookupRunAccess(stageId);
        if (expected && (!*expected || findServingRun(found).get() != *expected))
        {
            return refuseRetiredRun("it was closed or replaced");
        }
        // A close() that begins while the lease or counted call is being taken may still grant it, so a granted one is
        // checked again: a close() that begins after that check waits for it, and the call is served first.
        const auto retiredMeanwhile = [&]
        {
            return expected &&
                   (!isSimulating() || ovStage->getStageId() != stageId || findServingRun(found).get() != *expected);
        };
        for (int attempt = 0;; ++attempt)
        {
            route.published = found.access && found.publication == runs::RunPublication::eStage;
            if (!route.published)
            {
                admitted();
                return route;
            }
            route.access = found.access;
            // A nested call serves what its outer call does.
            if (const auto held = findHeldRoute(stageId))
            {
                route.running = *held;
                admitted();
                return route;
            }
            if (found.activation)
            {
                if (auto entered = found.access->enterActivation())
                {
                    if (retiredMeanwhile())
                    {
                        return refuseRetiredRun("it was closed or replaced while the call waited for it");
                    }
                    route.lease.emplace(std::move(entered.getValue()));
                    route.held.emplace(stageId, false);
                    admitted();
                    return route;
                }
            }
            auto lease = found.access->acquire();
            if (lease)
            {
                if (retiredMeanwhile())
                {
                    return refuseRetiredRun("it was closed or replaced while the call waited for it");
                }
                route.running = lease.getValue().isRunning();
                route.outside = true;
                route.lease.emplace(std::move(lease.getValue()));
                route.held.emplace(stageId, route.running);
                admitted();
                return route;
            }
            // A simulation that was closed meanwhile has released the stage, or another simulation has taken it.
            auto again = runs::lookupRunAccess(stageId);
            if (expected)
            {
                // No lease was taken, so nothing was applied either way.
                if (findServingRun(again).get() != *expected)
                {
                    return refuseRetiredRun(lease.getError().message);
                }
                return interfaces::Unexpected(std::move(lease.getError()));
            }
            const auto code = lease.getError().code;
            if (again.access == found.access || attempt > 0 ||
                (current && (code == StatusCode::eTimeout || code == StatusCode::eCancelled)))
            {
                return interfaces::Unexpected(std::move(lease.getError()));
            }
            found = std::move(again);
        }
    }

    /** @copydoc LocalContext::servedRun */
    std::shared_ptr<const void> servedRun() const
    {
        return isSimulating() ? findServingRun(runs::lookupRunAccess(ovStage->getStageId())) : nullptr;
    }
};

LocalContext::LocalContext() : m_impl(std::make_unique<Impl>())
{
    m_impl->provider = static_cast<const interfaces::details::IRunBoundData*>(this);
}

LocalContext::~LocalContext() = default;

std::shared_ptr<LocalContext> makeLocalContext()
{
    return std::make_shared<LocalContext>();
}

Result<std::shared_ptr<LocalContext>> makeLocalContext(int64_t stageId, usd::Backend backend)
{
    auto context = makeLocalContext();
    auto& impl = *context->m_impl;
    const bool simulating = backend == usd::Backend::eOvStage;
    auto attached = (simulating ? impl.ovStage : impl.openUsd)->attach(stageId);
    if (!attached)
    {
        return interfaces::Unexpected(attached.getError());
    }
    if (simulating)
    {
        impl.enterSimulation(stageId);
    }
    return context;
}

bool LocalContext::isSimulating() const noexcept
{
    return m_impl->isSimulating();
}

Result<void> LocalContext::finalize()
{
    if (m_impl->isSimulating())
    {
        return {};
    }
    if (m_impl->openUsd->getStageId() == -1)
    {
        return interfaces::Unexpected(interfaces::Status{ StatusCode::ePreconditionFailed, "Stage is not created", {} });
    }
    // Only the layer stack is merged: references and payloads stay as arcs that OVStage resolves, including remote
    // assets that OpenUSD cannot open. Relative asset paths are made absolute, so the OVStage stage needs no asset
    // base URI.
    std::string text;
    try
    {
        text = isaacsim::usd::openusd::exportStageToString(m_impl->openUsd->getStageId(), /*layerStackOnly=*/true);
    }
    catch (const std::exception& error)
    {
        return interfaces::Unexpected(interfaces::Status{ StatusCode::eInternalError, error.what(), {} });
    }
    if (text.empty())
    {
        return interfaces::Unexpected(
            interfaces::Status{ StatusCode::eInternalError, "Failed to export the stage layer stack", {} });
    }
    // OVStage refuses a stage outside the simulation stage convention; the context then stays in the authoring phase.
    auto loaded = m_impl->ovStage->create(interfaces::SerializedUsd{ std::move(text), std::nullopt });
    if (!loaded)
    {
        auto error = std::move(loaded.getError());
        error.message = "Cannot finalize the authored stage. " + error.message;
        return interfaces::Unexpected(std::move(error));
    }
    auto closed = m_impl->openUsd->close();
    if (!closed && m_impl->ovStage->close())
    {
        // Stay in the authoring phase with the OpenUSD stage, as if finalize() had not been called.
        return closed;
    }
    // Enter the simulation phase, also if neither stage could be closed, so that close() still reaches the OVStage
    // stage.
    m_impl->enterSimulation(m_impl->ovStage->getStageId());
    return closed;
}

Result<void> LocalContext::close()
{
    if (!m_impl->isSimulating())
    {
        return m_impl->openUsd->close();
    }
    // The stage's retained values are destroyed after the lock: they may share buffers that Python owns, whose release
    // takes the interpreter lock, which a caller waiting for writeMutex may hold.
    std::vector<Values::ArrayList> released;
    std::unique_lock<std::shared_mutex> exclusive(m_impl->writeMutex);
    auto closed = m_impl->ovStage->closeReleasingArrays(released);
    if (closed)
    {
        std::atomic_store(&m_impl->physics, std::shared_ptr<physics::PhysicsContext>{});
        m_impl->releasePublication();
        // Stage identifiers are not reused, so the kept reads would never answer again; only their memory is freed.
        m_impl->structureMemo.clear();
    }
    return closed;
}

void LocalContext::_bypassStructureMemo(bool bypass) const
{
    m_impl->structureMemo.bypass(bypass);
}

std::pair<size_t, size_t> LocalContext::_structureMemoCounts() const
{
    return m_impl->structureMemo.counts();
}

std::shared_ptr<const void> LocalContext::servedRun() const
{
    return m_impl->servedRun();
}

int64_t LocalContext::servedStageId() const
{
    return m_impl->isSimulating() ? m_impl->ovStage->getStageId() : -1;
}

int64_t LocalContext::getStageId() const noexcept
{
    return m_impl->getStage().getStageId();
}

void* LocalContext::getStagePointer() const noexcept
{
    return m_impl->getStage().getStagePointer();
}

Result<Values> LocalContext::read(const interfaces::Query& paths,
                                  std::string_view attribute,
                                  std::optional<interfaces::Timestamp> time) const
{
    return _read(paths, attribute, time, nullptr);
}

Result<Values> LocalContext::readColumns(const interfaces::Query& paths,
                                         std::string_view attribute,
                                         const std::vector<int64_t>& columns,
                                         std::optional<interfaces::Timestamp> time) const
{
    if (!usd::details::isArticulationProperty(attribute))
    {
        return interfaces::IData::readColumns(paths, attribute, columns, time);
    }
    return _read(paths, attribute, time, &columns);
}

Result<interfaces::TimestampedValues> LocalContext::readWithTimestamps(const interfaces::Query& paths,
                                                                       std::string_view attribute,
                                                                       std::optional<interfaces::Timestamp> time) const
{
    const auto routed = m_impl->route();
    if (!routed)
    {
        return interfaces::Unexpected(routed.getError());
    }
    // Publication times exist only for the data a simulation published, which this context reads in every state.
    if (!routed.getValue().published)
    {
        return interfaces::IData::readWithTimestamps(paths, attribute, time);
    }
    if (auto refused = refuseResolvedPredicate(paths))
    {
        return interfaces::Unexpected(std::move(*refused));
    }
    const int64_t stageId = m_impl->ovStage->getStageId();
    const StoredData stored(stageId, time, m_impl->structureMemo);
    if (!derivesPoses(stageId, attribute))
    {
        if (auto refused = refusePublished(stageId, attribute, paths, stored, *this, time, routed.getValue().running))
        {
            return interfaces::Unexpected(std::move(*refused));
        }
        std::vector<interfaces::Timestamp> timestamps;
        auto values = inStageLayout(runs::readPublished(stageId, paths, attribute, time, &timestamps));
        if (values)
        {
            values = checkPublishedRows(std::move(values), stageId, paths, attribute, time, stored, *this);
        }
        else if (interfaces::details::isAbsent(values.getError()))
        {
            // World State stores only the authored attributes of some prims, where read() gives the schema fallback. A
            // fallback was never published, so it is stamped as a value published before time zero is.
            timestamps.clear();
            values = details::readSchemaFallbacks(
                std::move(values), paths, attribute, stored, *this,
                [&](const interfaces::Query& prim)
                {
                    std::vector<interfaces::Timestamp> published;
                    auto value = runs::toStageLayout(runs::readPublished(stageId, prim, attribute, time, &published));
                    timestamps.push_back(value && !published.empty() ? published.front() : 0);
                    return value;
                },
                details::RowLayout::ePublished);
            // A one-path read that found its prim without the value is not made again, so its stamp comes here.
            if (values && timestamps.empty())
            {
                timestamps.push_back(0);
            }
        }
        if (!values)
        {
            return interfaces::Unexpected(std::move(values.getError()));
        }
        return interfaces::TimestampedValues{ std::move(values.getValue()), std::move(timestamps) };
    }
    // A derived pose was published when the newest of the values it derives from was: the pose itself where the
    // simulation stores it, otherwise the prim's world matrix, or, without one, its local transform and, unless it
    // resets the transform stack, its parent's derived world matrix. Each read reports each prim's own publication
    // time, kept here per prim and name, and the reset flags each prim read.
    std::map<std::string, interfaces::Timestamp> stores;
    std::map<std::string, interfaces::Timestamp> worlds;
    std::map<std::string, interfaces::Timestamp> locals;
    std::map<std::string, bool> resets;
    bodies::BodyFieldData data(
        stored,
        [&](const interfaces::Query& selection, std::string_view name, auto at)
        {
            std::vector<interfaces::Timestamp> times;
            auto values = runs::readPublished(stageId, selection, name, at, &times);
            const auto* listed = interfaces::details::QueryAccess::pathList(selection);
            if (values && listed && listed->size() == times.size() && !interfaces::details::isStructuralAttribute(name))
            {
                auto& kept = name == attribute ? stores : name == bodies::g_kWorldMatrix ? worlds : locals;
                for (size_t row = 0; row < times.size(); ++row)
                {
                    auto& newest = kept[(*listed)[row]];
                    newest = std::max(newest, times[row]);
                }
                const auto* flags = std::get_if<isaacsim::common::array::Array>(&values.getValue().getStorage());
                if (name == bodies::g_kResetXformStack && flags && flags->size() == listed->size())
                {
                    const auto reset = bodies::toFlags(values.getValue(), listed->size());
                    for (size_t row = 0; row < reset.size(); ++row)
                    {
                        resets[(*listed)[row]] = reset[row];
                    }
                }
            }
            return values;
        },
        time);
    auto values = data.readField(paths, attribute);
    if (!values)
    {
        return interfaces::Unexpected(std::move(values.getError()));
    }
    auto selected = runs::readPublished(stageId, paths, "usd-path", time);
    if (!selected)
    {
        return interfaces::Unexpected(std::move(selected.getError()));
    }
    const std::function<interfaces::Timestamp(const std::string&)> worldTime = [&](const std::string& path)
    {
        if (path == "/")
        {
            return interfaces::Timestamp{ 0 };
        }
        if (const auto found = worlds.find(path); found != worlds.end())
        {
            return found->second;
        }
        const auto own = locals.find(path);
        const auto ownTime = own == locals.end() ? interfaces::Timestamp{ 0 } : own->second;
        const auto reset = resets.find(path);
        return reset != resets.end() && reset->second ? ownTime : std::max(ownTime, worldTime(bodies::parentOf(path)));
    };
    std::vector<interfaces::Timestamp> timestamps;
    for (const auto& path : std::get<Values::StringList>(selected.getValue().getStorage()))
    {
        const auto found = stores.find(path);
        timestamps.push_back(found != stores.end() ? found->second : worldTime(path));
    }
    return interfaces::TimestampedValues{ std::move(values.getValue()), std::move(timestamps) };
}

Result<Values> LocalContext::_read(const interfaces::Query& paths,
                                   std::string_view attribute,
                                   std::optional<interfaces::Timestamp> time,
                                   const std::vector<int64_t>* columns) const
{
    if (auto progression = m_impl->readProgression(paths, attribute, time))
    {
        return std::move(*progression);
    }
    const auto routed = m_impl->route();
    if (!routed)
    {
        return interfaces::Unexpected(routed.getError());
    }
    const auto& route = routed.getValue();
    if (route.servesPublished(time))
    {
        if (auto live = m_impl->readEngineLive(route, paths, attribute, time, columns, *this))
        {
            return std::move(*live);
        }
        // World State serves the data the simulation published, while a run is in progress or at a time.
        const PublishedData published(*this, m_impl->ovStage->getStageId(), route.running, m_impl->structureMemo);
        return columns ? published.readColumns(paths, attribute, *columns, time) : published.read(paths, attribute, time);
    }
    const auto* scope = ::isaacsim::common::exceptions::details::currentCallScope();
    const auto* listed = interfaces::details::QueryAccess::pathList(paths);
    if (!scope || !scope->reads.nameStoredTypes || time || columns || !listed || !m_impl->isSimulating() ||
        interfaces::details::isStructuralAttribute(attribute))
    {
        return _readDirect(paths, attribute, time, columns);
    }
    auto values = _readDirect(paths, attribute, time, columns);
    // The types are looked up while no write declares one, as a table's are; the read takes the lock itself.
    std::shared_lock<std::shared_mutex> shared(m_impl->writeMutex);
    return nameStoredType(std::move(values), m_impl->ovStage->getStageId(), *listed, std::string(attribute));
}

Result<Values> LocalContext::_readDirect(const interfaces::Query& paths,
                                         std::string_view attribute,
                                         std::optional<interfaces::Timestamp> time,
                                         const std::vector<int64_t>* columns,
                                         bool* stageRead) const
{
    if (stageRead)
    {
        *stageRead = false;
    }
    const auto fieldRead = [&](const interfaces::IData& provider)
    { return columns ? provider.readColumns(paths, attribute, *columns, time) : provider.read(paths, attribute, time); };
    if (attribute == g_kPrimTypeAttribute)
    {
        return m_impl->onStage([&](auto& stage) { return fieldRead(stage); });
    }
    const auto engine = m_impl->physicsContext();
    if (time || !engine)
    {
        return m_impl->forward([&](auto& stage) { return fieldRead(stage); });
    }
    auto physicsValues = fieldRead(*engine);
    if (physicsValues || physics::isPhysicsOwned(physicsValues.getError()))
    {
        return physicsValues;
    }
    auto stageValues = m_impl->onStage(
        [&](auto& stage) -> Result<Values>
        {
            auto stored = fieldRead(stage);
            if (stored || !usd::details::isArticulationAttribute(attribute) ||
                interfaces::details::getAbsence(stored.getError()) != interfaces::details::Absence::eAttribute)
            {
                // chooseFallback() returns a stage success as it is, and no fallback replaces it.
                if (stageRead)
                {
                    *stageRead = stored.hasValue();
                }
                return stored;
            }
            // Apply schema fallback to the missing joint or link column. The enclosing articulation field is generated.
            if (const auto* listed = interfaces::details::QueryAccess::pathList(paths))
            {
                return usd::details::readCompanionArticulationAttribute(
                    stage.getStageId(), stage, *listed, attribute, time, columns);
            }
            auto resolved = stage.read(paths, "usd-path");
            if (!resolved)
            {
                return interfaces::Unexpected(std::move(resolved.getError()));
            }
            const auto& selected = std::get<Values::StringList>(resolved.getValue().getStorage());
            return usd::details::readCompanionArticulationAttribute(
                stage.getStageId(), stage, selected, attribute, time, columns);
        });
    const bool stageServed = stageValues.hasValue();
    auto values = chooseFallback(physicsValues, std::move(stageValues));
    if (values && stageServed && !columns)
    {
        // One dense read of the stage can give a row another prim's type. The prims' structure is read from the stage
        // and the read made again, each under its own hold of the write lock.
        const StageReads structure([&](const interfaces::Query& selection, std::string_view name)
                                   { return m_impl->onStage([&](auto& stage) { return stage.read(selection, name); }); });
        values = details::checkRowTypes(
            std::move(values), paths, attribute, structure, *this,
            [&](const interfaces::Query& prims) { return structure.read(prims, attribute); }, details::RowLayout::eStage);
    }
    else if (!values)
    {
        // OVStage stores only the authored attributes of some prims, where OpenUSD reads the schema fallback. An
        // OpenUSD stage reads a declared attribute's fallback itself, so schema fallbacks complete only reads of the
        // OVStage stage.
        values = details::readSchemaFallbacks(
            std::move(values), paths, attribute, *this, *this,
            [&](const interfaces::Query& prim)
            {
                auto value = m_impl->forward(
                    [&](auto& stage) { return stage.read(prim, attribute); }, /*keepPrecondition=*/false);
                // A stage read names the text type its prim stores (UsdContext::read()); text it leaves unnamed is
                // named here, apart from a string fallback beside it. Dictionary ids (`uint64`) name no text type.
                const auto* listed = interfaces::details::QueryAccess::pathList(prim);
                if (value && listed && !value.getValue().getTypeName() &&
                    (std::holds_alternative<Values::StringList>(value.getValue().getStorage()) ||
                     std::holds_alternative<Values::NestedStringList>(value.getValue().getStorage())))
                {
                    std::shared_lock<std::shared_mutex> shared(m_impl->writeMutex);
                    const auto stored = findStoredType(m_impl->ovStage->getStageId(), *listed, std::string(attribute));
                    if (stored && !stored->empty() && *stored != "uint64" && *stored != "uint64[]")
                    {
                        value.getValue().setTypeName(details::toValuesTypeName(*stored));
                    }
                }
                return value;
            },
            details::RowLayout::eStage);
    }
    // A physics precondition failure is reported only once the schema fallbacks did not find the attribute either.
    return keepPhysicsPrecondition(physicsValues, std::move(values));
}

Result<interfaces::AttributeTable> LocalContext::readAttributes(const interfaces::Query& paths,
                                                                const std::vector<std::string>& attributes,
                                                                std::optional<interfaces::Timestamp> time) const
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.context.local");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "LocalContext.readAttributes");
    const auto routed = m_impl->route();
    if (!routed)
    {
        return interfaces::Unexpected(routed.getError());
    }
    const auto& route = routed.getValue();
    if (route.servesPublished(time))
    {
        // One table of the state the simulation published, in the stage's layout. Derived poses come from several
        // published attributes, so a table does not hold them, and the run publishes no engine data. A table of engine
        // data alone is read from the engine's current state where it simulates the stage here, as while paused.
        if (auto refused = refuseResolvedPredicate(paths))
        {
            return interfaces::Unexpected(std::move(*refused));
        }
        if (auto live = m_impl->liveGroupEngine(route, time, paths, attributes, *this))
        {
            if (!*live)
            {
                return interfaces::Unexpected(std::move(live->getError()));
            }
            interfaces::Timestamp published = 0;
            if (auto hit = m_impl->readFresh(paths, attributes, &published))
            {
                // The engine's table: a row per prim of each name, at the engine's data time.
                interfaces::AttributeTable table;
                table.paths = *interfaces::details::QueryAccess::pathList(paths);
                table.time = published;
                for (size_t index = 0; index < attributes.size(); ++index)
                {
                    const auto& rows = std::get<isaacsim::common::array::Array>((*hit)[index].getStorage());
                    auto& column = table.columns.emplace_back();
                    column.attribute = attributes[index];
                    for (int64_t row = 0; row < rows.shape()[0]; ++row)
                    {
                        column.rows.emplace_back(rows.at(row));
                    }
                }
                return table;
            }
            auto table = live->getValue()->readAttributes(paths, attributes);
            if (!table)
            {
                return interfaces::Unexpected(refuseLiveGroup(std::move(table.getError())));
            }
            m_impl->joinRead(paths, attributes);
            return table;
        }
        const int64_t stageId = m_impl->ovStage->getStageId();
        const StoredData stored(stageId, time, m_impl->structureMemo);
        for (const auto& attribute : attributes)
        {
            if (derivesPoses(stageId, attribute))
            {
                return interfaces::Unexpected(derivedAlone(attribute));
            }
            if (auto refused = refusePublished(stageId, attribute, paths, stored, *this, time, route.running))
            {
                return interfaces::Unexpected(std::move(*refused));
            }
        }
        auto table = runs::readPublishedAttributes(stageId, paths, attributes, time);
        if (table)
        {
            // One read of World State can give a row another prim's type, and a fallback takes another row's type.
            if (auto checked = details::checkTableRowTypes(table.getValue(), stored, *this); !checked)
            {
                return interfaces::Unexpected(std::move(checked.getError()));
            }
        }
        table = runs::toStageLayout(std::move(table));
        // World State stores only the authored attributes of some prims, where read() and readBatch() give the schema
        // fallback.
        return details::fillSchemaFallbacks(std::move(table), paths, stored, *this, details::RowLayout::ePublished,
                                            details::TableChecks::eSelection, details::FilledTypes::eAuthored);
    }
    // A table without columns only lists the selected prims, which the stage resolves without physics; with no column
    // to classify, the stage always composes it.
    if (attributes.empty() && !time && m_impl->isSimulating())
    {
        return std::move(*_readStageTable(paths, attributes));
    }
    auto engine = m_impl->checkPhysicsBatch(attributes, time, [&](const auto& name) { return std::tie(paths, name); });
    if (!engine)
    {
        // Physics does not serve the table: one of stage attributes is composed from the stage, as read() reads them.
        if (!time && m_impl->isSimulating() && !physics::isPhysicsOwned(engine.getError()))
        {
            if (auto composed = _readStageTable(paths, attributes))
            {
                return std::move(*composed);
            }
        }
        return interfaces::Unexpected(engine.getError());
    }
    return engine.getValue()->readAttributes(paths, attributes);
}

std::optional<Result<interfaces::AttributeTable>> LocalContext::_readStageTable(
    const interfaces::Query& paths, const std::vector<std::string>& attributes) const
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.context.local");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "LocalContext.readStageTable");
    auto prepared = _prepareStageTable(paths, attributes);
    if (!prepared)
    {
        return std::nullopt;
    }
    if (!*prepared)
    {
        return Result<interfaces::AttributeTable>(interfaces::Unexpected(std::move(prepared->getError())));
    }
    if (auto served = _serveStoredTable(paths, attributes, prepared->getValue()))
    {
        return std::move(*served);
    }
    return _composeStageColumns(paths, attributes, std::move(prepared->getValue()));
}

std::optional<Result<LocalContext::StageTableRequest>> LocalContext::_prepareStageTable(
    const interfaces::Query& paths, const std::vector<std::string>& attributes) const
{
    using Request = Result<StageTableRequest>;
    auto& stage = *m_impl->ovStage;
    const int64_t stageId = stage.getStageId();
    {
        // Stage attributes as a table of the published state classifies them; a table with any other column is left
        // to physics.
        // Every column is classified first: one that is not a stage attribute leaves the physics refusal in place, also
        // after another column's classification failed.
        std::shared_lock<std::shared_mutex> shared(m_impl->writeMutex);
        std::optional<interfaces::Status> failure;
        for (const auto& attribute : attributes)
        {
            const auto owner = classifyFor(stageId, attribute, paths, stage, *this);
            if (owner && owner.getValue() != physics::FieldOwner::eStage)
            {
                return std::nullopt;
            }
            if (!owner && !failure)
            {
                failure = owner.getError();
            }
        }
        if (failure)
        {
            return Request(interfaces::Unexpected(std::move(*failure)));
        }
    }
    std::vector<std::string> selected;
    if (const auto* listed = interfaces::details::QueryAccess::pathList(paths))
    {
        selected = *listed;
    }
    else
    {
        auto resolved = m_impl->onStage([&](auto& onStage) { return onStage.read(paths, "usd-path"); });
        if (resolved)
        {
            selected = std::move(std::get<Values::StringList>(resolved.getValue().getStorage()));
        }
        else if (!interfaces::details::isAbsent(resolved.getError()))
        {
            return Request(interfaces::Unexpected(std::move(resolved.getError())));
        }
    }
    if (auto checked = checkTableSelection(selected, attributes); !checked)
    {
        return Request(interfaces::Unexpected(std::move(checked.getError())));
    }
    // Read first: each column is read live afterwards, so the table holds that state or a later one.
    return Request(StageTableRequest{ stageId, std::move(selected), readPublishedTime(stageId) });
}

std::optional<interfaces::AttributeTable> LocalContext::_serveStoredTable(const interfaces::Query& paths,
                                                                          const std::vector<std::string>& attributes,
                                                                          const StageTableRequest& request) const
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.context.local");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "LocalContext.serveStoredTable");
    const auto& selected = request.selected;
    if (attributes.empty() || selected.empty() || std::find(selected.begin(), selected.end(), "/") != selected.end() ||
        !std::all_of(attributes.begin(), attributes.end(), servesStoredValues))
    {
        return std::nullopt;
    }
    // Physics serves no column on the selection or on any prim of it, so every read of a column, of all the prims or
    // of each alone, would fall back to the stage.
    const auto engine = m_impl->physicsContext();
    if (!engine || !physics::details::servesNoneOf(*engine, selected, attributes))
    {
        return std::nullopt;
    }
    // Only explicit prims' schemas are taken from the stage's read; a filter's are read through the context.
    const bool listed = interfaces::details::QueryAccess::pathList(paths) != nullptr;
    auto columns =
        m_impl->onStage([&](const usd::UsdContext& stage)
                        { return usd::details::readStoredTable(stage, request.stageId, selected, attributes, listed); });
    if (!columns)
    {
        return std::nullopt;
    }
    interfaces::AttributeTable table;
    table.time = request.time;
    std::vector<std::string> unfilled;
    for (auto& stored : columns->columns)
    {
        // As _composeStageColumns() names a column: by the type every prim with a value stores, unless one stores a
        // type without a name, or for the `uint64` layout. Rows the stage stores hold their type, so none drops it.
        std::optional<std::string> shared;
        for (size_t row = 0; row < stored.rows.size(); ++row)
        {
            if (!stored.rows[row])
            {
                continue;
            }
            if (stored.typeNames[row].empty() || (shared && *shared != stored.typeNames[row]))
            {
                shared.reset();
                break;
            }
            shared = stored.typeNames[row];
        }
        interfaces::AttributeColumn column{ std::move(stored.attribute), std::move(stored.rows), std::nullopt };
        if (shared && *shared != "uint64" && *shared != "uint64[]")
        {
            column.typeName = details::toValuesTypeName(*shared);
        }
        // A column whose rows may not each have their prim's type is left to _composeStageColumns(), which reads it
        // checked.
        if (!details::passesRowTypeGate(column, details::RowLayout::eStage))
        {
            return std::nullopt;
        }
        if (std::any_of(column.rows.begin(), column.rows.end(), [](const auto& row) { return !row; }))
        {
            unfilled.push_back(column.attribute);
        }
        table.columns.push_back(std::move(column));
    }
    // A row without a value keeps none only where no schema of the selected prims declares a fallback, as each of
    // _composeStageColumns()'s two fallback mechanisms then fills nothing.
    if (!unfilled.empty())
    {
        // The stored read's types and schemas of explicit prims are the context's reads of them, which go to the stage
        // when physics serves no prim's applied schemas.
        std::optional<std::vector<bool>> declared;
        if (columns->structure && physics::details::servesNoneOf(*engine, selected, { std::string(g_kSchemasAttribute) }))
        {
            declared = details::findFallbackDeclarations(
                columns->structure->types, columns->structure->applied, unfilled, *this);
        }
        else
        {
            declared = details::findFallbackDeclarations(paths, selected, unfilled, *this, *this);
        }
        if (!declared || std::find(declared->begin(), declared->end(), true) != declared->end())
        {
            return std::nullopt;
        }
    }
    table.paths = selected;
    return table;
}

Result<interfaces::AttributeTable> LocalContext::_composeStageColumns(const interfaces::Query& paths,
                                                                      const std::vector<std::string>& attributes,
                                                                      StageTableRequest request,
                                                                      size_t* copiedColumns) const
{
    using Table = Result<interfaces::AttributeTable>;
    const int64_t stageId = request.stageId;
    auto& selected = request.selected;
    interfaces::AttributeTable table;
    table.time = request.time;
    const interfaces::Query selection(selected);
    for (const auto& attribute : attributes)
    {
        interfaces::AttributeColumn column{ attribute,
                                            std::vector<std::optional<isaacsim::common::array::Array>>(selected.size()),
                                            std::nullopt };
        std::optional<std::string> stored;
        {
            std::shared_lock<std::shared_mutex> shared(m_impl->writeMutex);
            stored = findStoredType(stageId, selected, attribute);
        }
        // As a table of the published state names a column: by the type that every prim that stores the attribute
        // stores it with, `float3_array` for `float3[]`; rows that schema fallbacks fill do not name it. Nor does the
        // `uint64` layout, in which OVStage population also stores USD strings, as dictionary ids.
        if (stored && !stored->empty() && *stored != "uint64" && *stored != "uint64[]")
        {
            column.typeName = details::toValuesTypeName(*stored);
        }
        // A dense read refuses rows that cannot form one array and returns rows of one layout unnamed, so prims that
        // store different types are read each alone, each row in its own type.
        bool stageRead = false;
        auto values = stored && !selected.empty() ? _readDirect(selection, attribute, std::nullopt, nullptr, &stageRead) :
                                                    Result<Values>(Values(Values::StringList{}));
        if (stored && values)
        {
            const auto* numbers = std::get_if<isaacsim::common::array::Array>(&values.getValue().getStorage());
            if (!selected.empty() && !numbers)
            {
                return Table(refuseTableValue(attribute));
            }
            if (numbers && (numbers->ndim() == 0 || numbers->shape()[0] != static_cast<int64_t>(selected.size())))
            {
                return Table(interfaces::Unexpected(interfaces::Status{
                    StatusCode::eInternalError, "A read of '" + attribute + "' did not return one row per prim", {} }));
            }
            // The rows of one read share their type, which physics may give instead of the stage: the column names the
            // stored type only if they hold it.
            if (numbers && column.typeName && !selected.empty() && !holdsType(numbers->at(0), *column.typeName))
            {
                column.typeName.reset();
            }
            if (numbers)
            {
                // Physics may serve the rows from a buffer that it reuses for later reads, on its own device, so they
                // are a copy on the CPU, as a table that physics serves holds them. The stage's own read gives a CPU
                // buffer no one else holds, which the rows keep.
                const bool copy = !stageRead;
                const auto host = numbers->toDevice(isaacsim::common::array::Device::Cpu(), copy);
                if (copiedColumns && copy)
                {
                    ++*copiedColumns;
                }
                for (size_t row = 0; row < selected.size(); ++row)
                {
                    column.rows[row] = host.at(static_cast<int64_t>(row));
                }
            }
        }
        else if (!stored || interfaces::details::isAbsent(values.getError()) ||
                 interfaces::details::isIncompatibleRows(values.getError()))
        {
            // Each prim alone, from the stage, which serves a stage attribute without physics: one without a value
            // keeps no row, which the schema fallbacks fill, and values of different types or lengths each keep their
            // own.
            for (size_t row = 0; row < selected.size(); ++row)
            {
                auto value = m_impl->onStage([&](auto& onStage)
                                             { return onStage.read(interfaces::Query(selected[row]), attribute); });
                if (!value)
                {
                    if (interfaces::details::isAbsent(value.getError()))
                    {
                        continue;
                    }
                    return Table(interfaces::Unexpected(std::move(value.getError())));
                }
                const auto* numbers = std::get_if<isaacsim::common::array::Array>(&value.getValue().getStorage());
                if (!numbers || numbers->ndim() == 0 || numbers->shape()[0] != 1)
                {
                    return Table(refuseTableValue(attribute));
                }
                column.rows[row] = numbers->at(0);
            }
            // Rows read alone keep their own types, so the column keeps its name only when every row holds it and
            // every empty row's fallback has it.
            const auto holds = [&](const auto& row) { return !row || holdsType(*row, *column.typeName); };
            if (column.typeName && (!std::all_of(column.rows.begin(), column.rows.end(), holds) ||
                                    !details::fallbacksHaveColumnType(column, selection, *this, *this)))
            {
                column.typeName.reset();
            }
        }
        else
        {
            return Table(interfaces::Unexpected(std::move(values.getError())));
        }
        table.columns.push_back(std::move(column));
    }
    table.paths = std::move(selected);
    // The prims are read again, so a missing one fails as absent, as from a table of the published state. In a column
    // of prims that store different types, a row the schema fills has the fallback's own type, as each prim reads.
    return details::fillSchemaFallbacks(std::move(table), paths, *this, *this, details::RowLayout::eStage,
                                        details::TableChecks::eSelection, details::FilledTypes::eDeclared);
}

Result<std::vector<Values>> LocalContext::readBatch(const interfaces::Query& paths,
                                                    const std::vector<std::string>& attributes,
                                                    std::optional<interfaces::Timestamp> time) const
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.context.local");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "LocalContext.readBatch");
    const auto routed = m_impl->route();
    if (!routed)
    {
        return interfaces::Unexpected(routed.getError());
    }
    const auto& route = routed.getValue();
    if (route.servesPublished(time))
    {
        // Each column is what read() returns; one route keeps them on one published state.
        if (auto selection = interfaces::details::QueryAccess::requireBatchSelection(paths, attributes); !selection)
        {
            return interfaces::Unexpected(std::move(selection.getError()));
        }
        if (auto live = m_impl->liveGroupEngine(route, time, paths, attributes, *this))
        {
            if (!*live)
            {
                return interfaces::Unexpected(std::move(live->getError()));
            }
            if (auto hit = m_impl->readFresh(paths, attributes))
            {
                return std::move(*hit);
            }
            auto columns = live->getValue()->readBatch(paths, attributes);
            if (!columns)
            {
                return interfaces::Unexpected(refuseLiveGroup(std::move(columns.getError())));
            }
            m_impl->joinRead(paths, attributes);
            return columns;
        }
        const PublishedData published(*this, m_impl->ovStage->getStageId(), route.running, m_impl->structureMemo);
        std::vector<Values> columns;
        columns.reserve(attributes.size());
        for (const auto& attribute : attributes)
        {
            auto values = published.read(paths, attribute, time);
            if (!values)
            {
                return interfaces::Unexpected(std::move(values.getError()));
            }
            columns.push_back(std::move(values.getValue()));
        }
        return columns;
    }
    auto engine = m_impl->checkPhysicsBatch(attributes, time, [&](const auto& name) { return std::tie(paths, name); });
    if (!engine)
    {
        return interfaces::Unexpected(engine.getError());
    }
    return engine.getValue()->readBatch(paths, attributes);
}

Result<void> LocalContext::writeBatch(const std::vector<interfaces::AttributeWrite>& writes,
                                      std::optional<interfaces::Timestamp> time)
{
    // A caller of the context has no participant identity, so it sets no time: refused before anything is applied.
    if (time)
    {
        return interfaces::Unexpected(interfaces::details::makeTimedWriteRefusal());
    }
    // One write is taken as its single write is, on every route, so it has one outcome however it is handed over.
    if (writes.size() == 1)
    {
        return write(writes.front().paths, writes.front().attribute, writes.front().values);
    }
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.context.local");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "LocalContext.writeBatch");
    for (const auto& write : writes)
    {
        if (auto refused = refuseReservedInput(write.attribute); !refused)
        {
            return refused;
        }
    }
    // The route and the check of physics may wait without the interpreter lock, so a batch the run may take as input
    // owns its values first, as the simulation's execution owns them before it waits: before the first start, whose
    // input it is at time zero, or once the run has started.
    const auto stageId = m_impl->ovStage->getStageId();
    const bool mayQueue = m_impl->isSimulating() && (hasRunMapping(stageId) || beforeFirstStart(stageId));
    std::vector<interfaces::AttributeWrite> owned;
    if (mayQueue)
    {
        owned.reserve(writes.size());
        for (const auto& write : writes)
        {
            owned.push_back({ write.paths, write.attribute, ownValues(write.values) });
        }
    }
    // The values every consumer after the route's wait takes: owned where the run may take them, as above.
    const auto& batch = mayQueue ? owned : writes;
    const auto routed = m_impl->route();
    if (!routed)
    {
        return interfaces::Unexpected(routed.getError());
    }
    const auto& route = routed.getValue();
    if (route.running)
    {
        return m_impl->writeRunningBatch(*route.access, batch, *this);
    }
    const auto select = [](const auto& write) { return std::tie(write.paths, write.attribute); };
    const auto run = m_impl->runJournal();
    const auto provider = Impl::boundProvider(run);
    auto engine = m_impl->checkPhysicsBatch(batch, std::nullopt, select, provider ? &*provider : nullptr);
    if (engine)
    {
        if (auto filed = m_impl->fileEngineWrite(*engine.getValue(), batch, true, run))
        {
            return std::move(*filed);
        }
        return engine.getValue()->writeBatch(batch);
    }
    // Once the run has started, a batch outside its activations that physics serves no column of is the run's input at
    // its earliest open position, as one input, each column planned or converted as its single write is; physics is
    // asked of each column alone, so a column it serves, or serves in part, keeps the refusal. Before the first start,
    // each column is admitted as its single write is (write()), whatever physics answered: a column that only some
    // selected prims have, engine data included, refuses the batch whole with host code's refusal of a missing
    // attribute, before anything is applied. The batch is the run's input at time zero only where no selected
    // prim has any of its attributes and each column names its prims; any other batch keeps the refusal, so its columns
    // are written one by one: authored, typed and broadcast as single writes, or refused as they are. Engine data,
    // world poses and the names the stage converts keep the refusal too, as their single writes go to physics or author
    // the stage instead, and so does a selection that cannot be read or a predicate, which the run cannot take.
    bool timeZeroInput = false;
    std::optional<interfaces::Status> lacking;
    if (route.published && beforeFirstStart(stageId, *route.access))
    {
        timeZeroInput = true;
        for (const auto& write : batch)
        {
            const bool converted = usd::details::isConvertedForRun(write.attribute);
            bool engineData = false;
            Result<Holding> holding = Holding{};
            {
                std::shared_lock<std::shared_mutex> shared(m_impl->writeMutex);
                engineData = isEngineData(stageId, write.attribute, write.paths, *m_impl->ovStage, *this);
                holding = holdingOf(stageId, write.paths, write.attribute, *m_impl->ovStage, *this);
            }
            // A name the stage converts, world poses included, is authored by its single write, which refuses only what
            // it cannot convert.
            if (!converted && holding && holding.getValue().some && !holding.getValue().all)
            {
                lacking = interfaces::Status{ StatusCode::eNotFound,
                                              "Prim '" + holding.getValue().lacking + "' has no attribute '" +
                                                  write.attribute + "'",
                                              {} };
                break;
            }
            if (engineData || converted || !interfaces::details::QueryAccess::pathList(write.paths) || !holding ||
                holding.getValue().all)
            {
                timeZeroInput = false;
            }
        }
    }
    // What physics owns, or a run that started meanwhile, is answered as the single write answers it.
    if (lacking && !physics::isPhysicsOwned(engine.getError()) &&
        !interfaces::details::isSimulationRunning(engine.getError()))
    {
        return interfaces::Unexpected(std::move(*lacking));
    }
    const bool stageOnly =
        route.outside && route.published && interfaces::details::allowsScalarFallback(engine.getError()) &&
        (hasRunMapping(stageId) || timeZeroInput) &&
        std::all_of(batch.begin(), batch.end(),
                    [&](const interfaces::AttributeWrite& write)
                    {
                        const auto served = m_impl->checkPhysicsBatch(std::vector{ write }, std::nullopt, select);
                        return !served && interfaces::details::allowsScalarFallback(served.getError());
                    });
    if (!stageOnly)
    {
        return interfaces::Unexpected(engine.getError());
    }
    // Each column is refused as its single write refuses it: structure, the transforms the stage generates, which it
    // takes only as it stores them, and a force that the run's engine does not apply.
    // An earlier column's rows, which the run checks with the whole batch, are checked first, as a running batch
    // checks them column by column.
    const auto bound = [this] { return m_impl->boundEngine(); };
    for (auto write = batch.begin(); write != batch.end(); ++write)
    {
        if (auto structural = refuseStructuralInput(write->attribute))
        {
            return interfaces::Unexpected(std::move(*structural));
        }
        if (auto generated = refuseGeneratedInput(write->attribute))
        {
            return interfaces::Unexpected(std::move(*generated));
        }
        if (std::holds_alternative<Values::ArrayList>(write->values.getStorage()))
        {
            return refuseBatchColumn(write->attribute);
        }
        std::shared_lock<std::shared_mutex> shared(m_impl->writeMutex);
        if (auto refused = refuseUnservedForce(write->paths, write->attribute, bound, stageId, *m_impl->ovStage, *this);
            !refused)
        {
            for (auto earlier = batch.begin(); earlier != write; ++earlier)
            {
                if (auto rows =
                        checkRunInputRows(earlier->paths, earlier->attribute, earlier->values, *m_impl->ovStage, false);
                    !rows)
                {
                    return rows;
                }
            }
            return refused;
        }
    }
    // The values the batch owns, which the run takes, typed as an untimed write types them.
    return m_impl->writeInputBatch(*route.access, batch, this);
}

Result<void> LocalContext::write(const interfaces::Query& paths,
                                 std::string_view attribute,
                                 Values values,
                                 std::optional<interfaces::Timestamp> time)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.context.local");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "LocalContext.write");
    // A caller of the context has no participant identity, so it sets no time: refused before anything is applied.
    if (time)
    {
        return interfaces::Unexpected(interfaces::details::makeTimedWriteRefusal());
    }
    if (auto refused = refuseReservedInput(attribute); !refused)
    {
        return refused;
    }
    // The route may wait without the interpreter lock, so a world pose, which a run takes as input where no engine
    // does, owns its values first, as the simulation owns them before it waits, and so does a write before the first
    // start, which is the run's input where the stage lacks the attribute.
    const bool owned = interfaces::details::isPackedWorldPose(attribute) ||
                       (m_impl->isSimulating() && beforeFirstStart(m_impl->ovStage->getStageId()));
    if (owned)
    {
        values = ownValues(values);
    }
    const auto routed = m_impl->route();
    if (!routed)
    {
        return interfaces::Unexpected(routed.getError());
    }
    const auto& route = routed.getValue();
    // While a run is in progress, paused or not, a force that its engine does not apply is refused: the stage would
    // take it as input that nothing applies.
    if (route.published)
    {
        const auto bound = [this] { return m_impl->boundEngine(); };
        std::shared_lock<std::shared_mutex> shared(m_impl->writeMutex);
        if (auto refused =
                refuseUnservedForce(paths, attribute, bound, m_impl->ovStage->getStageId(), *m_impl->ovStage, *this);
            !refused)
        {
            return refused;
        }
    }
    if (route.running)
    {
        // The run takes no structure as input, and generated transforms only as the stage stores them.
        if (auto structural = refuseStructuralInput(attribute))
        {
            return interfaces::Unexpected(std::move(*structural));
        }
        if (auto generated = refuseGeneratedInput(attribute))
        {
            return interfaces::Unexpected(std::move(*generated));
        }
        Result<physics::FieldOwner> owner = physics::FieldOwner::eStage;
        Result<void> rows;
        {
            std::shared_lock<std::shared_mutex> shared(m_impl->writeMutex);
            owner = classifyWrite(m_impl->ovStage->getStageId(), attribute, paths, *m_impl->ovStage, *this);
            if (owner)
            {
                rows = checkRunInputRows(paths, attribute, values, *m_impl->ovStage, false);
            }
        }
        if (!owner)
        {
            return interfaces::Unexpected(owner.getError());
        }
        // Physics takes engine data as a command, and the stage takes stage attributes as input to the run's next step.
        if (isEngineWrite(attribute, owner.getValue()))
        {
            return m_impl->writeEngineField(*route.access, paths, attribute, std::move(values));
        }
        if (!rows)
        {
            return rows;
        }
        return _writeStage(paths, attribute, std::move(values), nullptr);
    }
    const auto engine = m_impl->physicsContext();
    if (!engine)
    {
        return m_impl->openUsd->write(paths, attribute, std::move(values));
    }
    // Before the first start of a simulation over the stage, decided on the whole selection before anything changes: an
    // attribute that every selected prim has is authored as without a simulation, and one that none has is the run's
    // input at time zero, whatever the values' kind or type name. A selection that only some prims of have it is
    // refused whole, with host code's refusal of a missing attribute, and so is engine data that not every prim has:
    // the stage never creates it. A name the stage converts into the attributes it stores, such as a mass field or a
    // masked articulation field, is authored as host code's write, which refuses what the stage cannot convert; it
    // converts only numbers, so other values are refused as a missing attribute.
    std::optional<Values> timeZeroInput;
    std::optional<interfaces::Status> refusal;
    const auto stageId = m_impl->ovStage->getStageId();
    if (route.published && beforeFirstStart(stageId, *route.access))
    {
        bool engineData = false;
        Result<Holding> holding = Holding{};
        {
            std::shared_lock<std::shared_mutex> shared(m_impl->writeMutex);
            engineData = isEngineData(stageId, attribute, paths, *m_impl->ovStage, *this);
            holding = holdingOf(stageId, paths, attribute, *m_impl->ovStage, *this);
        }
        const bool converted = usd::details::isConvertedForRun(attribute);
        const bool numbers = std::holds_alternative<isaacsim::common::array::Array>(values.getStorage());
        // A selection that cannot be read is authored as without a simulation, which refuses it.
        if (holding && !holding.getValue().all)
        {
            if ((converted && !numbers) || (!converted && (engineData || holding.getValue().some)))
            {
                refusal = interfaces::Status{ StatusCode::eNotFound,
                                              "Prim '" + holding.getValue().lacking + "' has no attribute '" +
                                                  std::string(attribute) + "'",
                                              {} };
            }
            else if (!converted)
            {
                // Values owned before the route waited, or, where a simulation appeared meanwhile, now; the time-zero
                // input keeps the type they name.
                timeZeroInput = owned ? values : ownValues(values);
            }
        }
        // Engine data is written without a type name, so the type cannot create it where the stage converts it.
        if (engineData)
        {
            values.setTypeName(std::nullopt);
        }
    }
    const auto writeStage = [&](Values stageValues, const Result<void>& physicsResult) -> Result<void>
    {
        if (refusal)
        {
            return resolveFallback(physicsResult, Result<void>(interfaces::Unexpected(*refusal)));
        }
        if (timeZeroInput)
        {
            return m_impl->writeTimedInput(*route.access, paths, attribute, std::move(*timeZeroInput), std::nullopt,
                                           readPlanSource(stageId, attribute), this);
        }
        return _writeStage(paths, attribute, std::move(stageValues), &physicsResult);
    };
    // During a bound run, in an activation or while paused, physics applies the write before its next step; a write
    // physics refuses falls back to the stage as below.
    if (auto filed =
            m_impl->fileEngineWrite(*engine, { { paths, std::string(attribute), values } }, false, m_impl->runJournal()))
    {
        if (*filed || physics::isPhysicsOwned(filed->getError()) ||
            interfaces::details::isSimulationRunning(filed->getError()))
        {
            return std::move(*filed);
        }
        return writeStage(std::move(values), *filed);
    }
    // Physics receives a copy, so the values are still available for the fallback.
    auto result = engine->write(paths, attribute, values);
    if (result || physics::isPhysicsOwned(result.getError()))
    {
        return result;
    }
    return writeStage(std::move(values), result);
}

Result<void> LocalContext::_writeStage(const interfaces::Query& paths,
                                       std::string_view attribute,
                                       Values values,
                                       const Result<void>* physicsResult)
{
    // The stage's outcome, or the physics failure that explains it better when physics was asked.
    const auto choose = [physicsResult](Result<void> stage)
    { return physicsResult ? chooseFallback(*physicsResult, std::move(stage)) : stage; };
    const auto resolve = [physicsResult](Result<void> stage)
    { return physicsResult ? resolveFallback(*physicsResult, std::move(stage)) : stage; };
    auto& ovStage = *m_impl->ovStage;
    {
        std::shared_lock<std::shared_mutex> shared(m_impl->writeMutex);
        // A write that a run takes may wait for a publication without the interpreter lock, so the USD context releases
        // this lock just before, as it releases its own: a thread that waits for it while holding the interpreter
        // lock would keep the publication from ending. A write that authors the stage keeps it.
        const usd::details::RunInputRelease release(
            [&shared]
            {
                if (shared.owns_lock())
                {
                    shared.unlock();
                }
            });
        // A simulation running over the stage creates an attribute it lacks from the values it is written, so untyped
        // values are written with the type the prims' schemas declare named where they hold it
        // (details::CreationTypes); refused that way, as a prim stores the attribute with another type, they are
        // written as given. Without a run, the stage refuses an attribute it lacks, which the schema fallback path
        // below creates with its declared type.
        std::optional<Result<void>> typedWrite;
        if (const auto run = isaacsim::usd::ovstage::runInputId(ovStage.getStageId()))
        {
            if (auto typed = m_impl->creationTypes.name(paths, attribute, values, ovStage, *this, run))
            {
                typedWrite.emplace(ovStage.write(paths, attribute, std::move(*typed)));
            }
        }
        // A run that ends between runInputId() and the write leaves the typed values to the stage, which creates the
        // attribute the prims lack with the type they name, the declared one, without the removal below if a later
        // write fails.
        if (typedWrite && (*typedWrite || typedWrite->getError().code != interfaces::StatusCode::eInvalidArgument ||
                           typedWrite->getError().details.count("mutation_started") != 0))
        {
            // A run creates the attributes it lacks, so its refusals are failures of the write, never a missing
            // attribute that a physics precondition failure would explain better.
            return choose(std::move(*typedWrite));
        }
        if (!shared.owns_lock())
        {
            shared.lock();
        }
        auto written = ovStage.write(paths, attribute, values);
        if (written || written.getError().code != interfaces::StatusCode::eNotFound)
        {
            return resolve(std::move(written));
        }
    }
    // OVStage stores only the authored attributes of some prims, whose reads return the schema fallback; a write to
    // them creates the attribute with its declared type first, and removes it again if the write still fails. No other
    // operation of this context on the OVStage stage runs meanwhile, so the attributes removed are only those created
    // here; another owner of the stage that changes it meanwhile can still make a creation or a removal fail.
    std::unique_lock<std::shared_mutex> exclusive(m_impl->writeMutex);
    // A run that started meanwhile takes the writes below; release the lock for it, as above.
    const usd::details::RunInputRelease release(
        [&exclusive]
        {
            if (exclusive.owns_lock())
            {
                exclusive.unlock();
            }
        });
    auto written = ovStage.write(paths, attribute, values);
    if (written || written.getError().code != interfaces::StatusCode::eNotFound)
    {
        return resolve(std::move(written));
    }
    // Physics has already declined the write, so whether a prim lacks the attribute is OVStage's answer alone. The
    // OVStage stage is used directly, not through this context, whose operations would take the lock held here.
    auto created = details::createSchemaAttributes(
        paths, attribute, ovStage, *this, [&](const interfaces::Query& prim) { return ovStage.read(prim, attribute); },
        ovStage);
    if (!created)
    {
        return resolve(Result<void>(interfaces::Unexpected(std::move(created.getError()))));
    }
    if (created.getValue().empty())
    {
        return resolve(std::move(written));
    }
    auto retried = ovStage.write(paths, attribute, std::move(values));
    if (!retried)
    {
        details::removeSchemaAttributes(created.getValue(), attribute, ovStage);
    }
    return resolve(std::move(retried));
}

Result<void> LocalContext::create()
{
    return m_impl->forward([](auto& stage) { return stage.create(); });
}

Result<void> LocalContext::create(const interfaces::StageSource& source)
{
    return m_impl->forward([&](auto& stage) { return stage.create(source); });
}

Result<void> LocalContext::save() const
{
    return m_impl->forward([](auto& stage) { return stage.save(); });
}

Result<void> LocalContext::save(const interfaces::StageSink& sink) const
{
    return m_impl->forward([&](auto& stage) { return stage.save(sink); });
}

Result<void> LocalContext::addReferenceToStage(std::string_view usdPath,
                                               const interfaces::Query& paths,
                                               std::string_view typeName)
{
    return m_impl->forward([&](auto& stage) { return stage.addReferenceToStage(usdPath, paths, typeName); });
}

Result<void> LocalContext::setParameter(std::string_view provider, std::string_view name, interfaces::Parameter value)
{
    return m_impl->forward([&](auto& stage) { return stage.setParameter(provider, name, value); });
}

Result<interfaces::Parameter> LocalContext::getParameter(std::string_view provider, std::string_view name) const
{
    return m_impl->forward([&](auto& stage) { return stage.getParameter(provider, name); });
}

Result<std::vector<interfaces::SchemaAttribute>> LocalContext::getSchemaAttributes(
    const std::string& typeName, const std::vector<std::string>& appliedSchemas) const
{
    // OVStage has no schema registry, so both phases inspect OpenUSD's, which needs no stage. Each lookup builds a
    // stage, so its result is kept, as the schema registry does not change once the first lookup has registered the
    // bundled schemas.
    std::lock_guard<std::mutex> lock(m_impl->schemaMutex);
    auto key = std::make_pair(typeName, appliedSchemas);
    auto found = m_impl->schemaAttributes.find(key);
    if (found == m_impl->schemaAttributes.end())
    {
        found = m_impl->schemaAttributes
                    .emplace(std::move(key), m_impl->openUsd->getSchemaAttributes(typeName, appliedSchemas))
                    .first;
    }
    if (!found->second)
    {
        return found->second;
    }
    // Copies of an array share its buffer, so each caller gets its own fallback arrays, which it may change.
    auto attributes = found->second.getValue();
    for (auto& attribute : attributes)
    {
        if (auto* fallback =
                attribute.fallback ? std::get_if<isaacsim::common::array::Array>(&*attribute.fallback) : nullptr)
        {
            *fallback = fallback->copy();
        }
    }
    return attributes;
}

Result<bool> LocalContext::canApplyApiSchema(const std::string& typeName, const std::string& apiSchema) const
{
    return m_impl->openUsd->canApplyApiSchema(typeName, apiSchema);
}

Result<std::vector<interfaces::VariantSets>> LocalContext::getVariantSets(const interfaces::Query& paths) const
{
    return m_impl->forward([&](auto& stage) { return stage.getVariantSets(paths); });
}

Result<std::vector<interfaces::VariantSelection>> LocalContext::getVariantSelection(const interfaces::Query& paths) const
{
    return m_impl->forward([&](auto& stage) { return stage.getVariantSelection(paths); });
}

Result<void> LocalContext::setVariantSelection(const interfaces::Query& paths,
                                               const interfaces::VariantSelection& variants)
{
    return m_impl->forward([&](auto& stage) { return stage.setVariantSelection(paths, variants); });
}

Result<std::vector<bool>> LocalContext::applyApi(const interfaces::Query& paths,
                                                 std::string_view schemaType,
                                                 std::optional<std::string_view> instanceName)
{
    return m_impl->forward([&](auto& stage) { return stage.applyApi(paths, schemaType, instanceName); });
}

Result<std::vector<bool>> LocalContext::removeApi(const interfaces::Query& paths,
                                                  std::string_view schemaType,
                                                  std::optional<std::string_view> instanceName)
{
    return m_impl->forward([&](auto& stage) { return stage.removeApi(paths, schemaType, instanceName); });
}

Result<std::vector<bool>> LocalContext::isA(const interfaces::Query& paths, std::string_view schemaType) const
{
    return m_impl->onStage([&](auto& stage) { return stage.isA(paths, schemaType); });
}

Result<std::vector<bool>> LocalContext::hasApi(const interfaces::Query& paths,
                                               std::string_view schemaType,
                                               std::optional<std::string_view> instanceName) const
{
    return m_impl->forward([&](auto& stage) { return stage.hasApi(paths, schemaType, instanceName); });
}

Result<void> LocalContext::definePrim(const interfaces::Query& paths, std::string_view typeName)
{
    return m_impl->forward([&](auto& stage) { return stage.definePrim(paths, typeName); });
}

Result<void> LocalContext::clonePrim(std::string_view source, const std::vector<std::string>& targets)
{
    return m_impl->forward([&](auto& stage) { return stage.clonePrim(source, targets); });
}

Result<void> LocalContext::removePrim(const interfaces::Query& paths)
{
    return m_impl->forward([&](auto& stage) { return stage.removePrim(paths); });
}

Result<void> LocalContext::movePrim(std::string_view from, std::string_view to)
{
    return m_impl->forward([&](auto& stage) { return stage.movePrim(from, to); });
}

Result<void> LocalContext::createPrimAttribute(const interfaces::Query& paths,
                                               std::string_view attribute,
                                               std::string_view typeName)
{
    return m_impl->forward([&](auto& stage) { return stage.createPrimAttribute(paths, attribute, typeName); });
}

Result<void> LocalContext::removePrimAttribute(const interfaces::Query& paths, std::string_view attribute)
{
    return m_impl->forward([&](auto& stage) { return stage.removePrimAttribute(paths, attribute); });
}

Result<std::vector<interfaces::AttributeConnections>> LocalContext::getPrimAttributeConnections(
    const interfaces::Query& paths, std::string_view attribute) const
{
    return m_impl->forward([&](auto& stage) { return stage.getPrimAttributeConnections(paths, attribute); });
}

Result<void> LocalContext::setPrimAttributeConnections(const interfaces::Query& paths,
                                                       std::string_view attribute,
                                                       const std::vector<interfaces::AttributeConnections>& sources)
{
    return m_impl->forward([&](auto& stage) { return stage.setPrimAttributeConnections(paths, attribute, sources); });
}

Result<std::vector<std::vector<std::string>>> LocalContext::getPrimRelationshipTargets(const interfaces::Query& paths,
                                                                                       std::string_view relationship) const
{
    return m_impl->onStage([&](auto& stage) { return stage.getPrimRelationshipTargets(paths, relationship); });
}

Result<void> LocalContext::setPrimRelationshipTargets(const interfaces::Query& paths,
                                                      std::string_view relationship,
                                                      const std::vector<std::vector<std::string>>& targets)
{
    return m_impl->onStage([&](auto& stage) { return stage.setPrimRelationshipTargets(paths, relationship, targets); });
}

Result<interfaces::Values> LocalContext::getPrimPropertyMetadata(const interfaces::Query& paths,
                                                                 std::string_view property,
                                                                 std::string_view key) const
{
    return m_impl->onStage([&](auto& stage) { return stage.getPrimPropertyMetadata(paths, property, key); });
}

Result<void> LocalContext::setPrimPropertyMetadata(const interfaces::Query& paths,
                                                   std::string_view property,
                                                   std::string_view key,
                                                   const interfaces::Values& values)
{
    return m_impl->onStage([&](auto& stage) { return stage.setPrimPropertyMetadata(paths, property, key, values); });
}

} // namespace local
} // namespace context
} // namespace isaacsim
