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

#include "details/ArticulationAttributes.hpp"
#include "details/AttributeLayout.hpp"
#include "details/GeneratedAttributes.hpp"
#include "details/UsdOperations.hpp"

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Functions.hpp>
#include <isaacsim/common/array/Index.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/exceptions/Exceptions.hpp>
#include <isaacsim/common/exceptions/details/CallScope.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/IPrim.hpp>
#include <isaacsim/common/interfaces/IStage.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>
#include <isaacsim/common/interfaces/details/PhysicsFields.hpp>
#include <isaacsim/common/interfaces/details/ProgressionSchema.hpp>
#include <isaacsim/common/interfaces/details/QueryAccess.hpp>
#include <isaacsim/common/ovstage/details/TransformAccess.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>
#include <isaacsim/context/usd/Backend.hpp>
#include <isaacsim/context/usd/UsdContext.hpp>
#include <isaacsim/context/usd/details/ArticulationAttributes.hpp>
#include <isaacsim/context/usd/details/GeneratedAttributes.hpp>
#include <isaacsim/context/usd/details/RunInputRelease.hpp>
#include <isaacsim/usd/openusd/Usd.hpp>
#include <isaacsim/usd/ovstage/RunAccess.hpp>
#include <isaacsim/usd/ovstage/StageConvention.hpp>
#include <isaacsim/usd/ovstage/Usd.hpp>
#include <isaacsim/usd/ovstage/WorldState.hpp>

#include <algorithm>
#include <atomic>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <functional>
#include <iterator>
#include <memory>
#include <mutex>
#include <optional>
#include <shared_mutex>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>
#include <type_traits>
#include <unordered_set>
#include <utility>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace context
{
namespace usd
{

namespace
{

namespace exceptions = isaacsim::common::exceptions;
namespace openusd = isaacsim::usd::openusd;
namespace ovstage = isaacsim::usd::ovstage;

using details::AttributeValues;
using details::UsdOperations;
using details::VariantMap;
using interfaces::Query;
using interfaces::Result;
using interfaces::Status;
using interfaces::StatusCode;
using interfaces::Unexpected;
using interfaces::Values;
using interfaces::details::QueryAccess;
using interfaces::details::QueryOperation;

Unexpected makeFailure(StatusCode code, std::string message)
{
    return Unexpected(Status{ code, std::move(message), {} });
}

/**
 * @brief Runs a backend call, converting its exceptions into failures.
 * @details Backends report unsupported operations with a plain std::logic_error, so it is caught after
 * its subclasses, which report invalid arguments.
 */
template <class Operation>
auto callBackend(Operation&& operation) -> decltype(operation())
{
    try
    {
        return operation();
    }
    catch (const Status& error)
    {
        return Unexpected(error);
    }
    catch (const interfaces::StatusError& error)
    {
        // Keeps the code and details of a status a backend reports by throwing.
        return Unexpected(error.getStatus());
    }
    catch (const exceptions::PrimPathError& error)
    {
        return makeFailure(StatusCode::eNotFound, error.what());
    }
    catch (const exceptions::AttributeNameError& error)
    {
        return makeFailure(StatusCode::eNotFound, error.what());
    }
    catch (const exceptions::PrimPathStringError& error)
    {
        return makeFailure(StatusCode::eInvalidArgument, error.what());
    }
    catch (const exceptions::ValueTypeError& error)
    {
        return makeFailure(StatusCode::eInvalidArgument, error.what());
    }
    catch (const std::invalid_argument& error)
    {
        return makeFailure(StatusCode::eInvalidArgument, error.what());
    }
    catch (const std::out_of_range& error)
    {
        return makeFailure(StatusCode::eInvalidArgument, error.what());
    }
    catch (const std::length_error& error)
    {
        return makeFailure(StatusCode::eInvalidArgument, error.what());
    }
    catch (const std::domain_error& error)
    {
        return makeFailure(StatusCode::eInvalidArgument, error.what());
    }
    catch (const std::logic_error& error)
    {
        return makeFailure(StatusCode::eNotSupported, error.what());
    }
    catch (const std::exception& error)
    {
        return makeFailure(StatusCode::eInternalError, error.what());
    }
}


std::optional<std::string> toOptionalString(std::optional<std::string_view> text)
{
    return text ? std::optional<std::string>(std::string(*text)) : std::nullopt;
}

AttributeValues toAttributeValues(Values values)
{
    return std::visit(
        [](auto&& storage) -> AttributeValues
        {
            using Type = std::decay_t<decltype(storage)>;
            if constexpr (std::is_same_v<Type, std::string>)
            {
                return std::vector<std::string>{ std::move(storage) };
            }
            else if constexpr (std::is_same_v<Type, isaacsim::common::array::Array>)
            {
                // Backends index numeric values by prim, so a single 0-D value becomes a batch of one.
                if (storage.ndim() == 0)
                {
                    return storage.reshape(isaacsim::common::array::Shape(std::vector<int64_t>{ 1 }));
                }
                return std::move(storage);
            }
            else if constexpr (std::is_same_v<Type, Values::ArrayList>)
            {
                throw std::invalid_argument("Multi-array values are not supported by USD attributes");
            }
            else
            {
                return std::move(storage);
            }
        },
        std::move(values.getStorage()));
}

/**
 * @brief Repeats a single metadata value (a string, a 0-D array, or a batch of one) for every path.
 */
Values repeatSingleValue(Values values, size_t pathCount)
{
    auto& storage = values.getStorage();
    if (const auto* single = std::get_if<std::string>(&storage))
    {
        return Values(Values::StringList(pathCount, *single));
    }
    if (values.getBatchSize() != 1 || pathCount == 1)
    {
        return values;
    }
    if (const auto* strings = std::get_if<Values::StringList>(&storage))
    {
        return Values(Values::StringList(pathCount, strings->front()));
    }
    if (const auto* lists = std::get_if<Values::NestedStringList>(&storage))
    {
        return Values(Values::NestedStringList(pathCount, lists->front()));
    }
    if (const auto* numeric = std::get_if<isaacsim::common::array::Array>(&storage))
    {
        // A 0-D value is a batch of one scalar; a batch of one keeps the shape of its row.
        const auto batch = numeric->ndim() == 0 ?
                               numeric->reshape(isaacsim::common::array::Shape(std::vector<int64_t>{ 1 })) :
                               *numeric;
        std::vector<int64_t> shape = batch.shape().shape();
        shape.front() = static_cast<int64_t>(pathCount);
        return Values(batch.broadcastTo(isaacsim::common::array::Shape(shape), true));
    }
    return values;
}

// The scoped fields include the MassAPI defaults. An ordinary USD property read preserves absence.
// Native OVStage predicates can inspect stored fields. These fields are resolved by UsdContext itself.
bool hasGeneratedPredicate(const Query& query)
{
    const auto& predicates = QueryAccess::predicates(query);
    return std::any_of(
        predicates.begin(), predicates.end(),
        [&](const auto& predicate)
        { return predicate.operation == QueryOperation::eHas && details::isConvertedForRun(predicate.attribute); });
}

/**
 * @brief Names text values read from prims with the type that every prim stores the attribute with, such as `token` or
 * `token_array`.
 * @details Only text values without a type name are named. OpenUSD names an unauthored attribute by its schema
 * declaration, so a schema fallback takes part as its declared type there. A failed lookup, an empty type name, or a
 * type whose scalar or array kind the values do not have leaves the values unnamed. Prims that store different types
 * leave the values unnamed too, except in a isaacsim::common::exceptions::details::OneTypeScope, where the read is
 * refused.
 * @return Success; StatusCode::eInvalidArgument with the `attribute` and `incompatible_rows` details for prims that
 * store different types in a one-type scope.
 */
Result<void> nameStoredText(Values& values,
                            const std::vector<std::string>& paths,
                            const std::string& attribute,
                            const UsdOperations& operations,
                            int64_t stageId)
{
    const bool scalar = std::holds_alternative<Values::StringList>(values.getStorage());
    if (values.getTypeName() || !(scalar || std::holds_alternative<Values::NestedStringList>(values.getStorage())))
    {
        return {};
    }
    // UsdContext::read() returns before this step for an empty selection, so stored.front() below has a row.
    assert(!paths.empty());
    std::vector<std::string> stored;
    stored.reserve(paths.size());
    for (const auto& path : paths)
    {
        try
        {
            stored.push_back(operations.getPrimAttributeTypeName(stageId, path, attribute));
        }
        catch (const std::exception&)
        {
            return {};
        }
        if (stored.back().empty())
        {
            return {};
        }
    }
    const auto other =
        std::find_if(stored.begin(), stored.end(), [&](const auto& type) { return type != stored.front(); });
    if (other != stored.end())
    {
        if (!exceptions::details::OneTypeScope::isActive())
        {
            return {};
        }
        const auto row = static_cast<size_t>(other - stored.begin());
        return Unexpected(Status{
            StatusCode::eInvalidArgument,
            "Attribute '" + attribute + "' is stored as different text types on the selected prims (" + stored.front() +
                " on " + paths.front() + ", " + *other + " on " + paths[row] + "); read those prims separately",
            { { "attribute", attribute }, { std::string(interfaces::details::g_kIncompatibleRowsDetail), true } } });
    }
    // A USD array type, such as `token[]`, is named `token_array`; a scalar type names one string per prim.
    constexpr std::string_view arraySuffix = "[]";
    std::string typeName = stored.front();
    const bool array = typeName.size() > arraySuffix.size() &&
                       typeName.compare(typeName.size() - arraySuffix.size(), arraySuffix.size(), arraySuffix) == 0;
    if (array == scalar)
    {
        return {};
    }
    if (array)
    {
        typeName.replace(typeName.size() - arraySuffix.size(), arraySuffix.size(), "_array");
    }
    values.setTypeName(std::move(typeName));
    return {};
}

void ensureMassApi(const UsdOperations& operations, int64_t stageId, const std::string& path)
{
    if (!operations.hasApi(stageId, path, "PhysicsMassAPI", std::nullopt) &&
        !operations.applyApi(stageId, path, "PhysicsMassAPI", std::nullopt))
    {
        throw std::runtime_error("Could not apply PhysicsMassAPI to '" + path + "'");
    }
}

std::optional<double> toNumber(const interfaces::Parameter& value)
{
    if (const auto* real = std::get_if<double>(&value))
    {
        return *real;
    }
    if (const auto* integer = std::get_if<int64_t>(&value))
    {
        return static_cast<double>(*integer);
    }
    return std::nullopt;
}

interfaces::Parameter makeNumber(float value)
{
    return interfaces::Parameter(std::in_place_type<double>, static_cast<double>(value));
}

/**
 * @brief Holds a context's lock shared, and records the hold for the calling thread.
 * @details A notice listener runs on the thread of the operation that sent the notice, so a close() from it would wait
 * for that operation forever; close() checks the record and fails instead.
 */
class SharedAccess
{
public:
    explicit SharedAccess(std::shared_mutex& mutex) : m_lock(mutex)
    {
        _held().push_back(&mutex);
    }

    ~SharedAccess()
    {
        unlock();
    }

    SharedAccess(const SharedAccess&) = delete;
    SharedAccess& operator=(const SharedAccess&) = delete;

    bool ownsLock() const noexcept
    {
        return m_lock.owns_lock();
    }

    void unlock()
    {
        if (m_lock.owns_lock())
        {
            auto& mutexes = _held();
            mutexes.erase(std::find(mutexes.begin(), mutexes.end(), m_lock.mutex()));
            m_lock.unlock();
        }
    }

    /** @brief Whether the calling thread holds the lock shared. */
    static bool isHeld(const std::shared_mutex& mutex)
    {
        const auto& mutexes = _held();
        return std::find(mutexes.begin(), mutexes.end(), &mutex) != mutexes.end();
    }

private:
    static std::vector<const std::shared_mutex*>& _held()
    {
        thread_local std::vector<const std::shared_mutex*> s_mutexes;
        return s_mutexes;
    }

    std::shared_lock<std::shared_mutex> m_lock;
};

} // namespace

/**
 * @brief Stage identifier and backend of one UsdContext.
 */
class UsdContext::Impl
{
public:
    explicit Impl(Backend backend) : backend(backend), operations(details::getOperations(backend))
    {
    }

    /** @brief Resolve predicates against current content; explicit lists retain order and duplicates. */
    std::vector<std::string> selectPaths(const Query& query, int64_t id) const
    {
        auto valid = QueryAccess::validateStructure(query);
        if (!valid)
        {
            throw std::move(valid.getError());
        }
        if (const auto* paths = QueryAccess::pathList(query))
        {
            return *paths;
        }
        const auto& predicates = QueryAccess::predicates(query);
        for (const auto& predicate : predicates)
        {
            const auto& name = predicate.attribute;
            const bool supported =
                predicate.operation == QueryOperation::eHas ||
                (predicate.operation == QueryOperation::eIn && (name == "usd-path" || name == "usd-prim-type")) ||
                (predicate.operation == QueryOperation::ePrefix && name == "usd-path") ||
                (predicate.operation == QueryOperation::eContains &&
                 (name == "usd-prim-type" || name == "usd-schemas" || name == "usd-prim-type-hierarchy" ||
                  name == "usd-schemas-hierarchy"));
            if (predicate.negated || !supported)
            {
                throw Status{ StatusCode::eNotSupported, "Unsupported predicate on '" + name + "'", {} };
            }
            if (predicate.operation == QueryOperation::eIn && name == "usd-path")
            {
                for (const auto& path : std::get<std::vector<std::string>>(predicate.operand))
                {
                    const bool validPath = backend == Backend::eOvStage ? ovstage::isValidPathString(path) :
                                                                          openusd::isValidPathString(path);
                    if (path.empty() || path.front() != '/' || !validPath ||
                        path.find_first_of(".{}[]") != std::string::npos)
                    {
                        throw Status{ StatusCode::eInvalidArgument, "Invalid absolute prim path '" + path + "'", {} };
                    }
                }
            }
        }
        if (backend == Backend::eOvStage && !hasGeneratedPredicate(query))
        {
            auto state = ovstage::WorldState::create(id);
            if (!state)
            {
                throw std::move(state.getError());
            }
            auto floor = state.getValue()->getWriteFloor();
            if (!floor)
            {
                throw std::move(floor.getError());
            }
            auto selected = state.getValue()->read(query, "usd-path", floor.getValue());
            if (!selected)
            {
                throw std::move(selected.getError());
            }
            return std::get<Values::StringList>(selected.getValue().getStorage());
        }
        auto matches = [&](const std::string& path, const interfaces::details::QueryPredicate& predicate)
        {
            const auto& name = predicate.attribute;
            if (predicate.operation == QueryOperation::eHas)
            {
                if (name == "usd-path" || name == "usd-active" || name == "usd-prim-type-hierarchy" ||
                    name == "usd-schemas-hierarchy")
                {
                    return true;
                }
                try
                {
                    if (const auto raw = interfaces::details::authoredMassField(name); !raw.empty())
                    {
                        // Bodies report their mass properties, with the schema fallback where none is authored or
                        // published, before and during a simulation alike.
                        return operations.hasApi(id, path, "PhysicsRigidBodyAPI", std::nullopt) ||
                               operations.hasApi(id, path, "PhysicsMassAPI", std::nullopt);
                    }
                    if (details::isArticulationAttribute(name) &&
                        !operations.hasApi(id, path, "PhysicsArticulationRootAPI", std::nullopt))
                    {
                        // A wrapper prim also reaches the root through its subtree, but only the root itself matches,
                        // so an ancestor does not select the same articulation again.
                        return false;
                    }
                    if (interfaces::details::isPackedWorldPose(name) ||
                        (name.compare(0, 6, "xform:") == 0 && details::isGeneratedAttribute(name, backend)))
                    {
                        return operations.isA(id, path, "Xformable");
                    }
                    if (details::isGeneratedAttribute(name, backend))
                    {
                        if (name.size() >= 7 && name.compare(name.size() - 7, 7, ":masked") == 0)
                        {
                            return false;
                        }
                        (void)details::readGeneratedAttribute(operations, id, { path }, name);
                    }
                    else
                    {
                        return operations.hasPrimAttributeValue(id, path, name);
                    }
                    return true;
                }
                catch (const interfaces::StatusError& error)
                {
                    if (interfaces::details::getAbsence(error.getStatus()) == interfaces::details::Absence::eAttribute ||
                        (details::isArticulationAttribute(name) && error.getStatus().code == StatusCode::eNotSupported))
                    {
                        return false;
                    }
                    throw;
                }
                catch (const exceptions::AttributeNameError&)
                {
                    return false;
                }
            }
            const auto& operands = std::get<std::vector<std::string>>(predicate.operand);
            if (predicate.operation == QueryOperation::eIn)
            {
                const auto value = name == "usd-prim-type" ? operations.getTypeName(id, path) : path;
                return std::find(operands.begin(), operands.end(), value) != operands.end();
            }
            if (predicate.operation == QueryOperation::ePrefix)
            {
                return path.compare(0, operands.front().size(), operands.front()) == 0;
            }
            if (name == "usd-prim-type")
            {
                return operations.getTypeName(id, path).find(operands.front()) != std::string::npos;
            }
            const auto names = name == "usd-prim-type-hierarchy" ?
                                   operations.getPrimTypeHierarchy(operations.getTypeName(id, path)) :
                               name == "usd-schemas-hierarchy" ?
                                   operations.getSchemaHierarchy(operations.getAppliedSchemas(id, path)) :
                                   operations.getAppliedSchemas(id, path);
            return std::find(names.begin(), names.end(), operands.front()) != names.end();
        };
        std::vector<std::string> selected;
        auto pending = operations.getChildren(id, "/");
        while (!pending.empty())
        {
            auto path = std::move(pending.back());
            pending.pop_back();
            auto children = operations.getChildren(id, path);
            pending.insert(pending.end(), children.begin(), children.end());
            if (std::all_of(predicates.begin(), predicates.end(),
                            [&](const auto& predicate) { return matches(path, predicate); }))
            {
                selected.push_back(std::move(path));
            }
        }
        return selected;
    }

    std::vector<std::string> selectPaths(const Query& query) const
    {
        return selectPaths(query, stageId);
    }

    /**
     * @brief Checks a stage that create() opened on the OVStage backend against the simulation stage convention, and
     * closes it if the check fails.
     *
     * @param[in] stageId Stage that create() opened and has not published.
     * @param[in] stageName Name of the stage in the failure message.
     *
     * @return Success, also on the OpenUSD backend, or the failure of the check.
     */
    Result<void> checkOpenedStage(int64_t stageId, const std::string& stageName) const
    {
        if (backend != Backend::eOvStage)
        {
            return {};
        }
        auto checked = ovstage::checkSimulationStage(stageId, stageName);
        if (!checked)
        {
            // Nothing else uses the stage yet, so it holds no values that another owner retains.
            std::vector<interfaces::Values::ArrayList> released;
            operations.closeStageReleasingArrays(stageId, released);
        }
        return checked;
    }

    /**
     * @brief Fails unless the stage has been created.
     */
    Result<void> requireCreated() const
    {
        if (stageId == -1)
        {
            return makeFailure(StatusCode::ePreconditionFailed, "Stage has not been created");
        }
        return {};
    }

    /**
     * @brief Fails with the given code unless every path refers to an existing prim, or optionally the pseudo-root.
     */
    Result<void> requirePrims(const std::vector<std::string>& paths, StatusCode code, bool allowPseudoRoot = false) const
    {
        for (const auto& path : paths)
        {
            if (!(allowPseudoRoot && path == "/") && !operations.isPrimValid(stageId, path))
            {
                return makeFailure(code, "Prim not found: '" + path + "'");
            }
        }
        return {};
    }

    /**
     * @brief Evaluates a per-prim backend predicate on each path.
     */
    template <class Predicate>
    Result<std::vector<bool>> queryPrims(const Query& paths, Predicate&& predicate) const
    {
        auto created = requireCreated();
        if (!created)
        {
            return Unexpected(std::move(created.getError()));
        }
        return callBackend(
            [&]() -> Result<std::vector<bool>>
            {
                std::vector<bool> flags;
                for (const auto& path : selectPaths(paths))
                {
                    flags.push_back(predicate(path));
                }
                return flags;
            });
    }

    /**
     * @brief Applies or removes an API schema on each path.
     */
    Result<std::vector<bool>> editApi(const Query& paths,
                                      std::string_view schemaType,
                                      std::optional<std::string_view> instanceName,
                                      bool apply)
    {
        auto created = requireCreated();
        if (!created)
        {
            return Unexpected(std::move(created.getError()));
        }
        return callBackend(
            [&]() -> Result<std::vector<bool>>
            {
                const std::string schema(schemaType);
                const auto instance = toOptionalString(instanceName);
                std::vector<bool> edited;
                for (const auto& path : selectPaths(paths))
                {
                    if (apply)
                    {
                        edited.push_back(operations.applyApi(stageId, path, schema, instance));
                    }
                    else
                    {
                        // A schema that is not applied counts as removed; OVStage reports it as a failure.
                        edited.push_back(!operations.hasApi(stageId, path, schema, instance) ||
                                         operations.removeApi(stageId, path, schema, instance));
                    }
                }
                return edited;
            });
    }

    /// Held shared, through SharedAccess, by read(), write(), removePrim(), removePrimAttribute(), save() and
    /// details::readStoredTable(), and exclusively by close() and destruction, which change the stage. close() releases
    /// nothing that Python owns while it holds it, since a Python caller can wait for it holding the GIL.
    mutable std::shared_mutex accessMutex;
    mutable std::mutex bufferMutex;
    std::mutex arrayWriteMutex;
    mutable std::unique_ptr<ovstage::WorldState> bufferWorld;
    /** @brief Saves the stage to a sink; the caller holds accessMutex. */
    Result<void> save(const interfaces::StageSink& sink) const
    {
        return callBackend(
            [&]() -> Result<void>
            {
                if (const auto* path = std::get_if<std::string>(&sink))
                {
                    if (path->empty())
                    {
                        return makeFailure(StatusCode::eInvalidArgument, "USD destination path must not be empty");
                    }
                    if (!operations.saveStage(stageId, *path))
                    {
                        return makeFailure(StatusCode::eInternalError, "Failed to save the stage to '" + *path + "'");
                    }
                    return {};
                }
                std::string text = operations.exportStageToString(stageId, /*layerStackOnly=*/false);
                if (text.empty())
                {
                    return makeFailure(StatusCode::eInternalError, "Failed to export the stage");
                }
                std::get<std::reference_wrapper<std::string>>(sink).get() = std::move(text);
                return {};
            });
    }

    /** @brief Destroys the buffer world, before the stage closes, and returns the rows it retained. */
    std::vector<interfaces::Values::ArrayList> releaseBuffers()
    {
        std::lock_guard bufferLock(bufferMutex);
        if (!bufferWorld)
        {
            return {};
        }
        auto arrays = bufferWorld->releaseArrays({}, {});
        bufferWorld.reset();
        return arrays;
    }
    ovstage::WorldState& buffers() const
    {
        std::lock_guard lock(bufferMutex);
        if (!bufferWorld)
        {
            auto created = ovstage::WorldState::create(stageId);
            if (!created)
            {
                throw std::move(created.getError());
            }
            bufferWorld = std::move(created.getValue());
        }
        return *bufferWorld;
    }
    Backend backend;
    const UsdOperations& operations;
    /// Also read without accessMutex, by getStageId(), getStagePointer(), create() and attach().
    std::atomic<int64_t> stageId{ -1 };
    bool ownsStage = true;
    std::optional<std::string> sourcePath;
};

UsdContext::UsdContext(Backend backend) : m_impl(std::make_unique<Impl>(backend))
{
}

UsdContext::~UsdContext()
{
    std::unique_lock accessLock(m_impl->accessMutex);
    {
        std::lock_guard bufferLock(m_impl->bufferMutex);
        m_impl->bufferWorld.reset();
    }
    if (m_impl->stageId != -1 && m_impl->ownsStage)
    {
        try
        {
            std::vector<interfaces::Values::ArrayList> released;
            m_impl->operations.closeStageReleasingArrays(m_impl->stageId, released);
        }
        catch (...)
        {
            // Destruction cannot report a failure; the backend keeps no other reference to the stage.
        }
    }
}

std::shared_ptr<UsdContext> makeUsdContext(Backend backend)
{
    return std::make_shared<UsdContext>(backend);
}

Backend UsdContext::getBackend() const noexcept
{
    return m_impl->backend;
}

int64_t UsdContext::getStageId() const noexcept
{
    return m_impl->stageId;
}

void* UsdContext::getStagePointer() const noexcept
{
    const int64_t stageId = m_impl->stageId;
    if (stageId == -1)
    {
        return nullptr;
    }
    try
    {
        return m_impl->operations.getStagePtr(stageId);
    }
    catch (...)
    {
        return nullptr;
    }
}

Result<void> UsdContext::attach(int64_t stageId)
{
    if (m_impl->stageId != -1)
    {
        return makeFailure(StatusCode::ePreconditionFailed, "Stage is already created");
    }
    return callBackend(
        [&]() -> Result<void>
        {
            if (stageId == -1 || !m_impl->operations.isStageValid(stageId))
            {
                return makeFailure(StatusCode::eNotFound, "No open stage has the identifier " + std::to_string(stageId));
            }
            if (m_impl->backend == Backend::eOvStage)
            {
                if (auto checked = ovstage::checkSimulationStage(stageId, "OVStage stage " + std::to_string(stageId));
                    !checked)
                {
                    return checked;
                }
            }
            // The stage is published last, so a call that finds it also finds the state that goes with it.
            m_impl->ownsStage = false;
            m_impl->stageId = stageId;
            return {};
        });
}

Result<void> UsdContext::close()
{
    // Destroyed after closeReleasingArrays() unlocks the context.
    std::vector<interfaces::Values::ArrayList> released;
    return closeReleasingArrays(released);
}

Result<void> UsdContext::closeReleasingArrays(std::vector<interfaces::Values::ArrayList>& released)
{
    if (SharedAccess::isHeld(m_impl->accessMutex))
    {
        return makeFailure(StatusCode::ePreconditionFailed,
                           "The context cannot close during one of its own operations, such as from its notice listener");
    }
    std::unique_lock accessLock(m_impl->accessMutex);
    auto created = m_impl->requireCreated();
    if (!created)
    {
        return created;
    }
    return callBackend(
        [&]() -> Result<void>
        {
            auto arrays = m_impl->releaseBuffers();
            released.insert(
                released.end(), std::make_move_iterator(arrays.begin()), std::make_move_iterator(arrays.end()));
            if (m_impl->ownsStage && !m_impl->operations.closeStageReleasingArrays(m_impl->stageId, released))
            {
                return makeFailure(StatusCode::eInternalError, "Failed to close the stage");
            }
            // The stage is unpublished last, so create() and attach() find the state reset once they find no stage.
            m_impl->ownsStage = true;
            m_impl->sourcePath.reset();
            m_impl->stageId = -1;
            return {};
        });
}

Result<void> UsdContext::create()
{
    if (m_impl->stageId != -1)
    {
        return makeFailure(StatusCode::ePreconditionFailed, "Stage is already created");
    }
    return callBackend(
        [&]() -> Result<void>
        {
            const int64_t stageId = m_impl->operations.createStage();
            if (stageId == -1)
            {
                return makeFailure(StatusCode::eInternalError, "Failed to create a stage");
            }
            m_impl->stageId = stageId;
            return {};
        });
}

Result<void> UsdContext::create(const interfaces::StageSource& source)
{
    if (m_impl->stageId != -1)
    {
        return makeFailure(StatusCode::ePreconditionFailed, "Stage is already created");
    }
    return callBackend(
        [&]() -> Result<void>
        {
            if (const auto* path = std::get_if<std::string>(&source))
            {
                if (path->empty())
                {
                    return makeFailure(StatusCode::eInvalidArgument, "USD source path must not be empty");
                }
                const int64_t stageId = m_impl->operations.openStage(*path);
                if (stageId == -1)
                {
                    return makeFailure(StatusCode::eNotFound, "Cannot open USD source: '" + *path + "'");
                }
                if (auto checked = m_impl->checkOpenedStage(stageId, "Stage '" + *path + "'"); !checked)
                {
                    return checked;
                }
                m_impl->sourcePath = *path;
                m_impl->stageId = stageId;
                return {};
            }
            const auto& usd = std::get<interfaces::SerializedUsd>(source);
            if (usd.assetBaseUri)
            {
                return makeFailure(StatusCode::eNotSupported, "USD asset base URI is not supported");
            }
            const int64_t stageId = m_impl->operations.importStageFromString(usd.contents);
            if (stageId == -1)
            {
                return makeFailure(StatusCode::eInvalidArgument, "Cannot parse serialized USD");
            }
            if (auto checked = m_impl->checkOpenedStage(stageId, "The stage"); !checked)
            {
                return checked;
            }
            m_impl->stageId = stageId;
            return {};
        });
}

Result<void> UsdContext::save() const
{
    SharedAccess accessLock(m_impl->accessMutex);
    auto created = m_impl->requireCreated();
    if (!created)
    {
        return created;
    }
    if (!m_impl->sourcePath)
    {
        return makeFailure(StatusCode::eNotSupported, "Stage was not created from a file");
    }
    return m_impl->save(interfaces::StageSink(*m_impl->sourcePath));
}

Result<void> UsdContext::save(const interfaces::StageSink& sink) const
{
    SharedAccess accessLock(m_impl->accessMutex);
    auto created = m_impl->requireCreated();
    if (!created)
    {
        return created;
    }
    return m_impl->save(sink);
}

Result<void> UsdContext::addReferenceToStage(std::string_view usdPath, const Query& paths, std::string_view typeName)
{
    auto created = m_impl->requireCreated();
    if (!created)
    {
        return created;
    }
    if (usdPath.empty())
    {
        return makeFailure(StatusCode::eInvalidArgument, "Reference USD path must not be empty");
    }
    return callBackend(
        [&]() -> Result<void>
        {
            const std::string reference(usdPath);
            const std::string type(typeName);
            for (const auto& path : m_impl->selectPaths(paths))
            {
                m_impl->operations.addReferenceToStage(m_impl->stageId, path, reference, type);
            }
            return {};
        });
}

Result<void> UsdContext::setParameter(std::string_view provider, std::string_view name, interfaces::Parameter value)
{
    auto created = m_impl->requireCreated();
    if (!created)
    {
        return created;
    }
    if (provider != "stage")
    {
        return makeFailure(StatusCode::eInvalidArgument, "Unknown parameter provider: '" + std::string(provider) + "'");
    }
    return callBackend(
        [&]() -> Result<void>
        {
            const auto& operations = m_impl->operations;
            const int64_t stageId = m_impl->stageId;
            if (name == "up-axis")
            {
                const auto* axis = std::get_if<std::string>(&value);
                if (!axis)
                {
                    return makeFailure(StatusCode::eInvalidArgument, "Parameter 'up-axis' requires a string value");
                }
                if (auto conforming = ovstage::checkStageParameter(name, value); !conforming)
                {
                    return conforming;
                }
                operations.setStageUpAxis(stageId, *axis);
                return {};
            }
            const auto number = toNumber(value);
            if (!number)
            {
                return makeFailure(
                    StatusCode::eInvalidArgument, "Parameter '" + std::string(name) + "' requires a numeric value");
            }
            if (auto conforming = ovstage::checkStageParameter(name, value); !conforming)
            {
                return conforming;
            }
            const auto single = static_cast<float>(*number);
            if (name == "meters-per-unit")
            {
                operations.setStageUnits(stageId, single, std::nullopt);
            }
            else if (name == "kilograms-per-unit")
            {
                operations.setStageUnits(stageId, std::nullopt, single);
            }
            else if (name == "start-time-code")
            {
                operations.setStageTimeCode(stageId, single, std::nullopt, std::nullopt);
            }
            else if (name == "end-time-code")
            {
                operations.setStageTimeCode(stageId, std::nullopt, single, std::nullopt);
            }
            else if (name == "time-codes-per-second")
            {
                operations.setStageTimeCode(stageId, std::nullopt, std::nullopt, single);
            }
            else
            {
                return makeFailure(StatusCode::eInvalidArgument, "Unknown stage parameter: '" + std::string(name) + "'");
            }
            return {};
        });
}

Result<interfaces::Parameter> UsdContext::getParameter(std::string_view provider, std::string_view name) const
{
    auto created = m_impl->requireCreated();
    if (!created)
    {
        return Unexpected(std::move(created.getError()));
    }
    return callBackend(
        [&]() -> Result<interfaces::Parameter>
        {
            const auto& operations = m_impl->operations;
            const int64_t stageId = m_impl->stageId;
            if (provider == "stage")
            {
                if (name == "up-axis")
                {
                    return interfaces::Parameter(operations.getStageUpAxis(stageId));
                }
                if (name == "meters-per-unit" || name == "kilograms-per-unit")
                {
                    const auto [metersPerUnit, kilogramsPerUnit] = operations.getStageUnits(stageId);
                    return makeNumber(name == "meters-per-unit" ? metersPerUnit : kilogramsPerUnit);
                }
                if (name == "start-time-code" || name == "end-time-code" || name == "time-codes-per-second")
                {
                    const auto [start, end, timeCodesPerSecond] = operations.getStageTimeCode(stageId);
                    if (name == "start-time-code")
                    {
                        return makeNumber(start);
                    }
                    return makeNumber(name == "end-time-code" ? end : timeCodesPerSecond);
                }
            }
            return makeFailure(StatusCode::eNotFound,
                               "Parameter not found: '" + std::string(provider) + "/" + std::string(name) + "'");
        });
}

Result<Values> UsdContext::read(const Query& paths,
                                std::string_view attribute,
                                std::optional<interfaces::Timestamp> time) const
{
    return _read(paths, attribute, time, nullptr);
}

Result<Values> UsdContext::readColumns(const interfaces::Query& paths,
                                       std::string_view attribute,
                                       const std::vector<int64_t>& columns,
                                       std::optional<interfaces::Timestamp> time) const
{
    if (!details::isArticulationProperty(attribute))
    {
        return interfaces::IData::readColumns(paths, attribute, columns, time);
    }
    return _read(paths, attribute, time, &columns);
}

Result<Values> UsdContext::_read(const Query& paths,
                                 std::string_view attribute,
                                 std::optional<interfaces::Timestamp> time,
                                 const std::vector<int64_t>* columns) const
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.context.usd");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "UsdContext.read");

    SharedAccess accessLock(m_impl->accessMutex);
    if (time)
    {
        return makeFailure(StatusCode::eNotSupported, "Reading at an explicit time is not supported");
    }
    auto created = m_impl->requireCreated();
    if (!created)
    {
        return Unexpected(std::move(created.getError()));
    }
    const int64_t stageId = m_impl->stageId;
    return callBackend(
        [&]() -> Result<Values>
        {
            const auto pathList = m_impl->selectPaths(paths, stageId);
            if (interfaces::details::isPackedWorldPose(attribute))
            {
                for (const auto& path : pathList)
                {
                    if (!m_impl->operations.isPrimValid(stageId, path))
                    {
                        return Unexpected(interfaces::details::makeAbsent(
                            path, interfaces::details::Absence::ePrim, "Prim not found: '" + path + "'"));
                    }
                }
                // Transform access reads the current matrix columns through this context, including run inputs.
                if (accessLock.ownsLock())
                {
                    accessLock.unlock();
                }
                return isaacsim::common::ovstage::details::readPackedWorldPoses(*this, pathList);
            }
            if (pathList.empty())
            {
                if (details::isArticulationProperty(attribute))
                {
                    return details::readArticulationAttribute(
                        m_impl->operations, stageId, pathList, attribute, nullptr, time, columns);
                }
                if (!interfaces::details::authoredMassField(attribute).empty())
                {
                    namespace array = isaacsim::common::array;
                    return Values(array::empty(array::Shape({ 0, 1 }), array::Dtype::Float32()));
                }
                return Values(Values::StringList{});
            }
            // Generated attributes are also readable on the pseudo-root. A missing prim fails the path-list read as
            // absent, which is INVALID_ARGUMENT, as a shorter result would shift its rows.
            const bool allowsRoot = attribute == "usd-path" || details::isGeneratedAttribute(attribute, m_impl->backend);
            for (const auto& path : pathList)
            {
                if (!(allowsRoot && path == "/") && !m_impl->operations.isPrimValid(stageId, path))
                {
                    return Unexpected(interfaces::details::makeAbsent(
                        path, interfaces::details::Absence::ePrim, "Prim not found: '" + path + "'"));
                }
            }
            if (const auto raw = interfaces::details::authoredMassField(attribute); !raw.empty())
            {
                namespace array = isaacsim::common::array;
                const auto count = static_cast<int64_t>(pathList.size());
                const auto project = [&](array::Array mass) -> Values {
                    return Values(attribute == "rigid-body:inv-masses" ? interfaces::details::inverseMass(mass) :
                                                                         std::move(mass));
                };
                if (m_impl->backend == Backend::eOvStage && ovstage::runInputId(stageId) != 0)
                {
                    auto& world = m_impl->buffers();
                    auto floor = world.getWriteFloor();
                    if (!floor)
                    {
                        return Unexpected(floor.getError());
                    }
                    const auto absent = [](const interfaces::Status& status)
                    { return interfaces::details::getAbsence(status) == interfaces::details::Absence::eAttribute; };
                    auto sample = world.read(Query(pathList), raw, floor.getValue());
                    if (sample)
                    {
                        auto values = std::get<array::Array>(sample.getValue().getStorage());
                        return project(
                            values.reshape(array::Shape({ count, int64_t{ 1 } })).toDtype(array::Dtype::Float32()));
                    }
                    if (!absent(sample.getError()))
                    {
                        return Unexpected(sample.getError());
                    }
                    // A body whose run publishes no mass reports the schema fallback of zero, as on an idle stage.
                    auto mass = array::zeros(array::Shape({ count, int64_t{ 1 } }), array::Dtype::Float32());
                    for (size_t i = 0; i < pathList.size(); ++i)
                    {
                        auto row = world.read(Query(std::vector<std::string>{ pathList[i] }), raw, floor.getValue());
                        if (!row)
                        {
                            if (absent(row.getError()))
                            {
                                continue;
                            }
                            return Unexpected(row.getError());
                        }
                        const auto value = std::get<array::Array>(row.getValue().getStorage()).item<float>();
                        mass.set({ static_cast<int64_t>(i), int64_t{ 0 } }, value);
                    }
                    return project(std::move(mass));
                }
                auto mass = array::zeros(array::Shape({ count, int64_t{ 1 } }), array::Dtype::Float32());
                std::vector<std::string> authored;
                std::vector<int64_t> rows;
                // Reading does not author: a prim without the attribute reports the schema fallback of zero.
                for (size_t i = 0; i < pathList.size(); ++i)
                {
                    const auto& path = pathList[i];
                    if (m_impl->operations.hasPrimAttributeValue(stageId, path, std::string(raw)))
                    {
                        rows.push_back(static_cast<int64_t>(i));
                        authored.push_back(path);
                    }
                }
                if (!authored.empty())
                {
                    auto values = m_impl->operations.getPrimAttributeValues(stageId, authored, std::string(raw));
                    mass.set({ rows, 0 }, std::get<array::Array>(values).flatten().toDtype(array::Dtype::Float32()));
                }
                return project(std::move(mass));
            }
            if (attribute == "usd-path")
            {
                return Values(pathList);
            }
            if (details::isGeneratedAttribute(attribute, m_impl->backend))
            {
                if (columns)
                {
                    return details::readArticulationAttribute(
                        m_impl->operations, stageId, pathList, attribute, nullptr, time, columns);
                }
                return details::readGeneratedAttribute(m_impl->operations, stageId, pathList, attribute);
            }
            if (m_impl->backend == Backend::eOvStage && m_impl->buffers().hasArrayValues(pathList, attribute))
            {
                auto& world = m_impl->buffers();
                auto floor = world.getWriteFloor();
                if (!floor)
                {
                    return Unexpected(floor.getError());
                }
                return world.read(Query(pathList), attribute, floor.getValue());
            }
            const std::string name(attribute);
            // A prim without the attribute fails the read as absent, naming the first such prim.
            const auto absentAttribute = [&]
            {
                const auto lacking =
                    std::find_if(pathList.begin(), pathList.end(),
                                 [&](const std::string& path)
                                 { return !m_impl->operations.hasPrimAttributeValue(stageId, path, name); });
                const auto& path = lacking != pathList.end() ? *lacking : pathList.front();
                return Unexpected(
                    interfaces::details::makeAbsent(path, interfaces::details::Absence::eAttribute,
                                                    "Attribute not found: '" + name + "' at '" + path + "'"));
            };
            std::optional<Values> values;
            try
            {
                values.emplace(std::visit([](auto&& values) { return Values(std::move(values)); },
                                          m_impl->operations.getPrimAttributeValues(stageId, pathList, name)));
            }
            catch (const exceptions::AttributeNameError&)
            {
                return absentAttribute();
            }
            // OVStage returns no values, instead of throwing, for an attribute it cannot read.
            if (values->getBatchSize() != pathList.size())
            {
                return absentAttribute();
            }
            auto named = nameStoredText(*values, pathList, name, m_impl->operations, stageId);
            if (!named)
            {
                return Unexpected(std::move(named.getError()));
            }
            return std::move(*values);
        });
}

namespace
{
/** @brief The innermost RunInputRelease of the calling thread, or null. */
thread_local details::RunInputRelease* g_runInputRelease = nullptr;

/** @brief Releases what the calling thread's caller holds, just before a write is handed to a running simulation. */
void releaseForRunInput()
{
    if (g_runInputRelease)
    {
        g_runInputRelease->release();
    }
}
} // namespace

details::RunInputRelease::RunInputRelease(std::function<void()> release)
    : m_release(std::move(release)), m_enclosing(g_runInputRelease)
{
    g_runInputRelease = this;
}

details::RunInputRelease::~RunInputRelease()
{
    g_runInputRelease = m_enclosing;
}

Result<void> UsdContext::write(const Query& paths,
                               std::string_view attribute,
                               Values values,
                               std::optional<interfaces::Timestamp> time)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.context.usd");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "UsdContext.write");

    // Refused on both backends: OpenUSD authoring has no check of its own.
    if (interfaces::details::progression::isReservedInputName(attribute))
    {
        return makeFailure(
            StatusCode::eInvalidArgument, interfaces::details::progression::reservedInputMessage(attribute));
    }
    SharedAccess accessLock(m_impl->accessMutex);
    if (time)
    {
        return makeFailure(StatusCode::eNotSupported, "Writing at an explicit time is not supported");
    }
    auto created = m_impl->requireCreated();
    if (!created)
    {
        return created;
    }
    return callBackend(
        [&]() -> Result<void>
        {
            auto selected = QueryAccess::requirePathList(paths);
            if (!selected)
            {
                return Unexpected(selected.getError());
            }
            const auto& pathList = selected.getValue();
            if (pathList.empty())
            {
                return values.getBatchSize() == 0 ?
                           Result<void>() :
                           makeFailure(StatusCode::eInvalidArgument, "Values were given without paths");
            }
            std::unordered_set<std::string_view> written;
            for (const auto& path : pathList)
            {
                if (!written.insert(path).second)
                {
                    return makeFailure(StatusCode::eWriteConflict, "Prim written more than once: '" + path + "'");
                }
            }
            // A write either creates a missing prim or refuses it as unsupported; this one does not create prims.
            auto prims = m_impl->requirePrims(pathList, StatusCode::eNotSupported);
            if (!prims)
            {
                return prims;
            }
            // A simulation running over an OVStage stage takes attribute values as input to its run, readable after
            // its next step; the stage itself refuses authoring while the run lasts.
            const bool ovStage = m_impl->backend == Backend::eOvStage;
            const int64_t stageId = m_impl->stageId;
            // OpenUSD authoring can synchronously notify a listener that closes or reattaches this context.
            if (!ovStage && (!interfaces::details::authoredMassField(attribute).empty() ||
                             details::isArticulationAttribute(attribute)))
            {
                accessLock.unlock();
            }
            if (const auto raw = interfaces::details::authoredMassField(attribute); !raw.empty())
            {
                if (attribute == "rigid-body:inv-masses")
                {
                    return makeFailure(StatusCode::eInvalidArgument, "Inverse mass is read-only");
                }
                const auto* numeric = std::get_if<isaacsim::common::array::Array>(&values.getStorage());
                if (!numeric)
                {
                    return makeFailure(
                        StatusCode::eInvalidArgument, "Rigid-body mass and density require numeric values");
                }
                values = Values(details::broadcastRows(*numeric, 1, pathList.size())
                                    .toDtype(isaacsim::common::array::Dtype::Float32()));
                values.setTypeName("float");
                attribute = raw;
                if (!ovStage || ovstage::runInputId(stageId) == 0)
                {
                    for (const auto& path : pathList)
                    {
                        ensureMassApi(m_impl->operations, stageId, path);
                    }
                }
            }
            if (interfaces::details::isPackedWorldPose(attribute))
            {
                const auto* numeric = std::get_if<isaacsim::common::array::Array>(&values.getStorage());
                if (!numeric)
                {
                    return makeFailure(StatusCode::eInvalidArgument, "World poses require numeric values");
                }
                accessLock.unlock();
                if (!ovStage)
                {
                    // The matrix write can notify a listener that closes this context. Keep the nested operations
                    // on the original stage and give them their own lifecycle lock.
                    UsdContext target(Backend::eOpenUsd);
                    if (auto attached = target.attach(stageId); !attached)
                    {
                        return attached;
                    }
                    return isaacsim::common::ovstage::details::writePackedWorldPoses(target, pathList, *numeric);
                }
                return isaacsim::common::ovstage::details::writePackedWorldPoses(*this, pathList, *numeric);
            }
            if (details::isGeneratedAttribute(attribute, m_impl->backend))
            {
                if (ovStage && details::isArticulationAttribute(attribute) && ovstage::runInputId(stageId) != 0)
                {
                    std::vector<interfaces::AttributeWrite> queued;
                    details::writeArticulationAttribute(
                        m_impl->operations, stageId, pathList, attribute, values, &queued);
                    if (queued.empty())
                    {
                        return {};
                    }
                    // The run may wait for a publication; see the multi-array write below.
                    accessLock.unlock();
                    const auto run = ovstage::findRunInput(stageId);
                    if (!run)
                    {
                        return makeFailure(StatusCode::ePreconditionFailed, "The simulation ended during the write");
                    }
                    releaseForRunInput();
                    // An edit of several attributes, such as both limits of a joint, is one input, all or none.
                    if (queued.size() != 1)
                    {
                        return run->writeInputBatch(queued, std::nullopt);
                    }
                    const auto& edit = queued.front();
                    return run->writeInput(edit.paths, edit.attribute, edit.values, std::nullopt);
                }
                if (ovStage && attribute.substr(0, 6) == "xform:" && ovstage::runInputId(stageId) != 0)
                {
                    return makeFailure(
                        StatusCode::eNotSupported,
                        "Cannot write '" + std::string(attribute) +
                            "', which requires direct stage authoring while a simulation runs over the stage" +
                            (attribute.rfind("xform:local:", 0) == 0 ? "; write the local matrix 'omni:xform' instead" :
                                                                       ""));
                }
                details::writeGeneratedAttribute(m_impl->operations, stageId, pathList, attribute, values);
                return {};
            }
            if (std::holds_alternative<Values::ArrayList>(values.getStorage()))
            {
                if (m_impl->backend != Backend::eOvStage)
                {
                    bool declared = false;
                    try
                    {
                        declared = !m_impl->operations
                                        .getPrimAttributeTypeName(stageId, pathList.front(), std::string(attribute))
                                        .empty();
                    }
                    catch (const exceptions::AttributeNameError&)
                    {
                        // An undeclared attribute cannot hold multi-array values on this backend.
                    }
                    if (declared)
                    {
                        return makeFailure(StatusCode::eInvalidArgument,
                                           "Multi-array values do not match the declared attribute type");
                    }
                    return makeFailure(StatusCode::eNotSupported, "Multi-array attributes require OVStage");
                }
                if (const auto run = ovstage::findRunInput(stageId))
                {
                    // The run may wait for a publication, releasing the interpreter lock meanwhile, so this context's
                    // lock is released first: a thread that takes it exclusively while holding the interpreter lock
                    // would otherwise keep the publication, which may need that lock, from ending. A caller's lock
                    // is released for the same reason (details::RunInputRelease).
                    accessLock.unlock();
                    releaseForRunInput();
                    return run->writeInput(paths, attribute, values, std::nullopt);
                }
                std::lock_guard writeLock(m_impl->arrayWriteMutex);
                auto& world = m_impl->buffers();
                // Only this WorldState writes inside the publication.
                return world.publishExclusive([&](uint64_t ordinal)
                                              { return world.write(paths, attribute, values, ordinal); },
                                              ovstage::SealedWrites::eWorldStateOnly);
            }
            if (ovStage && m_impl->buffers().hasArrayValues(pathList, attribute))
            {
                return makeFailure(
                    StatusCode::eInvalidArgument, "Cannot overwrite a multi-array attribute with a scalar array");
            }
            // Broadcast a single string to every path. String-array values, like numeric arrays, are not broadcast.
            if (const auto* single = std::get_if<std::string>(&values.getStorage()))
            {
                Values broadcast(Values::StringList(pathList.size(), *single));
                broadcast.setTypeName(values.getTypeName());
                values = std::move(broadcast);
            }
            else if (auto* strings = std::get_if<Values::StringList>(&values.getStorage());
                     strings && strings->size() == 1)
            {
                *strings = Values::StringList(pathList.size(), strings->front());
            }
            // Route before reading the attribute natively: a native read overlapping the run's publication of the
            // same attribute fails that publication. Numbers go to the run with as many rows as paths; World State
            // lays them out by the attribute's layout, which a LocalContext checks before it writes here.
            if (ovStage)
            {
                if (values.getBatchSize() == pathList.size())
                {
                    if (const auto run = ovstage::findRunInput(stageId))
                    {
                        // Released before the run may wait, as for the multi-array write above.
                        accessLock.unlock();
                        releaseForRunInput();
                        return run->writeInput(paths, attribute, values, std::nullopt);
                    }
                }
                else if (ovstage::runInputId(stageId) != 0)
                {
                    const bool numeric = std::holds_alternative<isaacsim::common::array::Array>(values.getStorage());
                    return makeFailure(StatusCode::eInvalidArgument,
                                       "Expected " + std::to_string(pathList.size()) + " values, got " +
                                           std::to_string(values.getBatchSize()) +
                                           (numeric ? "; numeric values are not broadcast while a simulation runs "
                                                      "over the stage" :
                                                      ""));
                }
            }
            const std::string name(attribute);
            // On OVStage, a typed write gives the prims that lack the attribute one of the declared type, which the
            // values alone do not identify: a local transform matrix, for one, is 16 numbers per prim.
            if (const auto& declared = values.getTypeName(); declared && m_impl->backend == Backend::eOvStage)
            {
                constexpr std::string_view arraySuffix = "_array";
                const bool isArray =
                    declared->size() > arraySuffix.size() &&
                    declared->compare(declared->size() - arraySuffix.size(), arraySuffix.size(), arraySuffix) == 0;
                const std::string typeName =
                    isArray ? declared->substr(0, declared->size() - arraySuffix.size()) + "[]" : *declared;
                for (const auto& path : pathList)
                {
                    if (!m_impl->operations.hasPrimAttributeValue(stageId, path, name) &&
                        !m_impl->operations.createPrimAttribute(stageId, path, name, typeName))
                    {
                        return makeFailure(
                            StatusCode::eInternalError, "Failed to create attribute '" + name + "' on '" + path + "'");
                    }
                }
            }
            if (auto* numeric = std::get_if<isaacsim::common::array::Array>(&values.getStorage()))
            {
                // Broadcast a single value, or flat values, to one row per path of the stored type.
                const std::string typeName =
                    m_impl->operations.getStoredPrimAttributeTypeName(stageId, pathList.front(), name);
                if (auto rows = details::broadcastToPaths(*numeric, typeName, pathList.size()))
                {
                    *numeric = std::move(*rows);
                }
            }
            if (values.getBatchSize() != pathList.size())
            {
                return makeFailure(StatusCode::eInvalidArgument, "Expected " + std::to_string(pathList.size()) +
                                                                     " values, got " +
                                                                     std::to_string(values.getBatchSize()));
            }
            const auto succeeded =
                m_impl->operations.setPrimAttributeValues(stageId, pathList, name, toAttributeValues(std::move(values)));
            const auto failed = std::find(succeeded.begin(), succeeded.end(), false);
            if (failed != succeeded.end())
            {
                const auto& path = pathList[static_cast<size_t>(failed - succeeded.begin())];
                return makeFailure(StatusCode::eInternalError,
                                   "Failed to write attribute '" + std::string(attribute) + "' on '" + path + "'");
            }
            return {};
        });
}

Result<std::vector<interfaces::VariantSets>> UsdContext::getVariantSets(const Query& paths) const
{
    auto created = m_impl->requireCreated();
    if (!created)
    {
        return Unexpected(std::move(created.getError()));
    }
    return callBackend(
        [&]() -> Result<std::vector<interfaces::VariantSets>>
        {
            std::vector<interfaces::VariantSets> variantSets;
            for (const auto& path : m_impl->selectPaths(paths))
            {
                variantSets.push_back(m_impl->operations.getVariants(m_impl->stageId, path, false));
            }
            return variantSets;
        });
}

Result<std::vector<interfaces::VariantSelection>> UsdContext::getVariantSelection(const Query& paths) const
{
    auto created = m_impl->requireCreated();
    if (!created)
    {
        return Unexpected(std::move(created.getError()));
    }
    return callBackend(
        [&]() -> Result<std::vector<interfaces::VariantSelection>>
        {
            std::vector<interfaces::VariantSelection> selections;
            for (const auto& path : m_impl->selectPaths(paths))
            {
                interfaces::VariantSelection selection;
                for (auto& [setName, choices] : m_impl->operations.getVariants(m_impl->stageId, path, true))
                {
                    selection.emplace(setName, choices.empty() ? std::string() : std::move(choices.front()));
                }
                selections.push_back(std::move(selection));
            }
            return selections;
        });
}

Result<void> UsdContext::setVariantSelection(const Query& paths, const interfaces::VariantSelection& variants)
{
    auto created = m_impl->requireCreated();
    if (!created)
    {
        return created;
    }
    return callBackend(
        [&]() -> Result<void>
        {
            VariantMap selection;
            for (const auto& [setName, choice] : variants)
            {
                selection.emplace(setName, std::vector<std::string>{ choice });
            }
            for (const auto& path : m_impl->selectPaths(paths))
            {
                m_impl->operations.setVariants(m_impl->stageId, path, selection);
            }
            return {};
        });
}

Result<std::vector<bool>> UsdContext::applyApi(const Query& paths,
                                               std::string_view schemaType,
                                               std::optional<std::string_view> instanceName)
{
    return m_impl->editApi(paths, schemaType, instanceName, true);
}

Result<std::vector<bool>> UsdContext::removeApi(const Query& paths,
                                                std::string_view schemaType,
                                                std::optional<std::string_view> instanceName)
{
    return m_impl->editApi(paths, schemaType, instanceName, false);
}

Result<std::vector<bool>> UsdContext::isA(const Query& paths, std::string_view schemaType) const
{
    const std::string schema(schemaType);
    return m_impl->queryPrims(
        paths, [&](const std::string& path) { return m_impl->operations.isA(m_impl->stageId, path, schema); });
}

Result<std::vector<bool>> UsdContext::hasApi(const Query& paths,
                                             std::string_view schemaType,
                                             std::optional<std::string_view> instanceName) const
{
    const std::string schema(schemaType);
    const auto instance = toOptionalString(instanceName);
    return m_impl->queryPrims(paths, [&](const std::string& path)
                              { return m_impl->operations.hasApi(m_impl->stageId, path, schema, instance); });
}

Result<std::vector<interfaces::SchemaAttribute>> UsdContext::getSchemaAttributes(
    const std::string& typeName, const std::vector<std::string>& appliedSchemas) const
{
    return callBackend([&]() -> Result<std::vector<interfaces::SchemaAttribute>>
                       { return m_impl->operations.getSchemaAttributes(typeName, appliedSchemas); });
}

Result<bool> UsdContext::canApplyApiSchema(const std::string& typeName, const std::string& apiSchema) const
{
    return callBackend([&]() -> Result<bool> { return m_impl->operations.canApplyApiSchema(typeName, apiSchema); });
}

Result<void> UsdContext::definePrim(const Query& paths, std::string_view typeName)
{
    auto created = m_impl->requireCreated();
    if (!created)
    {
        return created;
    }
    return callBackend(
        [&]() -> Result<void>
        {
            const std::string type(typeName);
            for (const auto& path : m_impl->selectPaths(paths))
            {
                if (m_impl->operations.isPrimValid(m_impl->stageId, path) &&
                    m_impl->operations.getTypeName(m_impl->stageId, path) != type)
                {
                    return makeFailure(
                        StatusCode::eAlreadyExists, "Prim already exists with a different type: '" + path + "'");
                }
                m_impl->operations.definePrim(m_impl->stageId, path, type);
            }
            return {};
        });
}

Result<void> UsdContext::removePrim(const Query& paths)
{
    // Removal reaches the buffer world, which close() resets.
    SharedAccess accessLock(m_impl->accessMutex);
    auto created = m_impl->requireCreated();
    if (!created)
    {
        return created;
    }
    return callBackend(
        [&]() -> Result<void>
        {
            for (const auto& path : m_impl->selectPaths(paths))
            {
                // OVStage removes only the prim itself; remove its descendants first, deepest first.
                std::vector<std::string> subtree{ path };
                if (m_impl->backend == Backend::eOvStage)
                {
                    for (std::size_t index = 0; index < subtree.size(); ++index)
                    {
                        const auto children = m_impl->operations.getChildren(m_impl->stageId, subtree[index]);
                        subtree.insert(subtree.end(), children.begin(), children.end());
                    }
                }
                for (auto prim = subtree.rbegin(); prim != subtree.rend(); ++prim)
                {
                    if (!m_impl->operations.removePrim(m_impl->stageId, *prim))
                    {
                        return makeFailure(StatusCode::eInternalError, "Failed to remove prim '" + *prim + "'");
                    }
                }
                // A prim recreated at the same path must not inherit the removed prim's multi-array values.
                if (m_impl->backend == Backend::eOvStage)
                {
                    m_impl->buffers().discardArrays(subtree, {});
                }
            }
            return {};
        });
}

Result<void> UsdContext::movePrim(std::string_view from, std::string_view to)
{
    auto created = m_impl->requireCreated();
    if (!created)
    {
        return created;
    }
    return callBackend(
        [&]() -> Result<void>
        {
            const std::string source(from);
            const std::string destination(to);
            auto sources = m_impl->requirePrims({ source }, StatusCode::eNotFound);
            if (!sources)
            {
                return sources;
            }
            // The backend moves into an existing destination prim; the interface moves to the exact path.
            if (m_impl->operations.isPrimValid(m_impl->stageId, destination))
            {
                return makeFailure(StatusCode::eAlreadyExists, "Prim already exists: '" + destination + "'");
            }
            // The destination is known not to exist, so the backend moves to exactly that path.
            if (!std::get<0>(m_impl->operations.movePrim(m_impl->stageId, source, destination)))
            {
                return makeFailure(
                    StatusCode::eInternalError, "Failed to move prim '" + source + "' to '" + destination + "'");
            }
            return {};
        });
}

Result<void> UsdContext::createPrimAttribute(const Query& paths, std::string_view attribute, std::string_view typeName)
{
    auto created = m_impl->requireCreated();
    if (!created)
    {
        return created;
    }
    return callBackend(
        [&]() -> Result<void>
        {
            const std::string name(attribute);
            const std::string type(typeName);
            for (const auto& path : m_impl->selectPaths(paths))
            {
                if (!m_impl->operations.createPrimAttribute(m_impl->stageId, path, name, type))
                {
                    return makeFailure(
                        StatusCode::eInternalError, "Failed to create attribute '" + name + "' on '" + path + "'");
                }
            }
            return {};
        });
}

Result<void> UsdContext::removePrimAttribute(const Query& paths, std::string_view attribute)
{
    // Removal reaches the buffer world, which close() resets.
    SharedAccess accessLock(m_impl->accessMutex);
    auto created = m_impl->requireCreated();
    if (!created)
    {
        return created;
    }
    return callBackend(
        [&]() -> Result<void>
        {
            const std::string name(attribute);
            for (const auto& path : m_impl->selectPaths(paths))
            {
                if (!m_impl->operations.removePrimAttribute(m_impl->stageId, path, name))
                {
                    return makeFailure(
                        StatusCode::eInternalError, "Failed to remove attribute '" + name + "' from '" + path + "'");
                }
                if (m_impl->backend == Backend::eOvStage)
                {
                    m_impl->buffers().discardArrays({ path }, name);
                }
            }
            return {};
        });
}

Result<std::vector<interfaces::AttributeConnections>> UsdContext::getPrimAttributeConnections(const Query& paths,
                                                                                              std::string_view attribute) const
{
    auto created = m_impl->requireCreated();
    if (!created)
    {
        return Unexpected(std::move(created.getError()));
    }
    return callBackend(
        [&]() -> Result<std::vector<interfaces::AttributeConnections>>
        {
            const std::string name(attribute);
            std::vector<interfaces::AttributeConnections> connections;
            for (const auto& path : m_impl->selectPaths(paths))
            {
                connections.push_back(m_impl->operations.getPrimAttributeConnections(m_impl->stageId, path, name));
            }
            return connections;
        });
}

Result<void> UsdContext::setPrimAttributeConnections(const Query& paths,
                                                     std::string_view attribute,
                                                     const std::vector<interfaces::AttributeConnections>& sources)
{
    auto created = m_impl->requireCreated();
    if (!created)
    {
        return created;
    }
    return callBackend(
        [&]() -> Result<void>
        {
            const std::string name(attribute);
            const auto pathList = m_impl->selectPaths(paths);
            if (sources.size() != pathList.size())
            {
                return makeFailure(StatusCode::eInvalidArgument, "Expected " + std::to_string(pathList.size()) +
                                                                     " connection source lists, got " +
                                                                     std::to_string(sources.size()));
            }
            for (size_t i = 0; i < pathList.size(); ++i)
            {
                if (!m_impl->operations.setPrimAttributeConnections(m_impl->stageId, pathList[i], name, sources[i]))
                {
                    return makeFailure(StatusCode::eInternalError,
                                       "Failed to connect attribute '" + name + "' on '" + pathList[i] + "'");
                }
            }
            return {};
        });
}

Result<std::vector<std::vector<std::string>>> UsdContext::getPrimRelationshipTargets(const Query& paths,
                                                                                     std::string_view relationship) const
{
    auto created = m_impl->requireCreated();
    if (!created)
    {
        return Unexpected(std::move(created.getError()));
    }
    return callBackend(
        [&]() -> Result<std::vector<std::vector<std::string>>>
        {
            const std::string name(relationship);
            std::vector<std::vector<std::string>> targets;
            for (const auto& path : m_impl->selectPaths(paths))
            {
                targets.push_back(m_impl->operations.getPrimRelationshipTargets(m_impl->stageId, path, name));
            }
            return targets;
        });
}

Result<void> UsdContext::setPrimRelationshipTargets(const Query& paths,
                                                    std::string_view relationship,
                                                    const std::vector<std::vector<std::string>>& targets)
{
    auto created = m_impl->requireCreated();
    if (!created)
    {
        return created;
    }
    return callBackend(
        [&]() -> Result<void>
        {
            const std::string name(relationship);
            const auto pathList = m_impl->selectPaths(paths);
            if (targets.size() != pathList.size())
            {
                return makeFailure(StatusCode::eInvalidArgument, "Expected " + std::to_string(pathList.size()) +
                                                                     " relationship target lists, got " +
                                                                     std::to_string(targets.size()));
            }
            for (size_t i = 0; i < pathList.size(); ++i)
            {
                if (!m_impl->operations.setPrimRelationshipTargets(m_impl->stageId, pathList[i], name, targets[i]))
                {
                    return makeFailure(StatusCode::eInternalError,
                                       "Failed to set relationship targets '" + name + "' on '" + pathList[i] + "'");
                }
            }
            return {};
        });
}

Result<Values> UsdContext::getPrimPropertyMetadata(const Query& paths, std::string_view property, std::string_view key) const
{
    auto created = m_impl->requireCreated();
    if (!created)
    {
        return Unexpected(std::move(created.getError()));
    }
    return callBackend(
        [&]() -> Result<Values>
        {
            const auto pathList = m_impl->selectPaths(paths);
            if (pathList.empty())
            {
                return Values(Values::StringList{});
            }
            return std::visit([](auto&& metadata) { return Values(std::move(metadata)); },
                              m_impl->operations.getPrimPropertyMetadata(
                                  m_impl->stageId, pathList, std::string(property), std::string(key)));
        });
}

Result<void> UsdContext::setPrimPropertyMetadata(const Query& paths,
                                                 std::string_view property,
                                                 std::string_view key,
                                                 const Values& values)
{
    auto created = m_impl->requireCreated();
    if (!created)
    {
        return created;
    }
    return callBackend(
        [&]() -> Result<void>
        {
            const std::string name(property);
            const std::string field(key);
            const auto pathList = m_impl->selectPaths(paths);
            if (pathList.empty())
            {
                return {};
            }
            Values rows = repeatSingleValue(values, pathList.size());
            if (rows.getBatchSize() != pathList.size())
            {
                return makeFailure(StatusCode::eInvalidArgument, "Expected " + std::to_string(pathList.size()) +
                                                                     " metadata values, got " +
                                                                     std::to_string(rows.getBatchSize()));
            }
            if (!m_impl->operations.setPrimPropertyMetadata(
                    m_impl->stageId, pathList, name, field, toAttributeValues(std::move(rows))))
            {
                return makeFailure(StatusCode::eInternalError,
                                   "Failed to set metadata '" + field + "' of '" + name + "' on the selected prims");
            }
            return {};
        });
}

std::optional<ovstage::CurrentTable> details::readStoredTable(const UsdContext& stage,
                                                              int64_t stageId,
                                                              const std::vector<std::string>& paths,
                                                              const std::vector<std::string>& attributes,
                                                              bool structure)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.context.usd");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "UsdContext.readStoredTable");
    const auto& impl = *stage.m_impl;
    SharedAccess accessLock(impl.accessMutex);
    // A concurrent close() or a phase change may have released the stage the caller found.
    if (impl.backend != Backend::eOvStage || stageId == -1 || impl.stageId != stageId)
    {
        return std::nullopt;
    }
    try
    {
        return impl.buffers().readCurrentColumns(paths, attributes, structure);
    }
    catch (...)
    {
        return std::nullopt;
    }
}

} // namespace usd
} // namespace context
} // namespace isaacsim
