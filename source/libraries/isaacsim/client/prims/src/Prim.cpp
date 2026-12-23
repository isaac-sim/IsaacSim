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

#include "details/Arguments.hpp"

#include <isaacsim/client/prims/Prim.hpp>
#include <isaacsim/client/stage/Stage.hpp>
#include <isaacsim/client/utils/Context.hpp>
#include <isaacsim/client/utils/Prim.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Index.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/IPrim.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/TypeNaming.hpp>
#include <isaacsim/common/string/String.hpp>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <numeric>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>
#include <type_traits>
#include <unordered_map>
#include <utility>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace client
{
namespace prims
{

namespace
{

using utils::take;
namespace string = isaacsim::common::string;

/** @brief Converts values read from a context to the values a prim returns; a single string becomes a list. */
OutputValueType toOutputValue(interfaces::Values&& values)
{
    return std::visit(
        [](auto&& storage) -> OutputValueType
        {
            using Type = std::decay_t<decltype(storage)>;
            if constexpr (std::is_same_v<Type, std::string>)
            {
                return std::vector<std::string>{ std::move(storage) };
            }
            else
            {
                return std::move(storage);
            }
        },
        std::move(values.getStorage()));
}

/** @brief Message of an invalid path resolution, listing the given paths and each non-empty group of culprits. */
std::string invalidPathsMessage(const std::string& reason,
                                const std::vector<std::string>& inputPaths,
                                const std::vector<std::string>& nonexistentPaths,
                                const std::vector<std::string>& invalidPaths)
{
    std::string message = reason + "\nGiven paths: ";
    if (!inputPaths.empty())
    {
        message += "'" + string::join(inputPaths, "', '") + "'";
    }
    message += "\n";
    if (!nonexistentPaths.empty())
    {
        message += "Non-existing paths: '" + string::join(nonexistentPaths, "', '") + "'\n";
    }
    if (!invalidPaths.empty())
    {
        message += "Invalid paths: '" + string::join(invalidPaths, "', '") + "'\n";
    }
    return message;
}

} // namespace

Prim::Prim(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths, bool resolvePaths)
    : m_context(std::move(context)), m_dataInterface(&utils::getDataInterface(m_context))
{
    m_paths = details::toStringList(paths);
    // Resolve paths
    if (resolvePaths)
    {
        auto [existingPaths, nonexistentPaths] = this->resolvePaths(m_context, m_paths);
        if (!nonexistentPaths.empty())
        {
            throw std::runtime_error("Specified paths must correspond to existing prims: '" +
                                     string::join(nonexistentPaths, "', '") +
                                     "'. Check that each path (or regular expression) is spelled correctly and that "
                                     "the prims exist in the given context, or create them with the 'define' "
                                     "method, if the class has one");
        }
        m_paths = std::move(existingPaths);
    }
    m_query = interfaces::PrimPaths(m_paths);
}

Prim::Prim(std::shared_ptr<interfaces::IContext> context,
           const interfaces::Paths& paths,
           bool resolvePaths,
           const std::optional<std::string>& typeName)
    : Prim(std::move(context), paths, resolvePaths)
{
    if (!typeName.has_value())
    {
        return;
    }
    const std::vector<bool> isType = this->isA(*typeName).flatten().get<std::vector<bool>>();
    for (std::size_t i = 0; i < m_paths.size(); ++i)
    {
        if (!isType[i])
        {
            throw std::runtime_error("The wrapped prim at path '" + m_paths[i] + "' is not a USD " + *typeName);
        }
    }
}

std::vector<std::string> Prim::_definePrims(const std::shared_ptr<interfaces::IContext>& context,
                                            const interfaces::Paths& paths,
                                            const std::string& typeName)
{
    auto [existingPaths, nonexistentPaths] = resolvePaths(context, paths);
    if (!existingPaths.empty())
    {
        throw std::runtime_error("Specified paths must not correspond to existing prims: '" +
                                 string::join(existingPaths, "', '") + "'");
    }
    take(utils::getPrimInterface(context).definePrim(nonexistentPaths, typeName));
    return nonexistentPaths;
}

interfaces::Query Prim::_resolveIndexedQuery(const std::optional<array::Array>& indices) const
{
    if (!indices)
    {
        return m_query;
    }
    auto selected = _resolveIndexValues(indices);
    std::lock_guard<std::mutex> lock(*m_queryMutex);
    auto found = m_indexQueries.find(selected);
    if (found != m_indexQueries.end())
    {
        return found->second;
    }
    std::vector<std::string> paths;
    paths.reserve(selected.size());
    for (auto index : selected)
    {
        paths.push_back(m_paths[index]);
    }
    return m_indexQueries.emplace(std::move(selected), interfaces::PrimPaths(std::move(paths))).first->second;
}

int64_t Prim::_resolveIndexedSize(const std::optional<array::Array>& indices) const
{
    return static_cast<int64_t>(indices ? indices->size() : m_paths.size());
}

std::vector<int64_t> Prim::_resolveIndexValues(const std::optional<array::Array>& indices) const
{
    if (!indices.has_value())
    {
        std::vector<int64_t> allIndices(static_cast<std::size_t>(m_paths.size()));
        std::iota(allIndices.begin(), allIndices.end(), int64_t{ 0 });
        return allIndices;
    }

    const auto count = static_cast<int64_t>(m_paths.size());
    std::vector<int64_t> indexValues = indices->flatten().get<std::vector<int64_t>>();
    for (int64_t& index : indexValues)
    {
        const int64_t original = index;
        if (index < 0)
        {
            index += count; // Python-style negative indexing
        }
        if (index < 0 || index >= count)
        {
            throw std::out_of_range("Prim index " + std::to_string(original) + " is out of range [0, " +
                                    std::to_string(count) + ")");
        }
    }
    return indexValues;
}

std::vector<std::string> Prim::_resolveIndexedPaths(const std::optional<array::Array>& indices) const
{
    if (!indices.has_value())
    {
        return m_paths;
    }

    const std::vector<int64_t> indexValues = _resolveIndexValues(indices);
    std::vector<std::string> resolvedPaths;
    resolvedPaths.reserve(indexValues.size());
    for (int64_t index : indexValues)
    {
        resolvedPaths.push_back(m_paths[index]);
    }
    return resolvedPaths;
}

InputValueType Prim::_toInputValue(const std::variant<std::string, std::vector<std::string>>& values)
{
    return std::visit([](const auto& value) -> InputValueType { return value; }, values);
}

std::vector<std::string> Prim::_resolveStringList(const std::variant<std::string, std::vector<std::string>>& values,
                                                  const std::optional<array::Array>& indices,
                                                  const std::string& argumentName) const
{
    const auto batchSize = static_cast<std::size_t>(_resolveIndexedSize(indices));
    if (batchSize == 0)
    {
        // An empty selection writes nothing, so its values are not checked against it.
        return {};
    }
    if (const auto* single = std::get_if<std::string>(&values))
    {
        return std::vector<std::string>(batchSize, *single);
    }
    const auto& list = std::get<std::vector<std::string>>(values);
    if (list.size() == 1)
    {
        return std::vector<std::string>(batchSize, list.front());
    }
    if (list.empty() || list.size() != batchSize)
    {
        throw std::invalid_argument("Expected a single string or a list of one string or one per selected prim (" +
                                    std::to_string(batchSize) + ") for '" + argumentName +
                                    "', got a list with length " + std::to_string(list.size()));
    }
    return list;
}

size_t Prim::size() const
{
    return m_paths.size();
}

const std::vector<std::string>& Prim::paths() const
{
    return m_paths;
}

std::shared_ptr<interfaces::IContext> Prim::getContext() const
{
    return m_context;
}

stage::Stage Prim::getStage() const
{
    return stage::Stage(m_context);
}

std::tuple<std::vector<std::string>, std::vector<std::string>> Prim::resolvePaths(
    const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths, bool raiseOnMixedPaths)
{
    utils::requireContext(context);
    const std::vector<std::string> inputPaths = details::toStringList(paths);

    std::vector<std::vector<std::string>> existingPathGroups;
    std::vector<std::string> nonexistentPaths;
    std::vector<std::string> invalidPaths;

    for (const auto& path : inputPaths)
    {
        auto result = utils::findMatchingPrimPaths(context, path, false);
        if (!result.empty())
        {
            existingPathGroups.push_back(std::move(result));
        }
        else if (utils::isValidPrimPath(path))
        {
            nonexistentPaths.push_back(path);
        }
        else
        {
            invalidPaths.push_back(path);
        }
    }

    if (raiseOnMixedPaths)
    {
        if (!existingPathGroups.empty() && !nonexistentPaths.empty())
        {
            throw std::runtime_error(
                invalidPathsMessage("Specified paths include both existing and non-existing prims.\n"
                                    "Ensure all the paths correspond to existing or non-existing prims only.",
                                    inputPaths, nonexistentPaths, {}));
        }
        // Every input must match existing prims, or every input must be a valid path to a non-existing prim, and an
        // empty list matches neither.
        if (!invalidPaths.empty() || inputPaths.empty())
        {
            throw std::runtime_error(
                invalidPathsMessage("Specified paths are invalid. Possible reasons:\n"
                                    " - A regex is used but the stage does not contain any prims matching the regex\n"
                                    " - A specified path is malformed or contains invalid characters",
                                    inputPaths, nonexistentPaths, invalidPaths));
        }
    }

    std::vector<std::string> existingPaths;
    for (const auto& group : existingPathGroups)
    {
        existingPaths.insert(existingPaths.end(), group.begin(), group.end());
    }

    return { existingPaths, nonexistentPaths };
}

std::vector<std::string> Prim::getName(const std::optional<array::Array>& indices) const
{
    std::vector<std::string> names = _resolveIndexedPaths(indices);
    for (auto& path : names)
    {
        path = path.substr(path.find_last_of('/') + 1);
    }
    return names;
}

std::vector<std::string> Prim::getTypeName(const std::optional<array::Array>& indices) const
{
    return utils::readStrings(m_context, _resolveIndexedQuery(indices), "usd-prim-type");
}

std::vector<std::string> Prim::getParent(const std::optional<array::Array>& indices) const
{
    return utils::readStrings(m_context, _resolveIndexedQuery(indices), "usd-parent");
}

std::vector<std::vector<std::string>> Prim::getChildren(const std::optional<array::Array>& indices) const
{
    return utils::readChildren(m_context, _resolveIndexedQuery(indices));
}

std::vector<std::unordered_map<std::string, std::vector<std::string>>> Prim::getVariantSets(
    const std::optional<array::Array>& indices) const
{
    return take(utils::getPrimInterface(m_context).getVariantSets(_resolveIndexedQuery(indices)));
}

std::vector<std::unordered_map<std::string, std::string>> Prim::getVariantSelection(
    const std::optional<array::Array>& indices) const
{
    return take(utils::getPrimInterface(m_context).getVariantSelection(_resolveIndexedQuery(indices)));
}

void Prim::setVariantSelection(const std::unordered_map<std::string, std::string>& variants,
                               const std::optional<array::Array>& indices) const
{
    take(utils::getPrimInterface(m_context).setVariantSelection(_resolveIndexedQuery(indices), variants));
}

array::Array Prim::isA(const std::string& schemaType, const std::optional<array::Array>& indices) const
{
    return array::Array(take(utils::getPrimInterface(m_context).isA(_resolveIndexedQuery(indices), schemaType)))
        .reshape({ -1, 1 });
}

array::Array Prim::hasApi(const std::string& schemaType,
                          const std::optional<std::string>& instanceName,
                          const std::optional<array::Array>& indices) const
{
    return array::Array(take(utils::getPrimInterface(m_context).hasApi(
                            _resolveIndexedQuery(indices), schemaType,
                            instanceName ? std::optional<std::string_view>(*instanceName) : std::nullopt)))
        .reshape({ -1, 1 });
}

array::Array Prim::applyApi(const std::string& schemaType,
                            const std::optional<std::string>& instanceName,
                            const std::optional<array::Array>& indices) const
{
    return array::Array(take(utils::getPrimInterface(m_context).applyApi(
                            _resolveIndexedQuery(indices), schemaType,
                            instanceName ? std::optional<std::string_view>(*instanceName) : std::nullopt)))
        .reshape({ -1, 1 });
}

array::Array Prim::removeApi(const std::string& schemaType,
                             const std::optional<std::string>& instanceName,
                             const std::optional<array::Array>& indices) const
{
    return array::Array(take(utils::getPrimInterface(m_context).removeApi(
                            _resolveIndexedQuery(indices), schemaType,
                            instanceName ? std::optional<std::string_view>(*instanceName) : std::nullopt)))
        .reshape({ -1, 1 });
}

std::vector<std::vector<std::string>> Prim::getAppliedSchemas(const std::optional<array::Array>& indices) const
{
    return utils::readStringLists(m_context, _resolveIndexedQuery(indices), "usd-schemas");
}

array::Array Prim::createAttribute(const std::string& attributeName,
                                   const std::string& typeName,
                                   const std::optional<array::Array>& indices) const
{
    const auto paths = _resolveIndexedQuery(indices);
    take(utils::getPrimInterface(m_context).createPrimAttribute(paths, attributeName, typeName));
    return array::Array(std::vector<bool>(_resolveIndexedSize(indices), true)).reshape({ -1, 1 });
}

array::Array Prim::removeAttribute(const std::string& attributeName, const std::optional<array::Array>& indices) const
{
    const auto paths = _resolveIndexedQuery(indices);
    take(utils::getPrimInterface(m_context).removePrimAttribute(paths, attributeName));
    return array::Array(std::vector<bool>(_resolveIndexedSize(indices), true)).reshape({ -1, 1 });
}

OutputValueType Prim::getAttributeValues(const std::string& attributeName, const std::optional<array::Array>& indices) const
{
    // An empty selection reads no value, so the first wrapped prim is read instead, for the dtype and the trailing
    // dimensions of the attribute's values, and none of its rows is kept. Without a readable prim, the context's
    // empty result is returned as is.
    const bool emptySelection = _resolveIndexedSize(indices) == 0;
    auto read = emptySelection && !m_paths.empty() ?
                    m_dataInterface->read(interfaces::Query(m_paths.front()), attributeName) :
                    m_dataInterface->read(_resolveIndexedQuery(indices), attributeName);
    if (emptySelection && !m_paths.empty() && !read)
    {
        read = m_dataInterface->read(_resolveIndexedQuery(indices), attributeName);
    }
    auto values = take(std::move(read));
    // A context may return one number per prim as a flat array; prims read scalars as one row per prim.
    if (auto* numeric = std::get_if<array::Array>(&values.getStorage()); numeric && numeric->ndim() == 1)
    {
        *numeric = numeric->reshape({ -1, 1 });
    }
    OutputValueType output = toOutputValue(std::move(values));
    if (emptySelection)
    {
        std::visit(
            [](auto& storage)
            {
                using Type = std::decay_t<decltype(storage)>;
                if constexpr (std::is_same_v<Type, array::Array>)
                {
                    storage = storage.at(array::slice(0, 0));
                }
                else if constexpr (std::is_same_v<Type, interfaces::Values::ArrayList>)
                {
                    for (array::Array& item : storage)
                    {
                        item = item.at(array::slice(0, 0));
                    }
                }
                else
                {
                    storage.clear();
                }
            },
            output);
    }
    return output;
}

void Prim::setAttributeValues(const std::string& attributeName,
                              const InputValueType& values,
                              const std::optional<array::Array>& indices) const
{
    // An empty selection writes nothing, whatever the values.
    if (_resolveIndexedSize(indices) == 0)
    {
        return;
    }
    // The context broadcasts values according to the attribute's declared type.
    interfaces::Values forwarded = std::visit([](const auto& value) { return interfaces::Values(value); }, values);
    const auto query = _resolveIndexedQuery(indices);
    auto written = m_dataInterface->write(query, attributeName, forwarded);
    // A context that cannot tell a token from a string, or a color from three floats, by the values alone, as a
    // simulation's world state, refuses them untyped. A write refused after it began storing changes is not retried.
    if (written || written.getError().code != interfaces::StatusCode::eInvalidArgument ||
        written.getError().details.count("mutation_started") != 0)
    {
        take(std::move(written));
        return;
    }
    // Retry naming the type the attribute is stored with, which its reads name, if the values have its element type
    // and can hold it in their shape; otherwise report the refusal. The retry converts no values to another element
    // type: only the context does, where it converts them itself. The type is read from the first selected prim.
    auto stored = m_dataInterface->read(interfaces::Query(_resolveIndexedPaths(indices).front()), attributeName);
    std::optional<interfaces::Values> typed;
    if (stored && stored.getValue().getTypeName() &&
        interfaces::details::keepsElementType(forwarded, *stored.getValue().getTypeName()))
    {
        typed = interfaces::details::nameValuesTypeKeepingShape(forwarded, *stored.getValue().getTypeName());
    }
    if (!typed)
    {
        take(std::move(written));
        return;
    }
    // A typed write refused as invalid too, before storing changes, reports the original refusal, which names what
    // the values lack.
    auto retried = m_dataInterface->write(query, attributeName, std::move(*typed));
    if (!retried && retried.getError().code == interfaces::StatusCode::eInvalidArgument &&
        retried.getError().details.count("mutation_started") == 0)
    {
        take(std::move(written));
        return;
    }
    take(std::move(retried));
}

std::vector<std::vector<std::string>> Prim::getRelationshipTargets(const std::string& relationshipName,
                                                                   const std::optional<array::Array>& indices) const
{
    return take(
        utils::getPrimInterface(m_context).getPrimRelationshipTargets(_resolveIndexedQuery(indices), relationshipName));
}

void Prim::setRelationshipTargets(const std::string& relationshipName,
                                  const std::vector<std::vector<std::string>>& targets,
                                  const std::optional<array::Array>& indices) const
{
    const auto count = static_cast<size_t>(_resolveIndexedSize(indices));
    if (count == 0)
    {
        return;
    }
    if (targets.size() != 1 && targets.size() != count)
    {
        throw std::invalid_argument("Expected one target list or one per selected prim (" + std::to_string(count) +
                                    ") for 'targets', got " + std::to_string(targets.size()));
    }
    const auto rows = targets.size() == 1 ? std::vector<std::vector<std::string>>(count, targets.front()) : targets;
    take(utils::getPrimInterface(m_context).setPrimRelationshipTargets(
        _resolveIndexedQuery(indices), relationshipName, rows));
}

OutputValueType Prim::getPropertyMetadata(const std::string& propertyName,
                                          const std::string& key,
                                          const std::optional<array::Array>& indices) const
{
    return toOutputValue(take(
        utils::getPrimInterface(m_context).getPrimPropertyMetadata(_resolveIndexedQuery(indices), propertyName, key)));
}

void Prim::setPropertyMetadata(const std::string& propertyName,
                               const std::string& key,
                               const InputValueType& values,
                               const std::optional<array::Array>& indices) const
{
    if (_resolveIndexedSize(indices) == 0)
    {
        return;
    }
    // The context applies a single value to every selected prim.
    interfaces::Values forwarded = std::visit([](const auto& value) { return interfaces::Values(value); }, values);
    take(utils::getPrimInterface(m_context).setPrimPropertyMetadata(
        _resolveIndexedQuery(indices), propertyName, key, forwarded));
}

void Prim::_setPropertyMetadataIfSupported(const std::string& propertyName,
                                           const std::string& key,
                                           const std::string& value,
                                           const std::optional<array::Array>& indices) const
{
    auto* primInterface = dynamic_cast<interfaces::IPrim*>(m_context.get());
    if (!primInterface || _resolveIndexedSize(indices) == 0)
    {
        return;
    }
    auto result = primInterface->setPrimPropertyMetadata(
        _resolveIndexedQuery(indices), propertyName, key, interfaces::Values(value));
    if (!result && result.getError().code == interfaces::StatusCode::eNotSupported)
    {
        return;
    }
    take(std::move(result));
}

} // namespace prims
} // namespace client
} // namespace isaacsim
