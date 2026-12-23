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
#include <isaacsim/common/profiling/Profiling.hpp>
#include <isaacsim/physics/manager/EntityView.hpp>
#include <isaacsim/physics/manager/PhysicsManager.hpp>
#include <isaacsim/physics/registration/Metadata.hpp>
#include <isaacsim/physics/registration/TensorSpecification.hpp>
#include <isaacsim/physics/registration/TensorTypes.hpp>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace physics
{
namespace manager
{

using registration::ImplementationKind;
using registration::Metadata;
using registration::TensorSpecification;

namespace
{

/**
 * @brief Raises the engine generation before and after an engine write, also when it throws, so a value published
 * from the engine meanwhile is never taken for its state.
 */
class EngineChange
{
public:
    EngineChange() noexcept
    {
        details::bumpEngineGeneration();
    }

    ~EngineChange()
    {
        details::bumpEngineGeneration();
    }

    EngineChange(const EngineChange&) = delete;
    EngineChange& operator=(const EngineChange&) = delete;
};

} // namespace

struct EntityView::Implementation
{
    struct GetEntry
    {
        GetImplementationFunction callback;
        TensorSpecification specification;
    };
    struct SetEntry
    {
        SetImplementationFunction callback;
        TensorSpecification specification;
    };
    struct GetMultiEntry
    {
        GetMultiImplementationFunction callback;
        TensorSpecification specification;
        std::vector<TensorSpecification> outputSpecifications;
    };
    struct SetMultiEntry
    {
        SetMultiImplementationFunction callback;
        TensorSpecification specification;
    };

    std::unordered_map<std::string, GetEntry> getImplementations;
    std::unordered_map<std::string, SetEntry> setImplementations;
    std::unordered_map<std::string, GetMultiEntry> getMultiImplementations;
    std::unordered_map<std::string, SetMultiEntry> setMultiImplementations;
    std::unordered_map<std::string, MetadataImplementationFunction> metadataImplementations;
    std::optional<std::vector<std::string>> resolvedPrimPaths;
};

EntityView::EntityView() : m_implementation(std::make_unique<Implementation>())
{
}

EntityView::EntityView(std::vector<std::string> primPathPatterns)
    : m_primPathPatterns(std::move(primPathPatterns)), m_implementation(std::make_unique<Implementation>())
{
}

EntityView::~EntityView() = default;

EntityView::EntityView(std::vector<std::string> primPathPatterns, std::vector<std::string> resolvedPrimPaths)
    : EntityView(std::move(primPathPatterns))
{
    m_implementation->resolvedPrimPaths = std::move(resolvedPrimPaths);
}

std::vector<std::string> EntityView::getResolvedPrimPaths() const
{
    if (m_implementation && m_implementation->resolvedPrimPaths)
    {
        return *m_implementation->resolvedPrimPaths;
    }
    return m_primPathPatterns;
}

namespace
{

/**
 * @brief Stores an operation entry, rejecting a name already registered with the other buffer cardinality.
 *
 * @return `true` for a new registration; `false` when an existing entry was replaced.
 * @throws std::invalid_argument If `operationName` is registered in `conflicting`.
 */
template <typename Entry, typename ConflictingEntry>
bool storeImplementation(std::unordered_map<std::string, Entry>& entries,
                         const std::unordered_map<std::string, ConflictingEntry>& conflicting,
                         const std::string& operationName,
                         const char* kindLabel,
                         const char* conflictingCardinality,
                         Entry entry)
{
    if (conflicting.count(operationName) != 0)
    {
        throw std::invalid_argument(std::string("EntityView::registerImplementation: ") + kindLabel + " implementation '" +
                                    operationName + "' is already registered as " + conflictingCardinality);
    }
    return entries.insert_or_assign(operationName, std::move(entry)).second;
}

} // namespace

bool EntityView::registerImplementation(const std::string& operationName,
                                        GetImplementationFunction callback,
                                        TensorSpecification specification)
{
    return storeImplementation(m_implementation->getImplementations, m_implementation->getMultiImplementations,
                               operationName, "GET", "multi-buffer",
                               Implementation::GetEntry{ std::move(callback), std::move(specification) });
}

bool EntityView::registerImplementation(const std::string& operationName,
                                        SetImplementationFunction callback,
                                        TensorSpecification specification)
{
    return storeImplementation(m_implementation->setImplementations, m_implementation->setMultiImplementations,
                               operationName, "SET", "multi-buffer",
                               Implementation::SetEntry{ std::move(callback), std::move(specification) });
}

bool EntityView::registerImplementation(const std::string& operationName,
                                        GetMultiImplementationFunction callback,
                                        TensorSpecification specification)
{
    return storeImplementation(m_implementation->getMultiImplementations, m_implementation->getImplementations,
                               operationName, "GET", "single-buffer",
                               Implementation::GetMultiEntry{ std::move(callback), std::move(specification), {} });
}

bool EntityView::registerImplementation(const std::string& operationName,
                                        GetMultiImplementationFunction callback,
                                        std::vector<TensorSpecification> outputSpecifications)
{
    // The aggregate specification drives the supports and indexed-read gates in getDataMulti. The per-output
    // specifications drive framework-side device allocation.
    TensorSpecification aggregateSpecification;
    aggregateSpecification.supports = !outputSpecifications.empty() && outputSpecifications.front().supports;
    if (!outputSpecifications.empty())
    {
        aggregateSpecification.dtype = outputSpecifications.front().dtype;
        aggregateSpecification.shapeHint = outputSpecifications.front().shapeHint;
        aggregateSpecification.supportsIndexedRead = outputSpecifications.front().supportsIndexedRead;
        aggregateSpecification.requiresHostData = outputSpecifications.front().requiresHostData;
    }
    return storeImplementation(
        m_implementation->getMultiImplementations, m_implementation->getImplementations, operationName, "GET",
        "single-buffer",
        Implementation::GetMultiEntry{ std::move(callback), aggregateSpecification, std::move(outputSpecifications) });
}

bool EntityView::registerImplementation(const std::string& operationName,
                                        SetMultiImplementationFunction callback,
                                        TensorSpecification specification)
{
    return storeImplementation(m_implementation->setMultiImplementations, m_implementation->setImplementations,
                               operationName, "SET", "single-buffer",
                               Implementation::SetMultiEntry{ std::move(callback), std::move(specification) });
}

bool EntityView::registerMetadata(const std::string& operationName, MetadataImplementationFunction callback)
{
    return m_implementation->metadataImplementations.insert_or_assign(operationName, std::move(callback)).second;
}

std::vector<std::string> EntityView::listImplementations(ImplementationKind kind) const
{
    std::vector<std::string> implementationNames;
    if (kind == ImplementationKind::eGet)
    {
        implementationNames.reserve(m_implementation->getImplementations.size() +
                                    m_implementation->getMultiImplementations.size());
        for (const auto& entry : m_implementation->getImplementations)
        {
            implementationNames.push_back(entry.first);
        }
        for (const auto& entry : m_implementation->getMultiImplementations)
        {
            implementationNames.push_back(entry.first);
        }
    }
    else
    {
        implementationNames.reserve(m_implementation->setImplementations.size() +
                                    m_implementation->setMultiImplementations.size());
        for (const auto& entry : m_implementation->setImplementations)
        {
            implementationNames.push_back(entry.first);
        }
        for (const auto& entry : m_implementation->setMultiImplementations)
        {
            implementationNames.push_back(entry.first);
        }
    }
    return implementationNames;
}

std::vector<std::string> EntityView::listMetadata() const
{
    std::vector<std::string> names;
    if (m_implementation)
    {
        names.reserve(m_implementation->metadataImplementations.size());
        for (const auto& entry : m_implementation->metadataImplementations)
        {
            names.push_back(entry.first);
        }
    }
    return names;
}

bool EntityView::hasImplementation(const std::string& operationName, ImplementationKind kind) const
{
    const auto isSupported = [](const TensorSpecification& specification) { return specification.supports; };

    if (kind == ImplementationKind::eGet)
    {
        const auto implementationIterator = m_implementation->getImplementations.find(operationName);
        if (implementationIterator != m_implementation->getImplementations.end())
        {
            return isSupported(implementationIterator->second.specification);
        }
        const auto multiImplementationIterator = m_implementation->getMultiImplementations.find(operationName);
        if (multiImplementationIterator != m_implementation->getMultiImplementations.end())
        {
            return isSupported(multiImplementationIterator->second.specification);
        }
        return false;
    }
    else
    {
        const auto implementationIterator = m_implementation->setImplementations.find(operationName);
        if (implementationIterator != m_implementation->setImplementations.end())
        {
            return isSupported(implementationIterator->second.specification);
        }
        const auto multiImplementationIterator = m_implementation->setMultiImplementations.find(operationName);
        if (multiImplementationIterator != m_implementation->setMultiImplementations.end())
        {
            return isSupported(multiImplementationIterator->second.specification);
        }
        return false;
    }
}

TensorSpecification EntityView::getImplementationSpecification(const std::string& operationName,
                                                               ImplementationKind kind) const
{
    if (kind == ImplementationKind::eGet)
    {
        const auto implementationIterator = m_implementation->getImplementations.find(operationName);
        if (implementationIterator != m_implementation->getImplementations.end())
        {
            return implementationIterator->second.specification;
        }
        const auto multiImplementationIterator = m_implementation->getMultiImplementations.find(operationName);
        if (multiImplementationIterator != m_implementation->getMultiImplementations.end())
        {
            return multiImplementationIterator->second.specification;
        }
    }
    else
    {
        const auto implementationIterator = m_implementation->setImplementations.find(operationName);
        if (implementationIterator != m_implementation->setImplementations.end())
        {
            return implementationIterator->second.specification;
        }
        const auto multiImplementationIterator = m_implementation->setMultiImplementations.find(operationName);
        if (multiImplementationIterator != m_implementation->setMultiImplementations.end())
        {
            return multiImplementationIterator->second.specification;
        }
    }
    throw std::out_of_range("EntityView::getImplementationSpecification: implementation '" + operationName +
                            "' not registered for the requested kind");
}

std::vector<TensorSpecification> EntityView::getMultiImplementationSpecifications(const std::string& operationName,
                                                                                  ImplementationKind kind) const
{
    if (kind != ImplementationKind::eGet)
    {
        return {};
    }
    const auto multiImplementationIterator = m_implementation->getMultiImplementations.find(operationName);
    if (multiImplementationIterator != m_implementation->getMultiImplementations.end())
    {
        return multiImplementationIterator->second.outputSpecifications;
    }
    return {};
}

bool EntityView::_setImplementationShapeHint(const std::string& operationName,
                                             ImplementationKind kind,
                                             const std::vector<int64_t>& shapeHint)
{
    if (kind == ImplementationKind::eGet)
    {
        const auto implementationIterator = m_implementation->getImplementations.find(operationName);
        if (implementationIterator == m_implementation->getImplementations.end())
        {
            return false;
        }
        implementationIterator->second.specification.shapeHint = shapeHint;
        return true;
    }
    const auto implementationIterator = m_implementation->setImplementations.find(operationName);
    if (implementationIterator == m_implementation->setImplementations.end())
    {
        return false;
    }
    implementationIterator->second.specification.shapeHint = shapeHint;
    return true;
}

bool EntityView::_setImplementationOutputShapeHints(const std::string& operationName,
                                                    ImplementationKind kind,
                                                    const std::vector<std::vector<int64_t>>& shapeHints)
{
    if (kind != ImplementationKind::eGet)
    {
        return false;
    }
    const auto multiImplementationIterator = m_implementation->getMultiImplementations.find(operationName);
    if (multiImplementationIterator == m_implementation->getMultiImplementations.end())
    {
        return false;
    }
    std::vector<TensorSpecification>& outputSpecifications = multiImplementationIterator->second.outputSpecifications;
    if (shapeHints.size() != outputSpecifications.size())
    {
        throw std::invalid_argument("EntityView::_setImplementationOutputShapeHints: implementation '" + operationName +
                                    "' has " + std::to_string(outputSpecifications.size()) + " outputs, received " +
                                    std::to_string(shapeHints.size()));
    }
    for (size_t outputIndex = 0; outputIndex < outputSpecifications.size(); ++outputIndex)
    {
        outputSpecifications[outputIndex].shapeHint = shapeHints[outputIndex];
    }
    return true;
}

Metadata EntityView::getMetadata(const std::string& operationName) const
{
    const auto implementationIterator = m_implementation->metadataImplementations.find(operationName);
    if (implementationIterator == m_implementation->metadataImplementations.end())
    {
        return Metadata{};
    }
    return implementationIterator->second();
}

array::Array EntityView::getData(const std::string& operationName,
                                 const std::optional<array::Array>& indices,
                                 const std::optional<array::Array>& output) const
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.physics.manager");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "EntityView.getData");

    const auto implementationIterator = m_implementation->getImplementations.find(operationName);
    if (implementationIterator == m_implementation->getImplementations.end())
    {
        throw std::out_of_range("EntityView::getData: get-implementation '" + operationName + "' not registered");
    }
    if (!implementationIterator->second.specification.supports)
    {
        throw std::runtime_error("EntityView::getData: implementation '" + operationName +
                                 "' is registered but reports supports=false (operation not implemented for this engine)");
    }
    if (indices.has_value() && !implementationIterator->second.specification.supportsIndexedRead)
    {
        throw std::invalid_argument("EntityView::getData: implementation '" + operationName +
                                    "' does not support indexed reads");
    }
    return implementationIterator->second.callback(indices, output);
}

std::vector<array::Array> EntityView::getDataMulti(const std::string& operationName,
                                                   const std::optional<array::Array>& indices,
                                                   const std::optional<std::vector<array::Array>>& output) const
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.physics.manager");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "EntityView.getDataMulti");

    const auto implementationIterator = m_implementation->getMultiImplementations.find(operationName);
    if (implementationIterator == m_implementation->getMultiImplementations.end())
    {
        throw std::out_of_range("EntityView::getDataMulti: multi-get implementation '" + operationName +
                                "' not registered");
    }
    if (!implementationIterator->second.specification.supports)
    {
        throw std::runtime_error("EntityView::getDataMulti: implementation '" + operationName +
                                 "' is registered but reports supports=false (operation not implemented for this engine)");
    }
    if (indices.has_value() && !implementationIterator->second.specification.supportsIndexedRead)
    {
        throw std::invalid_argument("EntityView::getDataMulti: implementation '" + operationName +
                                    "' does not support indexed reads");
    }
    return implementationIterator->second.callback(indices, output);
}

void EntityView::setData(const std::string& operationName,
                         const array::Array& data,
                         const std::optional<array::Array>& indices) const
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.physics.manager");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "EntityView.setData");

    const auto implementationIterator = m_implementation->setImplementations.find(operationName);
    if (implementationIterator == m_implementation->setImplementations.end())
    {
        throw std::out_of_range("EntityView::setData: set-implementation '" + operationName + "' not registered");
    }
    if (!implementationIterator->second.specification.supports)
    {
        throw std::runtime_error("EntityView::setData: implementation '" + operationName +
                                 "' is registered but reports supports=false (operation not implemented for this engine)");
    }
    if (indices.has_value() && !implementationIterator->second.specification.supportsIndexedWrite)
    {
        throw std::invalid_argument("EntityView::setData: implementation '" + operationName +
                                    "' does not support indexed writes");
    }
    const EngineChange change;
    implementationIterator->second.callback(data, indices);
}

void EntityView::setDataMulti(const std::string& operationName,
                              const std::vector<array::Array>& data,
                              const std::optional<array::Array>& indices) const
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.physics.manager");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "EntityView.setDataMulti");

    const auto implementationIterator = m_implementation->setMultiImplementations.find(operationName);
    if (implementationIterator == m_implementation->setMultiImplementations.end())
    {
        throw std::out_of_range("EntityView::setDataMulti: multi-set implementation '" + operationName +
                                "' not registered");
    }
    if (!implementationIterator->second.specification.supports)
    {
        throw std::runtime_error("EntityView::setDataMulti: implementation '" + operationName +
                                 "' is registered but reports supports=false (operation not implemented for this engine)");
    }
    if (indices.has_value() && !implementationIterator->second.specification.supportsIndexedWrite)
    {
        throw std::invalid_argument("EntityView::setDataMulti: implementation '" + operationName +
                                    "' does not support indexed writes");
    }
    const EngineChange change;
    implementationIterator->second.callback(data, indices);
}

} // namespace manager
} // namespace physics
} // namespace isaacsim
