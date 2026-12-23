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

#pragma once

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/context/usd/Backend.hpp>
#include <isaacsim/context/usd/UsdContext.hpp>
#include <isaacsim/usd/openusd/Usd.hpp>

#include <cstdint>
#include <optional>
#include <string>
#include <tuple>
#include <unordered_map>
#include <vector>

namespace isaacsim
{
namespace context
{
namespace usd
{
namespace details
{

namespace array = isaacsim::common::array;

// Both backends share these signatures, including the AttributeValues variant.
using AttributeValues = isaacsim::usd::openusd::AttributeValues;
using VariantMap = std::unordered_map<std::string, std::vector<std::string>>;

/**
 * @brief Backend functions used by the stage, one table per backend.
 * @details Each member points to the function of the same name in isaacsim.usd.openusd or isaacsim.usd.ovstage,
 * which documents its parameters, result and exceptions.
 */
struct UsdOperations
{
    int64_t (*createStage)();
    int64_t (*openStage)(const std::string&);
    bool (*saveStage)(int64_t, const std::string&);
    /// Closes a stage, appending the multi-array values its writers retained, for the caller to destroy.
    bool (*closeStageReleasingArrays)(int64_t, std::vector<interfaces::Values::ArrayList>&);
    bool (*isStageValid)(int64_t);
    std::string (*exportStageToString)(int64_t, bool);
    int64_t (*importStageFromString)(const std::string&);
    void (*definePrim)(int64_t, const std::string&, const std::string&);
    std::tuple<bool, std::string> (*movePrim)(int64_t, const std::string&, const std::string&);
    bool (*removePrim)(int64_t, const std::string&);
    std::tuple<float, float> (*getStageUnits)(int64_t);
    void (*setStageUnits)(int64_t, std::optional<float>, std::optional<float>);
    std::string (*getStageUpAxis)(int64_t);
    void (*setStageUpAxis)(int64_t, const std::string&);
    std::tuple<float, float, float> (*getStageTimeCode)(int64_t);
    void (*setStageTimeCode)(int64_t, std::optional<float>, std::optional<float>, std::optional<float>);
    void (*addReferenceToStage)(int64_t, const std::string&, const std::string&, const std::string&);
    void* (*getStagePtr)(int64_t);
    bool (*isPrimValid)(int64_t, const std::string&);
    std::string (*getTypeName)(int64_t, const std::string&);
    std::string (*getParent)(int64_t, const std::string&);
    std::vector<std::string> (*getChildren)(int64_t, const std::string&);
    bool (*isA)(int64_t, const std::string&, const std::string&);
    bool (*hasApi)(int64_t, const std::string&, const std::string&, const std::optional<std::string>&);
    bool (*applyApi)(int64_t, const std::string&, const std::string&, const std::optional<std::string>&);
    bool (*removeApi)(int64_t, const std::string&, const std::string&, const std::optional<std::string>&);
    std::vector<std::string> (*getAppliedSchemas)(int64_t, const std::string&);
    std::vector<std::string> (*getPrimTypeHierarchy)(const std::string&);
    std::vector<std::string> (*getSchemaHierarchy)(const std::vector<std::string>&);
    std::vector<interfaces::SchemaAttribute> (*getSchemaAttributes)(const std::string&, const std::vector<std::string>&);
    bool (*canApplyApiSchema)(const std::string&, const std::string&);
    VariantMap (*getVariants)(int64_t, const std::string&, bool);
    void (*setVariants)(int64_t, const std::string&, const VariantMap&);
    bool (*createPrimAttribute)(int64_t, const std::string&, const std::string&, const std::string&);
    bool (*removePrimAttribute)(int64_t, const std::string&, const std::string&);
    std::vector<std::string> (*getPrimAttributeConnections)(int64_t, const std::string&, const std::string&);
    bool (*setPrimAttributeConnections)(int64_t, const std::string&, const std::string&, const std::vector<std::string>&);
    std::vector<std::string> (*getPrimRelationshipTargets)(int64_t, const std::string&, const std::string&);
    bool (*setPrimRelationshipTargets)(int64_t, const std::string&, const std::string&, const std::vector<std::string>&);
    AttributeValues (*getPrimPropertyMetadata)(int64_t,
                                               const std::vector<std::string>&,
                                               const std::string&,
                                               const std::string&);
    bool (*setPrimPropertyMetadata)(
        int64_t, const std::vector<std::string>&, const std::string&, const std::string&, const AttributeValues&);
    std::string (*getPrimAttributeTypeName)(int64_t, const std::string&, const std::string&);
    // The stored layout's type, by which writers lay values out (getStoredPrimAttributeTypeName()).
    std::string (*getStoredPrimAttributeTypeName)(int64_t, const std::string&, const std::string&);
    bool (*hasPrimAttributeValue)(int64_t, const std::string&, const std::string&);
    AttributeValues (*getPrimAttributeValues)(int64_t, const std::vector<std::string>&, const std::string&);
    std::vector<bool> (*setPrimAttributeValues)(int64_t,
                                                const std::vector<std::string>&,
                                                const std::string&,
                                                const AttributeValues&);
    void (*resetXformOpProperties)(int64_t, const std::string&);
    array::Array (*getXformLocalScales)(int64_t, const std::vector<std::string>&);
    void (*setXformLocalScales)(int64_t, const std::vector<std::string>&, const array::Array&);
    std::tuple<array::Array, array::Array> (*getXformLocalPoses)(int64_t, const std::vector<std::string>&);
    void (*setXformLocalPoses)(int64_t,
                               const std::vector<std::string>&,
                               const std::optional<array::Array>&,
                               const std::optional<array::Array>&);
    std::tuple<array::Array, array::Array> (*getXformWorldPoses)(int64_t, const std::vector<std::string>&);
    void (*setXformWorldPoses)(int64_t,
                               const std::vector<std::string>&,
                               const std::optional<array::Array>&,
                               const std::optional<array::Array>&);
};

/**
 * @brief Gets the function table of a backend.
 *
 * @param[in] backend USD runtime that stores the stage content.
 *
 * @return The backend's function table, valid for the program lifetime.
 */
const UsdOperations& getOperations(Backend backend);

} // namespace details
} // namespace usd
} // namespace context
} // namespace isaacsim
