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

#include "UsdOperations.hpp"

#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/context/usd/Backend.hpp>
#include <isaacsim/usd/openusd/Schemas.hpp>
#include <isaacsim/usd/openusd/Usd.hpp>
#include <isaacsim/usd/ovstage/Schemas.hpp>
#include <isaacsim/usd/ovstage/StageConvention.hpp>
#include <isaacsim/usd/ovstage/Usd.hpp>

#include <cstdint>
#include <vector>

namespace isaacsim
{
namespace context
{
namespace usd
{
namespace details
{

namespace openusd = isaacsim::usd::openusd;
namespace ovstage = isaacsim::usd::ovstage;

const UsdOperations& getOperations(Backend backend)
{
    static const UsdOperations s_kOpenUsd{
        openusd::createStage,
        openusd::openStage,
        openusd::saveStage,
        // OpenUSD stages retain no multi-array values.
        [](int64_t stageId, std::vector<interfaces::Values::ArrayList>&) { return openusd::closeStage(stageId); },
        openusd::isStageValid,
        openusd::exportStageToString,
        openusd::importStageFromString,
        openusd::definePrim,
        openusd::movePrim,
        openusd::removePrim,
        openusd::getStageUnits,
        openusd::setStageUnits,
        openusd::getStageUpAxis,
        openusd::setStageUpAxis,
        openusd::getStageTimeCode,
        openusd::setStageTimeCode,
        openusd::addReferenceToStage,
        openusd::getStagePtr,
        openusd::isPrimValid,
        openusd::getTypeName,
        openusd::getParent,
        openusd::getChildren,
        openusd::isA,
        openusd::hasApi,
        openusd::applyApi,
        openusd::removeApi,
        openusd::getAppliedSchemas,
        openusd::getPrimTypeHierarchy,
        openusd::getSchemaHierarchy,
        openusd::getSchemaAttributes,
        openusd::canApplyApiSchema,
        openusd::getVariants,
        openusd::setVariants,
        openusd::createPrimAttribute,
        openusd::removePrimAttribute,
        openusd::getPrimAttributeConnections,
        openusd::setPrimAttributeConnections,
        openusd::getPrimRelationshipTargets,
        openusd::setPrimRelationshipTargets,
        openusd::getPrimPropertyMetadata,
        openusd::setPrimPropertyMetadata,
        openusd::getPrimAttributeTypeName,
        openusd::getStoredPrimAttributeTypeName,
        openusd::hasPrimAttributeValue,
        openusd::getPrimAttributeValues,
        openusd::setPrimAttributeValues,
        openusd::resetXformOpProperties,
        openusd::getXformLocalScales,
        openusd::setXformLocalScales,
        openusd::getXformLocalPoses,
        openusd::setXformLocalPoses,
        openusd::getXformWorldPoses,
        openusd::setXformWorldPoses,
    };
    static const UsdOperations s_kOvStage{
        ovstage::createSimulationStage,
        ovstage::openStage,
        ovstage::saveStage,
        ovstage::closeStageReleasingArrays,
        ovstage::isStageValid,
        ovstage::exportStageToString,
        ovstage::importStageFromString,
        ovstage::definePrim,
        ovstage::movePrim,
        ovstage::removePrim,
        ovstage::getStageUnits,
        ovstage::setStageUnits,
        ovstage::getStageUpAxis,
        ovstage::setStageUpAxis,
        ovstage::getStageTimeCode,
        ovstage::setStageTimeCode,
        ovstage::addReferenceToStage,
        ovstage::getStagePtr,
        ovstage::isPrimValid,
        ovstage::getTypeName,
        ovstage::getParent,
        ovstage::getChildren,
        ovstage::isA,
        ovstage::hasApi,
        ovstage::applyApi,
        ovstage::removeApi,
        ovstage::getAppliedSchemas,
        ovstage::getPrimTypeHierarchy,
        ovstage::getSchemaHierarchy,
        ovstage::getSchemaAttributes,
        ovstage::canApplyApiSchema,
        ovstage::getVariants,
        ovstage::setVariants,
        ovstage::createPrimAttribute,
        ovstage::removePrimAttribute,
        ovstage::getPrimAttributeConnections,
        ovstage::setPrimAttributeConnections,
        ovstage::getPrimRelationshipTargets,
        ovstage::setPrimRelationshipTargets,
        ovstage::getPrimPropertyMetadata,
        ovstage::setPrimPropertyMetadata,
        ovstage::getPrimAttributeTypeName,
        ovstage::getStoredPrimAttributeTypeName,
        ovstage::hasPrimAttributeValue,
        ovstage::getPrimAttributeValues,
        ovstage::setPrimAttributeValues,
        ovstage::resetXformOpProperties,
        ovstage::getXformLocalScales,
        ovstage::setXformLocalScales,
        ovstage::getXformLocalPoses,
        ovstage::setXformLocalPoses,
        ovstage::getXformWorldPoses,
        ovstage::setXformWorldPoses,
    };
    return backend == Backend::eOvStage ? s_kOvStage : s_kOpenUsd;
}

} // namespace details
} // namespace usd
} // namespace context
} // namespace isaacsim
