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

#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/usd/openusd/Usd.hpp>

#include <string>
#include <vector>

namespace isaacsim
{
namespace usd
{
namespace openusd
{

/** @brief Backend-neutral attribute definition from a composed prim schema. */
using SchemaAttribute = isaacsim::common::interfaces::SchemaAttribute;

/**
 * @brief Check registered API applicability without modifying a caller's stage.
 * @param[in] typeName Registered concrete prim type.
 * @param[in] apiSchema API name, with :instance suffix for a multiple-apply API.
 * @return Whether USD permits applying the API to the prim type.
 * @throws std::invalid_argument for unknown schemas or invalid API instance syntax.
 */
ISAACSIM_USD_OPENUSD_API bool canApplyApiSchema(const std::string& typeName, const std::string& apiSchema);

/**
 * @brief Inspect composed schema attributes without modifying a caller's stage.
 * @param[in] typeName Registered concrete prim type, such as Camera.
 * @param[in] appliedSchemas Registered API names, with :instance suffixes for multiple-apply APIs.
 * @return Attribute names, types, and unbatched fallback values, sorted by name.
 * @throws std::invalid_argument for unknown schemas, invalid API instances, or unsupported value types.
 */
ISAACSIM_USD_OPENUSD_API std::vector<SchemaAttribute> getSchemaAttributes(
    const std::string& typeName, const std::vector<std::string>& appliedSchemas = {});

/**
 * @brief Lists the types that any registered schema declares an attribute with, with a fallback.
 * @details Every concrete typed schema and every applied API schema counts. The property of a multiple-apply schema
 * matches a name with one or more instance segments where its template has the instance name, such as
 * `drive:a:b:physics:stiffness` for `PhysicsDriveAPI`. The registry is read once, at the first call, after the bundled
 * schemas are registered; a schema registered later is not listed.
 * @param[in] attribute Attribute name.
 * @return The declared types in interfaces::Values spelling (`float`, `float3_array`), sorted and each once; empty when
 * no schema declares the name with a fallback. Thread-safe.
 */
ISAACSIM_USD_OPENUSD_API std::vector<std::string> getDeclaredAttributeTypes(const std::string& attribute);

} // namespace openusd
} // namespace usd
} // namespace isaacsim
