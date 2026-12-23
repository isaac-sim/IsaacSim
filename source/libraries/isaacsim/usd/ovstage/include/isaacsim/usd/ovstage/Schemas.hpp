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
#include <isaacsim/usd/ovstage/Usd.hpp>

namespace isaacsim
{
namespace usd
{
namespace ovstage
{

/** @brief Backend-neutral attribute definition from a composed prim schema. */
using SchemaAttribute = isaacsim::common::interfaces::SchemaAttribute;

/**
 * @brief Not supported by OVStage; always throws.
 * @param[in] typeName Registered concrete prim type.
 * @param[in] apiSchema API name, with :instance suffix for a multiple-apply API.
 * @return Never returns.
 * @throws std::logic_error Always.
 */
ISAACSIM_USD_OVSTAGE_API bool canApplyApiSchema(const std::string& typeName, const std::string& apiSchema);

/**
 * @brief Not supported by OVStage; always throws.
 * @param[in] typeName Registered concrete prim type, such as Camera.
 * @param[in] appliedSchemas Registered API names, with :instance suffixes for multiple-apply APIs.
 * @return Never returns.
 * @throws std::logic_error Always.
 */
ISAACSIM_USD_OVSTAGE_API std::vector<SchemaAttribute> getSchemaAttributes(
    const std::string& typeName, const std::vector<std::string>& appliedSchemas = {});

/**
 * @brief Not supported by OVStage; always throws.
 * @param[in] attribute Attribute name.
 * @return Never returns.
 * @throws std::logic_error Always.
 */
ISAACSIM_USD_OVSTAGE_API std::vector<std::string> getDeclaredAttributeTypes(const std::string& attribute);

} // namespace ovstage
} // namespace usd
} // namespace isaacsim
