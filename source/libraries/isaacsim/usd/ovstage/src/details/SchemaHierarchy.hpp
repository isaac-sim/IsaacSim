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

#include <string>
#include <vector>

namespace isaacsim
{
namespace usd
{
namespace ovstage
{
namespace details
{

/** @brief Return the known ancestors of a type, excluding the type itself. */
std::vector<std::string> getSchemaAncestors(const std::string& typeName);

/**
 * @brief Check typed-schema inheritance in the built-in table of USD and bundled OmniSensor types.
 * @details Used when OVStage ancestry metadata is absent. Types outside this table match themselves.
 *
 * @param[in] typeName Type name of the prim, such as "Cube".
 * @param[in] schemaType Schema type name to test, such as "Xformable".
 *
 * @return True if @p typeName equals @p schemaType or one of its built-in ancestors does.
 */
bool isSchemaTypeOrDerived(const std::string& typeName, const std::string& schemaType);

} // namespace details
} // namespace ovstage
} // namespace usd
} // namespace isaacsim
