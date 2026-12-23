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

#include "UsdOperations.hpp"

#include <isaacsim/context/usd/details/ArticulationAttributes.hpp>

#include <string_view>

namespace isaacsim::context::usd::details
{

/** @brief Reads articulation topology or a physical property in the selected roots' order. */
interfaces::Values readArticulationAttribute(const UsdOperations& operations,
                                             int64_t stageId,
                                             const std::vector<std::string>& paths,
                                             std::string_view name,
                                             interfaces::IData* data = nullptr,
                                             std::optional<interfaces::Timestamp> time = std::nullopt,
                                             const std::vector<int64_t>* columns = nullptr);

/** @brief Write a field to its stage members, or collect the underlying writes for a separate data provider.
 * @param[out] queued When supplied, accumulates typed writes without mutating the stage or its schemas.
 */
void writeArticulationAttribute(const UsdOperations& operations,
                                int64_t stageId,
                                const std::vector<std::string>& paths,
                                std::string_view name,
                                const interfaces::Values& values,
                                std::vector<interfaces::AttributeWrite>* queued = nullptr);

} // namespace isaacsim::context::usd::details
