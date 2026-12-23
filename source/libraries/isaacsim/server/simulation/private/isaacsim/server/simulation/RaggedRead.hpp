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
#include <isaacsim/common/interfaces/details/Absence.hpp>

namespace isaacsim
{
namespace server
{
namespace simulation
{

/**
 * @brief Whether a failed dense read of one attribute may be answered as one array per prim instead.
 * @details A dense read may refuse rows that cannot form one array, because they differ in shape, such as point clouds
 * of different sizes, or in element type, with StatusCode::eInvalidArgument and the detail
 * common::interfaces::details::g_kIncompatibleRowsDetail. Per-prim rows answer both, as a local multi-attribute read
 * does, each element type in its own result set. Every other failure stands as it is, including other refused
 * selections and a prim that lacks the attribute.
 * @param[in] failure The dense read's failure.
 * @return True to try the per-prim read.
 */
inline bool needsRaggedRead(const common::interfaces::Status& failure)
{
    return common::interfaces::details::isIncompatibleRows(failure);
}

} // namespace simulation
} // namespace server
} // namespace isaacsim
