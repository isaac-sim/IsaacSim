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

#include <isaacsim/client/utils/Context.hpp>
#include <isaacsim/common/interfaces/IData.hpp>

#include <utility>
#include <vector>

namespace isaacsim
{
namespace client
{
namespace prims
{
namespace details
{

/**
 * @brief Writes a geometry edit and the value derived from it as one batch.
 * @details Where the context refuses the batch with the scalar-fallback hint, runs @p fallback, which writes the edit
 * and then the derived value from the same in-memory values. Any other refusal is raised unchanged.
 * @param[in] data     The data interface of the edited prims.
 * @param[in] writes   The edit and the derived value.
 * @param[in] fallback Writes the edit, then the derived value, one by one.
 * @throws common::interfaces::StatusError If the context refuses the batch without the hint, or the fallback's writes.
 */
template <class Fallback>
void writeGeometry(common::interfaces::IData& data,
                   const std::vector<common::interfaces::AttributeWrite>& writes,
                   Fallback&& fallback)
{
    auto written = data.writeBatch(writes);
    if (!written && common::interfaces::details::allowsScalarFallback(written.getError()))
    {
        std::forward<Fallback>(fallback)();
        return;
    }
    utils::take(std::move(written));
}

} // namespace details
} // namespace prims
} // namespace client
} // namespace isaacsim
