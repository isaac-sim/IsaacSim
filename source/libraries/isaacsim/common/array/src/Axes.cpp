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

#include "isaacsim/common/array/Axes.hpp"

#include <cstdint>
#include <initializer_list>
#include <optional>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace common
{
namespace array
{

Axes::Axes(std::initializer_list<details::AxisIndex> axes) : m_axes(std::in_place)
{
    m_axes->reserve(axes.size());
    for (const details::AxisIndex& axis : axes)
    {
        m_axes->push_back(axis.value());
    }
}

Axes::Axes(std::vector<int64_t> axes) noexcept : m_axes(std::move(axes))
{
}

Axes::Axes(std::optional<std::vector<int64_t>> axes) noexcept : m_axes(std::move(axes))
{
}

const std::optional<std::vector<int64_t>>& Axes::values() const noexcept
{
    return m_axes;
}

} // namespace array
} // namespace common
} // namespace isaacsim
