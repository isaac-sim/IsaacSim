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

#include <isaacsim/common/array/Index.hpp>
#include <isaacsim/common/array/Shape.hpp>

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace isaacsim
{
namespace common
{
namespace array
{
namespace details
{

// The view selected by the basic items of an index expression, plus its advanced item, if any.
struct ResolvedIndex
{
    std::vector<int64_t> shape;
    std::vector<int64_t> strides;
    size_t offset = 0;
    // Axis of the view that the advanced item applies to, and its positions resolved to that axis. The
    // view keeps that axis whole.
    std::optional<size_t> advancedAxis;
    std::vector<int64_t> positions;
    // Whether the advanced axis moves to the front of the result. NumPy does this when integer items
    // and the advanced item are separated by a slice or an ellipsis.
    bool advancedAxisFirst = false;
};

// Resolves `index` against an array with the given shape, element strides, byte offset of element 0,
// and element size. Integers, slices, and the ellipsis become the view layout; an advanced item is
// returned as its resolved positions along an axis that the view keeps whole.
// Throws std::out_of_range, std::invalid_argument, or std::overflow_error as Array::at() documents.
ResolvedIndex resolveIndex(
    const Index& index, const Shape& shape, const std::vector<int64_t>& strides, size_t offset, size_t elementSize);

// Permutation that moves `axis` to the front and keeps the other axes in order.
std::vector<int64_t> computeAxisToFront(size_t ndim, size_t axis);

// Permutation that moves the front axis back to `axis`: the inverse of computeAxisToFront().
std::vector<int64_t> computeFrontToAxis(size_t ndim, size_t axis);

} // namespace details
} // namespace array
} // namespace common
} // namespace isaacsim
