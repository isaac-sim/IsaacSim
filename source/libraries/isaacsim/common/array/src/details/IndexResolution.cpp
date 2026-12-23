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

#include "IndexResolution.hpp"

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Device.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Index.hpp>
#include <isaacsim/common/array/Shape.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace common
{
namespace array
{
namespace
{

// An index item after classification. A 0-D integer Array becomes a position.
struct ClassifiedItem
{
    enum class Kind
    {
        ePosition,
        eSlice,
        eEllipsis,
        eAdvanced
    };

    Kind kind;
    int64_t position = 0;
    const IndexItem* item = nullptr;
};

// Reads the positions of an integer index Array on the host as int64_t. A uint64 position above
// INT64_MAX cannot name any axis position, so it is rejected instead of wrapping to a negative
// position that would count from the end.
std::vector<int64_t> readIntegerPositions(const Array& host)
{
    if (host.dtype() != Dtype::UInt64())
    {
        return host.toDtype(Dtype::Int64()).flatten().get<std::vector<int64_t>>();
    }
    const std::vector<uint64_t> unsignedPositions = host.flatten().get<std::vector<uint64_t>>();
    std::vector<int64_t> positions;
    positions.reserve(unsignedPositions.size());
    for (const uint64_t position : unsignedPositions)
    {
        if (position > static_cast<uint64_t>(std::numeric_limits<int64_t>::max()))
        {
            throw std::out_of_range("Array index: index " + std::to_string(position) + " is out of range");
        }
        positions.push_back(static_cast<int64_t>(position));
    }
    return positions;
}

ClassifiedItem classifyIndexItem(const IndexItem& item)
{
    using Kind = ClassifiedItem::Kind;
    if (const auto* position = std::get_if<int64_t>(&item))
    {
        return { Kind::ePosition, *position, &item };
    }
    if (std::holds_alternative<Slice>(item))
    {
        return { Kind::eSlice, 0, &item };
    }
    if (std::holds_alternative<Ellipsis>(item))
    {
        return { Kind::eEllipsis, 0, &item };
    }
    if (std::holds_alternative<std::vector<int64_t>>(item))
    {
        return { Kind::eAdvanced, 0, &item };
    }
    const Array& indexArray = std::get<Array>(item);
    const Dtype dtype = indexArray.dtype();
    if (dtype.isIntegral() && indexArray.ndim() == 0)
    {
        return { Kind::ePosition, readIntegerPositions(indexArray.toDevice(Device::Cpu())).front(), &item };
    }
    if ((dtype.isIntegral() || dtype.kind() == Dtype::Kind::eBool) && indexArray.ndim() == 1)
    {
        return { Kind::eAdvanced, 0, &item };
    }
    if (!dtype.isIntegral() && dtype.kind() != Dtype::Kind::eBool)
    {
        throw std::invalid_argument("Array index: index arrays must have an integer or bool dtype, got '" +
                                    dtype.toString() + "'");
    }
    throw std::invalid_argument("Array index: index arrays must be 1-D (or 0-D for an integer), got shape " +
                                indexArray.shape().toString());
}

// Wraps a negative position and checks it against the axis, as NumPy does for an integer index.
int64_t resolvePosition(int64_t position, int64_t size, size_t axis)
{
    const int64_t resolved = position < 0 ? position + size : position;
    if (resolved < 0 || resolved >= size)
    {
        throw std::out_of_range("Array index: index " + std::to_string(position) + " is out of range for axis " +
                                std::to_string(axis) + " with size " + std::to_string(size));
    }
    return resolved;
}

std::vector<int64_t> resolveAdvancedPositions(const IndexItem& item, int64_t size, size_t axis)
{
    std::vector<int64_t> positions;
    if (const auto* list = std::get_if<std::vector<int64_t>>(&item))
    {
        positions = *list;
    }
    else
    {
        const Array host = std::get<Array>(item).toDevice(Device::Cpu());
        if (host.dtype().kind() == Dtype::Kind::eBool)
        {
            if (host.shape()[0] != size)
            {
                throw std::out_of_range("Array index: boolean index has length " + std::to_string(host.shape()[0]) +
                                        " but axis " + std::to_string(axis) + " has size " + std::to_string(size));
            }
            const std::vector<bool> mask = host.get<std::vector<bool>>();
            for (size_t i = 0; i < mask.size(); ++i)
            {
                if (mask[i])
                {
                    positions.push_back(static_cast<int64_t>(i));
                }
            }
            return positions;
        }
        positions = readIntegerPositions(host);
    }
    for (int64_t& position : positions)
    {
        position = resolvePosition(position, size, axis);
    }
    return positions;
}

// Moves the byte offset of element 0 forward by `position` steps of `stride` elements. A non-empty
// view already bounds this arithmetic, but an empty one leaves its strides unvalidated, so every
// product is checked.
size_t advanceOffset(size_t offset, int64_t position, int64_t stride, size_t elementSize)
{
    const auto steps = static_cast<size_t>(position);
    const auto elementStride = static_cast<size_t>(stride);
    if (steps != 0 && elementStride > std::numeric_limits<size_t>::max() / steps)
    {
        throw std::overflow_error("Array index: element offset overflows size_t");
    }
    const size_t elementOffset = steps * elementStride;
    if (elementOffset > (std::numeric_limits<size_t>::max() - offset) / elementSize)
    {
        throw std::overflow_error("Array index: byte offset overflows size_t");
    }
    return offset + elementOffset * elementSize;
}

} // namespace

namespace details
{

ResolvedIndex resolveIndex(
    const Index& index, const Shape& shape, const std::vector<int64_t>& strides, size_t offset, size_t elementSize)
{
    using Kind = ClassifiedItem::Kind;
    std::vector<ClassifiedItem> items;
    items.reserve(index.items().size());
    for (const IndexItem& item : index.items())
    {
        items.push_back(classifyIndexItem(item));
    }
    auto countKind = [&items](Kind kind)
    {
        return static_cast<size_t>(std::count_if(
            items.begin(), items.end(), [kind](const ClassifiedItem& item) { return item.kind == kind; }));
    };
    const size_t ellipsisCount = countKind(Kind::eEllipsis);
    const size_t advancedCount = countKind(Kind::eAdvanced);
    if (ellipsisCount > 1)
    {
        throw std::invalid_argument("Array index: an index can only have a single ellipsis");
    }
    if (advancedCount > 1)
    {
        throw std::invalid_argument("Array index: an index can only have a single integer list or index array");
    }
    const size_t ndim = shape.ndim();
    const size_t axisItemCount = items.size() - ellipsisCount;
    if (axisItemCount > ndim)
    {
        throw std::out_of_range("Array index: too many indices for array: array is " + std::to_string(ndim) +
                                "-dimensional, but " + std::to_string(axisItemCount) + " were indexed");
    }

    ResolvedIndex resolved;
    resolved.offset = offset;
    size_t axis = 0;
    auto keepAxis = [&](int64_t size, int64_t stride)
    {
        resolved.shape.push_back(size);
        resolved.strides.push_back(stride);
    };
    for (const ClassifiedItem& item : items)
    {
        if (item.kind == Kind::eEllipsis)
        {
            for (size_t count = 0; count < ndim - axisItemCount; ++count, ++axis)
            {
                keepAxis(shape[static_cast<int64_t>(axis)], strides[axis]);
            }
            continue;
        }
        const int64_t size = shape[static_cast<int64_t>(axis)];
        if (item.kind == Kind::ePosition)
        {
            const int64_t position = resolvePosition(item.position, size, axis);
            resolved.offset = advanceOffset(resolved.offset, position, strides[axis], elementSize);
        }
        else if (item.kind == Kind::eSlice)
        {
            const Slice& sliceItem = std::get<Slice>(*item.item);
            if (sliceItem.step <= 0)
            {
                throw std::invalid_argument("Array index: slice step must be positive, got " +
                                            std::to_string(sliceItem.step));
            }
            // NumPy's bounds adjustment for a positive step: negative bounds count from the end, and
            // out-of-range bounds clamp to the axis.
            auto clampBound = [size](std::optional<int64_t> bound, int64_t fallback)
            {
                if (!bound.has_value())
                {
                    return fallback;
                }
                const int64_t value = *bound < 0 ? *bound + size : *bound;
                return std::clamp<int64_t>(value, 0, size);
            };
            const int64_t start = clampBound(sliceItem.start, 0);
            const int64_t stop = clampBound(sliceItem.stop, size);
            const int64_t length = stop > start ? (stop - start - 1) / sliceItem.step + 1 : 0;
            int64_t stride = strides[axis];
            if (length > 0)
            {
                resolved.offset = advanceOffset(resolved.offset, start, stride, elementSize);
            }
            if (length > 1)
            {
                if (stride != 0 && sliceItem.step > std::numeric_limits<int64_t>::max() / stride)
                {
                    throw std::overflow_error("Array index: slice stride overflows int64_t");
                }
                stride *= sliceItem.step;
            }
            keepAxis(length, stride);
        }
        else
        {
            resolved.advancedAxis = resolved.shape.size();
            resolved.positions = resolveAdvancedPositions(*item.item, size, axis);
            keepAxis(size, strides[axis]);
        }
        ++axis;
    }
    for (; axis < ndim; ++axis)
    {
        keepAxis(shape[static_cast<int64_t>(axis)], strides[axis]);
    }
    if (resolved.advancedAxis.has_value())
    {
        // NumPy keeps the advanced axis in place only when the integer items and the advanced item are
        // consecutive in the index expression.
        auto isAdvancedLike = [](const ClassifiedItem& item)
        { return item.kind == Kind::ePosition || item.kind == Kind::eAdvanced; };
        const auto first = std::find_if(items.begin(), items.end(), isAdvancedLike);
        const auto last = std::find_if(items.rbegin(), items.rend(), isAdvancedLike).base();
        resolved.advancedAxisFirst = !std::all_of(first, last, isAdvancedLike);
    }
    return resolved;
}

std::vector<int64_t> computeAxisToFront(size_t ndim, size_t axis)
{
    std::vector<int64_t> permutation{ static_cast<int64_t>(axis) };
    for (size_t current = 0; current < ndim; ++current)
    {
        if (current != axis)
        {
            permutation.push_back(static_cast<int64_t>(current));
        }
    }
    return permutation;
}

std::vector<int64_t> computeFrontToAxis(size_t ndim, size_t axis)
{
    std::vector<int64_t> permutation;
    for (size_t current = 1; current <= axis; ++current)
    {
        permutation.push_back(static_cast<int64_t>(current));
    }
    permutation.push_back(0);
    for (size_t current = axis + 1; current < ndim; ++current)
    {
        permutation.push_back(static_cast<int64_t>(current));
    }
    return permutation;
}

} // namespace details
} // namespace array
} // namespace common
} // namespace isaacsim
