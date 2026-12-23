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

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Functions.hpp>
#include <isaacsim/common/array/Index.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/PhysicsFields.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace context
{
namespace local
{
namespace details
{

/** @brief Rows of one name of equal width, one per prim, as a float32 array of shape (prims, width). */
struct PublishedColumn
{
    std::string field;
    std::vector<std::string> paths;
    common::array::Array numbers;

    /**
     * @brief The rows as the stage stores them: a body velocity as its schema type, engine state as `float[]`, also a
     * row of one value.
     */
    common::interfaces::Values toValues() const
    {
        common::interfaces::Values values(numbers);
        const auto type = common::interfaces::details::physicsRowType(field);
        values.setTypeName(type.empty() ? std::string("float[]") : std::string(type));
        return values;
    }

    /** @brief The row of one prim alone. */
    PublishedColumn row(size_t index) const
    {
        const auto first = static_cast<int64_t>(index);
        return { field, { paths[index] }, numbers.at({ common::array::slice(first, first + 1), common::array::slice() }) };
    }

    /** @brief The same rows without those of @p dropped. */
    PublishedColumn without(const std::vector<bool>& dropped) const
    {
        std::vector<std::string> keptPaths;
        std::vector<int64_t> rows;
        for (size_t row = 0; row < paths.size(); ++row)
        {
            if (!dropped[row])
            {
                keptPaths.push_back(paths[row]);
                rows.push_back(static_cast<int64_t>(row));
            }
        }
        return { field, std::move(keptPaths), common::array::take(numbers, rows, 0) };
    }
};

/**
 * @brief The columns that publish one field's engine read: one per row width, in increasing width, each with its rows
 * in path order.
 * @details A DOF row keeps only its articulation's DOFs; a row of no values, or a (field, prim) pair in @p excluded, is
 * left out. When every row of a float32 read is kept whole, the column holds @p data itself, which the store compacts
 * once when strided; otherwise the kept rows are copied once, from @p data's own layout and converted to float32, into
 * a column of their width. Element types other than float32 and float64 are first converted to float32 whole. The
 * store copies what it stores, so a column may share @p data's buffer: @p data must not change while the columns are
 * in use.
 * @param[in] field Published name.
 * @param[in] paths Prim of each row of @p data.
 * @param[in] data CPU tensor of shape (paths, width).
 * @param[in] dofCounts DOF count of each articulation, by prim; must hold every path when @p field is a DOF output.
 * @param[in] excluded (field, prim) pairs to leave out.
 */
inline std::vector<PublishedColumn> packField(const std::string& field,
                                              const std::vector<std::string>& paths,
                                              const common::array::Array& data,
                                              const std::map<std::string, int64_t>& dofCounts,
                                              const std::set<std::pair<std::string, std::string>>& excluded)
{
    namespace array = common::array;
    const auto width = data.shape()[1];
    if (paths.empty() || width <= 0)
    {
        return {};
    }
    // A float32 read whole is the column itself, which the store compacts when strided; anything else is copied row by
    // row below.
    const bool float32 = data.dtype() == array::Dtype::Float32();
    const auto whole = [&] { return PublishedColumn{ field, paths, data }; };
    const bool dof = common::interfaces::details::isDofOutputName(field);
    const auto firstExcluded = excluded.lower_bound({ field, std::string() });
    if (float32 && !dof && (firstExcluded == excluded.end() || firstExcluded->first != field))
    {
        // Not `return { whole() };`, which would copy every path again out of the initializer list.
        std::vector<PublishedColumn> columns;
        columns.push_back(whole());
        return columns;
    }
    std::map<int64_t, std::vector<int64_t>> rowsByWidth;
    for (size_t row = 0; row < paths.size(); ++row)
    {
        const auto rowWidth = dof ? std::min(dofCounts.at(paths[row]), width) : width;
        if (rowWidth > 0 && excluded.count({ field, paths[row] }) == 0)
        {
            rowsByWidth[rowWidth].push_back(static_cast<int64_t>(row));
        }
    }
    // Element types other than float32 and float64, which no engine reads, are converted whole first.
    const bool direct = float32 || data.dtype() == array::Dtype::Float64();
    const auto source = direct || rowsByWidth.empty() ? data : data.toDtype(array::Dtype::Float32());
    const auto rowStride = source.strides()[0];
    const auto columnStride = source.strides()[1];
    std::vector<PublishedColumn> columns;
    for (const auto& [rowWidth, rows] : rowsByWidth)
    {
        if (float32 && rowWidth == width && rows.size() == paths.size())
        {
            columns.push_back(whole());
            continue;
        }
        PublishedColumn column{ field,
                                {},
                                array::empty(array::Shape({ static_cast<int64_t>(rows.size()), rowWidth }),
                                             array::Dtype::Float32()) };
        auto* to = static_cast<float*>(column.numbers.data());
        const auto copyRows = [&](const auto* from)
        {
            for (const auto row : rows)
            {
                column.paths.push_back(paths[static_cast<size_t>(row)]);
                for (int64_t index = 0; index < rowWidth; ++index)
                {
                    *to++ = static_cast<float>(from[row * rowStride + index * columnStride]);
                }
            }
        };
        if (source.dtype() == array::Dtype::Float64())
        {
            copyRows(static_cast<const double*>(source.data()));
        }
        else
        {
            copyRows(static_cast<const float*>(source.data()));
        }
        columns.push_back(std::move(column));
    }
    return columns;
}

} // namespace details
} // namespace local
} // namespace context
} // namespace isaacsim
