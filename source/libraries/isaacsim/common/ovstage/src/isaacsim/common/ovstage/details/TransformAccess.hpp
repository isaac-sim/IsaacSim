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

#include "TransformMath.hpp"

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Functions.hpp>
#include <isaacsim/common/array/Index.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>

#include <algorithm>
#include <exception>
#include <new>
#include <numeric>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace isaacsim::common::ovstage::details
{

inline void validateRotationFormat(const std::string& rotationFormat)
{
    if (rotationFormat != "xyzw" && rotationFormat != "wxyz")
    {
        throw std::invalid_argument("'rotation_format' must be 'xyzw' or 'wxyz', got '" + rotationFormat + "'");
    }
}

inline array::Array toBackendOrientations(const array::Array& orientations, const std::string& rotationFormat)
{
    return rotationFormat == "wxyz" ? array::take(orientations, { 1, 2, 3, 0 }, -1) : orientations;
}

inline array::Array fromBackendOrientations(const array::Array& orientations, const std::string& rotationFormat)
{
    return rotationFormat == "wxyz" ? array::take(orientations, { 3, 0, 1, 2 }, -1) : orientations;
}

// Transforms are read and written as OVStage stores them, which every context serves: a local matrix per prim, the
// world matrix the stage derives from the local matrices, and whether a prim resets the transform stack.
constexpr std::string_view g_kLocalMatrix = "omni:xform";
constexpr std::string_view g_kWorldMatrix = "omni:fabric:worldMatrix";
constexpr std::string_view g_kResetXformStack = "omni:resetXformStack";

/** @brief Path of a prim's parent; the parent of a root prim is the pseudo-root "/". */
inline std::string parentOf(const std::string& path)
{
    const auto separator = path.rfind('/');
    return separator == 0 || separator == std::string::npos ? std::string("/") : path.substr(0, separator);
}

/** @brief Expands a single row, or one row per prim, of @p components numbers to @p rows rows. */
inline std::vector<double> expandRows(const array::Array& values, size_t rows, int64_t components)
{
    return values.reshape(array::Shape({ int64_t{ -1 }, components }))
        .broadcastTo(array::Shape({ static_cast<int64_t>(rows), components }))
        .flatten()
        .get<std::vector<double>>();
}

/** @brief Converts read values to one matrix per prim; a context may return rows of 16 numbers or 4x4 blocks. */
inline std::vector<Matrix> toMatrices(const interfaces::Values& values, size_t count, std::string_view attribute)
{
    const auto* numeric = std::get_if<array::Array>(&values.getStorage());
    if (!numeric || numeric->size() != count * 16)
    {
        throw std::runtime_error("Attribute '" + std::string(attribute) + "' does not hold one 4x4 matrix per prim");
    }
    const auto numbers = numeric->flatten().get<std::vector<double>>();
    std::vector<Matrix> matrices(count);
    for (size_t row = 0; row < count; ++row)
    {
        std::copy_n(numbers.data() + row * 16, 16, matrices[row].data());
    }
    return matrices;
}

/** @brief Whether a read failed because a prim has no value of the attribute, or does not exist. */
template <class T>
inline bool isNotFound(const interfaces::Result<T>& result)
{
    return !result && interfaces::details::isAbsent(result.getError());
}

/** @brief Writes one local matrix per selected prim. */
inline void writeLocalMatrices(interfaces::IData& data, const interfaces::Query& paths, const std::vector<Matrix>& matrices)
{
    std::vector<double> numbers;
    numbers.reserve(matrices.size() * 16);
    for (const auto& matrix : matrices)
    {
        numbers.insert(numbers.end(), matrix.begin(), matrix.end());
    }
    interfaces::Values values(
        array::Array(numbers).reshape(array::Shape({ static_cast<int64_t>(matrices.size()), int64_t{ 16 } })));
    // A context that checks the stored type, as a simulation's world state does, needs it to store 16 numbers a row.
    values.setTypeName("matrix4d");
    data.write(paths, g_kLocalMatrix, std::move(values)).getValue();
}

/** @brief Converts read values to one flag per prim. */
inline std::vector<bool> toFlags(const interfaces::Values& values, size_t count)
{
    const auto* numeric = std::get_if<array::Array>(&values.getStorage());
    if (!numeric || numeric->size() != count)
    {
        throw std::runtime_error("Attribute '" + std::string(g_kResetXformStack) + "' does not hold one flag per prim");
    }
    return numeric->flatten().get<std::vector<bool>>();
}

/**
 * @brief Reads transforms as a stage derives them, for prims that lack some of the transform attributes.
 * @details A prim may have no stored transform, such as one defined on an OVStage stage without transform ops, or a
 *          Scope. As OVStage derives world matrices, a missing local matrix is the identity, a missing reset flag is
 *          false, and a missing world matrix is the local matrix composed with the parent's world matrix (or the local
 *          matrix alone when the prim resets the transform stack); the pseudo-root's world matrix is the identity.
 *          A reader caches what it reads, so it reads each prim's values at most once.
 */
class TransformReader
{
public:
    explicit TransformReader(const interfaces::IData& data) : m_data(data)
    {
    }

    /** @brief Local matrices of the selected prims, @p paths being the selection's paths. */
    std::vector<Matrix> locals(const interfaces::Query& query, const std::vector<std::string>& paths)
    {
        return _readAll(query, paths, g_kLocalMatrix, m_locals, [this](const std::string& path) { return _local(path); });
    }

    /** @brief World matrices of the selected prims, @p paths being the selection's paths. */
    std::vector<Matrix> worlds(const interfaces::Query& query, const std::vector<std::string>& paths)
    {
        return _readAll(query, paths, g_kWorldMatrix, m_worlds, [this](const std::string& path) { return world(path); });
    }

    /** @brief Whether each selected prim resets the transform stack, @p paths being the selection's paths. */
    std::vector<bool> resets(const interfaces::Query& query, const std::vector<std::string>& paths)
    {
        auto read = m_data.read(query, g_kResetXformStack);
        if (!isNotFound(read))
        {
            auto flags = toFlags(std::move(read).getValue(), paths.size());
            for (size_t row = 0; row < paths.size(); ++row)
            {
                m_resets.emplace(paths[row], flags[row]);
            }
            return flags;
        }
        std::vector<bool> flags;
        flags.reserve(paths.size());
        for (const auto& path : paths)
        {
            flags.push_back(reset(path));
        }
        return flags;
    }

    /** @brief Whether one prim resets the transform stack; a prim without the flag does not. */
    bool reset(const std::string& path)
    {
        if (const auto found = m_resets.find(path); found != m_resets.end())
        {
            return found->second;
        }
        auto read = m_data.read(interfaces::Query(path), g_kResetXformStack);
        const bool flag = !isNotFound(read) && toFlags(std::move(read).getValue(), 1).front();
        return m_resets.emplace(path, flag).first->second;
    }

    /** @brief World matrix of one prim, or of the pseudo-root. */
    Matrix world(const std::string& path)
    {
        if (path == "/")
        {
            return details::identityMatrix();
        }
        if (const auto found = m_worlds.find(path); found != m_worlds.end())
        {
            return found->second;
        }
        auto matrix = _readOne(path, g_kWorldMatrix);
        if (!matrix)
        {
            const Matrix own = _local(path);
            matrix = reset(path) ? own : details::multiply(own, world(parentOf(path)));
        }
        return m_worlds.emplace(path, *matrix).first->second;
    }

private:
    template <class Resolve>
    std::vector<Matrix> _readAll(const interfaces::Query& query,
                                 const std::vector<std::string>& paths,
                                 std::string_view attribute,
                                 std::unordered_map<std::string, Matrix>& cache,
                                 Resolve&& resolve)
    {
        auto read = m_data.read(query, attribute);
        if (!isNotFound(read))
        {
            auto matrices = toMatrices(std::move(read).getValue(), paths.size(), attribute);
            for (size_t row = 0; row < paths.size(); ++row)
            {
                cache.emplace(paths[row], matrices[row]);
            }
            return matrices;
        }
        // Some prims have no value: resolve each one.
        std::vector<Matrix> matrices;
        matrices.reserve(paths.size());
        for (const auto& path : paths)
        {
            matrices.push_back(resolve(path));
        }
        return matrices;
    }

    std::optional<Matrix> _readOne(const std::string& path, std::string_view attribute) const
    {
        auto read = m_data.read(interfaces::Query(path), attribute);
        if (isNotFound(read))
        {
            return std::nullopt;
        }
        return toMatrices(std::move(read).getValue(), 1, attribute).front();
    }

    Matrix _local(const std::string& path)
    {
        if (const auto found = m_locals.find(path); found != m_locals.end())
        {
            return found->second;
        }
        return m_locals.emplace(path, _readOne(path, g_kLocalMatrix).value_or(details::identityMatrix())).first->second;
    }

    const interfaces::IData& m_data;
    std::unordered_map<std::string, Matrix> m_locals;
    std::unordered_map<std::string, Matrix> m_worlds;
    std::unordered_map<std::string, bool> m_resets;
};

/** @brief Splits transforms into positions (N,3) and quaternions (N,4) in @p rotationFormat order. */
inline std::tuple<array::Array, array::Array> toPoses(const std::vector<Matrix>& matrices,
                                                      const std::string& rotationFormat)
{
    std::vector<double> positions;
    std::vector<double> orientations;
    positions.reserve(matrices.size() * 3);
    orientations.reserve(matrices.size() * 4);
    for (const auto& matrix : matrices)
    {
        const auto trs = details::decompose(matrix);
        positions.insert(positions.end(), trs.translation.begin(), trs.translation.end());
        orientations.insert(orientations.end(), trs.orientation.begin(), trs.orientation.end());
    }
    const auto rows = static_cast<int64_t>(matrices.size());
    return { array::Array(positions).reshape(array::Shape({ rows, int64_t{ 3 } })),
             fromBackendOrientations(
                 array::Array(orientations).reshape(array::Shape({ rows, int64_t{ 4 } })), rotationFormat) };
}

/**
 * @brief Replaces the translation and/or orientation of transforms, keeping their scale.
 * @param[in] matrices       Transforms to edit.
 * @param[in] translations   Translations (a single row or one per transform), or no value to keep them.
 * @param[in] orientations   Quaternions in @p rotationFormat order (a single row or one per transform), or no value
 *                           to keep them.
 * @param[in] rotationFormat Component order of @p orientations.
 * @return The edited transforms.
 */
inline std::vector<Matrix> replacePoses(const std::vector<Matrix>& matrices,
                                        const std::optional<array::Array>& translations,
                                        const std::optional<array::Array>& orientations,
                                        const std::string& rotationFormat)
{
    const size_t count = matrices.size();
    const auto translationRows = translations ? expandRows(*translations, count, 3) : std::vector<double>();
    const auto orientationRows =
        orientations ?
            expandRows(toBackendOrientations(
                           orientations->reshape(array::Shape({ int64_t{ -1 }, int64_t{ 4 } })), rotationFormat),
                       count, 4) :
            std::vector<double>();
    std::vector<Matrix> result(count);
    for (size_t row = 0; row < count; ++row)
    {
        auto trs = details::decompose(matrices[row]);
        if (translations)
        {
            std::copy_n(translationRows.data() + row * 3, 3, trs.translation.data());
        }
        if (orientations)
        {
            std::copy_n(orientationRows.data() + row * 4, 4, trs.orientation.data());
        }
        result[row] = details::compose(trs);
    }
    return result;
}

/** @brief Write selected world poses through the local matrices that determine them. */
inline void writeWorldPoses(interfaces::IData& data,
                            const interfaces::Query& query,
                            const std::vector<std::string>& paths,
                            const std::optional<array::Array>& positions,
                            const std::optional<array::Array>& orientations,
                            const std::string& rotationFormat)
{
    TransformReader reader(data);
    const auto worlds = reader.worlds(query, paths);
    const auto currentLocals = reader.locals(query, paths);
    const auto resets = reader.resets(query, paths);
    // The world transforms to reach: the current ones with the given components replaced.
    const auto desired = replacePoses(worlds, positions, orientations, rotationFormat);
    // Read the parents' world matrices in one batch where the context has them.
    std::vector<std::string> parentPaths;
    std::unordered_set<std::string> seenParents;
    for (const auto& path : paths)
    {
        auto parent = parentOf(path);
        if (parent != "/" && seenParents.insert(parent).second)
        {
            parentPaths.push_back(std::move(parent));
        }
    }
    if (!parentPaths.empty())
    {
        (void)reader.worlds(interfaces::Query(parentPaths), parentPaths);
    }
    std::unordered_map<std::string, size_t> selected;
    for (size_t row = 0; row < paths.size(); ++row)
    {
        selected.emplace(paths[row], row);
    }
    // Ancestors first, so that a selected descendant is placed relative to its ancestor's new world transform.
    std::vector<size_t> order(paths.size());
    std::iota(order.begin(), order.end(), size_t{ 0 });
    std::stable_sort(order.begin(), order.end(),
                     [&paths](size_t first, size_t second)
                     {
                         return std::count(paths[first].begin(), paths[first].end(), '/') <
                                std::count(paths[second].begin(), paths[second].end(), '/');
                     });
    std::vector<Matrix> locals(paths.size());
    std::vector<Matrix> newWorlds(paths.size());
    for (const size_t row : order)
    {
        const auto& path = paths[row];
        // A prim that resets the transform stack ignores its ancestors' transforms.
        Matrix parent = details::identityMatrix();
        bool parentMoves = false;
        if (!resets[row])
        {
            parent = reader.world(parentOf(path));
            // A selected ancestor moves this prim's parent with it, unless a prim between them resets the stack.
            for (auto ancestor = parentOf(path); ancestor != "/"; ancestor = parentOf(ancestor))
            {
                if (const auto found = selected.find(ancestor); found != selected.end())
                {
                    const auto inverse = details::invertAffine(worlds[found->second]);
                    if (!inverse)
                    {
                        throw std::runtime_error("The world transform of '" + ancestor + "' is singular");
                    }
                    parent = details::multiply(details::multiply(parent, *inverse), newWorlds[found->second]);
                    parentMoves = true;
                    break;
                }
                if (reader.reset(ancestor))
                {
                    break;
                }
            }
        }
        const auto inverseParent = details::invertAffine(parent);
        if (!inverseParent)
        {
            throw std::runtime_error("The world transform of the parent of '" + path + "' is singular");
        }
        Matrix local = currentLocals[row];
        if (orientations || parentMoves)
        {
            // Rotate the prim to reach the world orientation, keeping its local scale.
            auto trs = details::decompose(details::multiply(desired[row], *inverseParent));
            trs.scale = details::decompose(currentLocals[row]).scale;
            local = details::compose(trs);
        }
        else
        {
            // Only the position changes: move the local translation, leaving the rotation and scale as they are.
            const Matrix moved = details::multiply(desired[row], *inverseParent);
            std::copy_n(moved.data() + 12, 3, local.data() + 12);
        }
        locals[row] = local;
        newWorlds[row] = details::multiply(local, parent);
    }
    writeLocalMatrices(data, query, locals);
}

/**
 * @brief Read row-major world poses as (x, y, z, qx, qy, qz, qw) for the supplied paths.
 * @details The poses are float32, as physics engines report them.
 */
inline interfaces::Result<interfaces::Values> readPackedWorldPoses(const interfaces::IData& data,
                                                                   const std::vector<std::string>& paths)
{
    try
    {
        std::vector<double> rows;
        rows.reserve(paths.size() * 7);
        if (!paths.empty())
        {
            const auto matrices = TransformReader(data).worlds(interfaces::Query(paths), paths);
            for (const auto& matrix : matrices)
            {
                const auto trs = decompose(matrix);
                rows.insert(rows.end(), trs.translation.begin(), trs.translation.end());
                rows.insert(rows.end(), trs.orientation.begin(), trs.orientation.end());
            }
        }
        return interfaces::Values(array::Array(std::move(rows))
                                      .reshape(array::Shape({ static_cast<int64_t>(paths.size()), int64_t{ 7 } }))
                                      .toDtype(array::Dtype::Float32()));
    }
    catch (const interfaces::StatusError& error)
    {
        return interfaces::Unexpected(error.getStatus());
    }
    catch (const std::runtime_error& error)
    {
        return interfaces::Unexpected(interfaces::Status{ interfaces::StatusCode::eInvalidArgument, error.what() });
    }
}

/** @brief Write packed world poses to the selected prims while preserving their local scale. */
inline interfaces::Result<void> writePackedWorldPoses(interfaces::IData& data,
                                                      const std::vector<std::string>& paths,
                                                      const array::Array& values)
{
    if (values.ndim() != 2 || (values.shape()[1] != 3 && values.shape()[1] != 4 && values.shape()[1] != 7) ||
        (values.shape()[0] != static_cast<int64_t>(paths.size()) && values.shape()[0] != 1))
    {
        return interfaces::Unexpected(interfaces::Status{ interfaces::StatusCode::eInvalidArgument,
                                                          "Expected world positions, quaternions, or complete poses" });
    }
    try
    {
        if (!paths.empty())
        {
            const auto width = values.shape()[1];
            std::optional<array::Array> positions;
            std::optional<array::Array> orientations;
            if (width != 4)
            {
                positions = values.at({ array::slice(), array::slice(0, 3) });
            }
            if (width != 3)
            {
                orientations = values.at({ array::slice(), array::slice(width - 4, width) });
            }
            writeWorldPoses(data, interfaces::Query(paths), paths, positions, orientations, "xyzw");
        }
        return {};
    }
    catch (const interfaces::StatusError& error)
    {
        return interfaces::Unexpected(error.getStatus());
    }
    catch (const std::bad_alloc&)
    {
        throw;
    }
    catch (const std::exception& error)
    {
        return interfaces::Unexpected(interfaces::Status{ interfaces::StatusCode::eInvalidArgument, error.what() });
    }
}

} // namespace isaacsim::common::ovstage::details
