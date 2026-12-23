// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include "gl/Scene.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace isaacsim::rendering::lite::gl::details
{

/**
 * @brief Update selected mesh worlds atomically after validating the complete input.
 * @param[in,out] scene Resident meshes and world bounds.
 * @param[in] indices Mesh indices, or null for dense mesh order.
 * @param[in] worlds Row-major matrices, with 16 doubles per row.
 * @param[in] count Number of rows. A nonempty dense update includes every mesh.
 * @return Null on success; an error description on invalid input, with the scene unchanged.
 */
inline const char* applyMeshTransforms(Scene& scene, const int32_t* indices, const double* worlds, size_t count)
{
    if (scene.nmeshes < 0 || (count && (!worlds || !scene.meshes)) ||
        (count && !indices && count != static_cast<size_t>(scene.nmeshes)))
    {
        return "transform batch does not match the resident mesh set";
    }
    for (size_t row = 0; row < count; ++row)
    {
        const auto index = indices ? indices[row] : static_cast<int32_t>(row);
        if (index < 0 || index >= scene.nmeshes)
        {
            return "transform batch mesh index out of range";
        }
        for (size_t component = 0; component < 16; ++component)
        {
            if (!std::isfinite(worlds[row * 16 + component]))
            {
                return "transform batch contains a non-finite matrix";
            }
        }
    }

    bool reduce = false;
    for (size_t row = 0; row < count; ++row)
    {
        auto& mesh = scene.meshes[indices ? indices[row] : static_cast<int32_t>(row)];
        const double* world = worlds + row * 16;
        if (!mesh.path || std::memcmp(mesh.worldXform, world, sizeof(mesh.worldXform)) == 0)
        {
            continue;
        }
        float lo[3] = { 1e30f, 1e30f, 1e30f };
        float hi[3] = { -1e30f, -1e30f, -1e30f };
        for (int corner = 0; corner < 8; ++corner)
        {
            const double point[3] = { (corner & 1) ? mesh.localBoundsMax[0] : mesh.localBoundsMin[0],
                                      (corner & 2) ? mesh.localBoundsMax[1] : mesh.localBoundsMin[1],
                                      (corner & 4) ? mesh.localBoundsMax[2] : mesh.localBoundsMin[2] };
            for (int axis = 0; axis < 3; ++axis)
            {
                const float value = static_cast<float>(point[0] * world[axis] + point[1] * world[4 + axis] +
                                                       point[2] * world[8 + axis] + world[12 + axis]);
                lo[axis] = std::min(lo[axis], value);
                hi[axis] = std::max(hi[axis], value);
            }
        }
        if (mesh.visible && !mesh.isProtoOnly && mesh.nvertices > 0)
        {
            for (int axis = 0; axis < 3; ++axis)
            {
                // Only moving an existing extremum inward requires visiting the
                // other resident boxes. Outward motion extends the cached bound.
                reduce |= (mesh.boundsMin[axis] <= scene.boundsMin[axis] && lo[axis] > mesh.boundsMin[axis]) ||
                          (mesh.boundsMax[axis] >= scene.boundsMax[axis] && hi[axis] < mesh.boundsMax[axis]);
                scene.boundsMin[axis] = std::min(scene.boundsMin[axis], lo[axis]);
                scene.boundsMax[axis] = std::max(scene.boundsMax[axis], hi[axis]);
            }
        }
        std::memcpy(mesh.worldXform, world, sizeof(mesh.worldXform));
        std::memcpy(mesh.boundsMin, lo, sizeof(lo));
        std::memcpy(mesh.boundsMax, hi, sizeof(hi));
    }
    if (reduce)
    {
        float lo[3] = { 1e30f, 1e30f, 1e30f };
        float hi[3] = { -1e30f, -1e30f, -1e30f };
        for (int32_t index = 0; index < scene.nmeshes; ++index)
        {
            const auto& mesh = scene.meshes[index];
            if (!mesh.path || !mesh.visible || mesh.isProtoOnly || mesh.nvertices <= 0)
            {
                continue;
            }
            for (int axis = 0; axis < 3; ++axis)
            {
                lo[axis] = std::min(lo[axis], mesh.boundsMin[axis]);
                hi[axis] = std::max(hi[axis], mesh.boundsMax[axis]);
            }
        }
        std::memcpy(scene.boundsMin, lo, sizeof(lo));
        std::memcpy(scene.boundsMax, hi, sizeof(hi));
    }
    return nullptr;
}

} // namespace isaacsim::rendering::lite::gl::details
