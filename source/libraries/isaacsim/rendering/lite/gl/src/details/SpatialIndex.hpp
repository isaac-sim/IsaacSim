// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include "CameraFrustum.hpp"

#include <cstddef>
#include <cstdint>
#include <vector>

namespace isaacsim
{
namespace rendering
{
namespace lite
{
namespace gl
{
namespace details
{

/** @brief World bounds for one source mesh, optionally retained regardless of its bounds. */
struct SpatialBounds
{
    float lower[3]{};
    float upper[3]{};
    bool conservative = false;
    float uncertainty[4]{};
};

/** @brief Retain mesh identities in a balanced hierarchy for conservative camera visibility queries. */
class SpatialIndex
{
public:
    /**
     * @brief Replace the hierarchy with the supplied source-order bounds.
     * @param[in] bounds World bounds, including conservative or invalid bounds that must always survive.
     * @throws std::bad_alloc If the hierarchy cannot be allocated.
     */
    void build(const std::vector<SpatialBounds>& bounds);

    /**
     * @brief Refresh bounds while retaining the existing partition when possible.
     * @param[in] bounds Current source-order bounds. Size or conservative classification changes rebuild the hierarchy.
     * @throws std::bad_alloc If a replacement hierarchy cannot be allocated.
     */
    void refit(const std::vector<SpatialBounds>& bounds);

    /**
     * @brief Mark source meshes whose bounds may intersect the camera.
     * @param[in] frustum Current camera clip volume.
     * @param[out] visible One byte per source mesh; nonzero retains the mesh. Invalid bounds are always retained.
     * @throws std::bad_alloc If the output cannot be allocated.
     */
    void query(const CameraFrustum& frustum, std::vector<uint8_t>& visible) const;

    /**
     * @brief Return the number of source meshes, including conservative entries.
     * @return Number of bounds supplied by the most recent successful build or refit.
     */
    size_t size() const;

private:
    struct Node
    {
        SpatialBounds bounds;
        size_t first = 0;
        size_t count = 0;
        size_t left = 0;
        size_t right = 0;
    };

    size_t _buildNode(size_t first, size_t count);
    void _updateNode(size_t node);
    void _queryNode(size_t node, const CameraFrustum& frustum, std::vector<uint8_t>& visible) const;

    std::vector<SpatialBounds> m_bounds;
    std::vector<size_t> m_order;
    std::vector<size_t> m_conservative;
    std::vector<Node> m_nodes;
};

} // namespace details
} // namespace gl
} // namespace lite
} // namespace rendering
} // namespace isaacsim
