// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "SpatialIndex.hpp"

#include "CameraFrustum.hpp"

#include <isaacsim/common/profiling/Profiling.hpp>

#include <algorithm>
#include <cmath>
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
namespace
{
bool canCull(const SpatialBounds& bounds)
{
    if (bounds.conservative)
    {
        return false;
    }
    for (size_t axis = 0; axis < 3; ++axis)
    {
        if (!std::isfinite(bounds.lower[axis]) || !std::isfinite(bounds.upper[axis]) ||
            bounds.lower[axis] > bounds.upper[axis])
        {
            return false;
        }
    }
    for (const float error : bounds.uncertainty)
    {
        if (!std::isfinite(error) || error < 0.0f)
        {
            return false;
        }
    }
    return true;
}

void extend(SpatialBounds& destination, const SpatialBounds& source)
{
    for (size_t axis = 0; axis < 3; ++axis)
    {
        destination.lower[axis] = std::min(destination.lower[axis], source.lower[axis]);
        destination.upper[axis] = std::max(destination.upper[axis], source.upper[axis]);
    }
    for (size_t component = 0; component < 4; ++component)
    {
        destination.uncertainty[component] = std::max(destination.uncertainty[component], source.uncertainty[component]);
    }
}
} // namespace

void SpatialIndex::build(const std::vector<SpatialBounds>& bounds)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.rendering.lite.gl");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "SpatialIndex.build");
    SpatialIndex rebuilt;
    rebuilt.m_bounds = bounds;
    rebuilt.m_order.reserve(bounds.size());
    for (size_t index = 0; index < bounds.size(); ++index)
    {
        if (canCull(bounds[index]))
        {
            rebuilt.m_order.push_back(index);
        }
        else
        {
            rebuilt.m_conservative.push_back(index);
        }
    }
    if (!rebuilt.m_order.empty())
    {
        rebuilt._buildNode(0, rebuilt.m_order.size());
    }
    // Allocation failures leave the previous hierarchy intact rather than publishing a partial mesh census.
    m_bounds.swap(rebuilt.m_bounds);
    m_order.swap(rebuilt.m_order);
    m_conservative.swap(rebuilt.m_conservative);
    m_nodes.swap(rebuilt.m_nodes);
}

size_t SpatialIndex::_buildNode(size_t first, size_t count)
{
    const size_t index = m_nodes.size();
    m_nodes.emplace_back();
    m_nodes[index].first = first;
    m_nodes[index].count = count;
    _updateNode(index);
    if (count <= 8)
    {
        return index;
    }
    const auto bounds = m_nodes[index].bounds;
    size_t axis = 0;
    for (size_t candidate = 1; candidate < 3; ++candidate)
    {
        if (static_cast<double>(bounds.upper[candidate]) - bounds.lower[candidate] >
            static_cast<double>(bounds.upper[axis]) - bounds.lower[axis])
        {
            axis = candidate;
        }
    }
    const size_t middle = first + count / 2;
    std::nth_element(m_order.begin() + first, m_order.begin() + middle, m_order.begin() + first + count,
                     [&](size_t left, size_t right)
                     {
                         const auto& a = m_bounds[left];
                         const auto& b = m_bounds[right];
                         const double centerA = static_cast<double>(a.lower[axis]) + a.upper[axis];
                         const double centerB = static_cast<double>(b.lower[axis]) + b.upper[axis];
                         return centerA < centerB || (centerA == centerB && left < right);
                     });
    const size_t left = _buildNode(first, middle - first);
    const size_t right = _buildNode(middle, first + count - middle);
    m_nodes[index].left = left;
    m_nodes[index].right = right;
    m_nodes[index].count = 0;
    return index;
}

void SpatialIndex::_updateNode(size_t index)
{
    auto& node = m_nodes[index];
    if (node.count)
    {
        node.bounds = m_bounds[m_order[node.first]];
        for (size_t offset = 1; offset < node.count; ++offset)
        {
            extend(node.bounds, m_bounds[m_order[node.first + offset]]);
        }
    }
    else
    {
        node.bounds = m_nodes[node.left].bounds;
        extend(node.bounds, m_nodes[node.right].bounds);
    }
}

void SpatialIndex::refit(const std::vector<SpatialBounds>& bounds)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.rendering.lite.gl");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "SpatialIndex.refit");
    bool rebuild = bounds.size() != m_bounds.size();
    for (size_t index = 0; !rebuild && index < bounds.size(); ++index)
    {
        rebuild = canCull(bounds[index]) != canCull(m_bounds[index]);
    }
    if (rebuild)
    {
        build(bounds);
        return;
    }
    m_bounds = bounds;
    // Parents precede their children, so a reverse traversal refreshes children before their parent.
    for (size_t index = m_nodes.size(); index > 0; --index)
    {
        _updateNode(index - 1);
    }
}

void SpatialIndex::query(const CameraFrustum& frustum, std::vector<uint8_t>& visible) const
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.rendering.lite.gl");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "SpatialIndex.query");
    visible.assign(m_bounds.size(), 0);
    for (const size_t index : m_conservative)
    {
        visible[index] = 1;
    }
    if (!m_nodes.empty())
    {
        _queryNode(0, frustum, visible);
    }
}

void SpatialIndex::_queryNode(size_t index, const CameraFrustum& frustum, std::vector<uint8_t>& visible) const
{
    const auto& node = m_nodes[index];
    if (!frustum.intersectsBounds(node.bounds.lower, node.bounds.upper, node.bounds.uncertainty))
    {
        return;
    }
    if (node.count)
    {
        for (size_t offset = 0; offset < node.count; ++offset)
        {
            const size_t mesh = m_order[node.first + offset];
            visible[mesh] =
                frustum.intersectsBounds(m_bounds[mesh].lower, m_bounds[mesh].upper, m_bounds[mesh].uncertainty) ? 1 : 0;
        }
    }
    else
    {
        _queryNode(node.left, frustum, visible);
        _queryNode(node.right, frustum, visible);
    }
}

size_t SpatialIndex::size() const
{
    return m_bounds.size();
}

} // namespace details
} // namespace gl
} // namespace lite
} // namespace rendering
} // namespace isaacsim
