// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>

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

/** @brief Test world bounds against the OpenGL clip volume of one camera. */
class CameraFrustum
{
public:
    /**
     * @brief Extract clip planes from a row-major world-to-clip matrix; extreme numeric ranges disable rejection.
     * @param[in] projectionView Matrix mapping world column vectors to OpenGL clip coordinates.
     */
    explicit CameraFrustum(const float (&projectionView)[16])
    {
        for (const float value : projectionView)
        {
            if (!std::isfinite(value) || std::fabs(value) > 1.0e12f || std::fpclassify(value) == FP_SUBNORMAL)
            {
                return;
            }
        }
        for (size_t axis = 0; axis < 3; ++axis)
        {
            for (size_t side = 0; side < 2; ++side)
            {
                auto& plane = m_planes[2 * axis + side];
                const double sign = side == 0 ? 1.0 : -1.0;
                for (size_t component = 0; component < 4; ++component)
                {
                    plane[component] = static_cast<double>(projectionView[12 + component]) +
                                       sign * static_cast<double>(projectionView[4 * axis + component]);
                    m_errorWeights[2 * axis + side][component] =
                        std::fabs(static_cast<double>(projectionView[12 + component])) +
                        std::fabs(static_cast<double>(projectionView[4 * axis + component]));
                }
                if (plane[0] == 0.0 && plane[1] == 0.0 && plane[2] == 0.0)
                {
                    return;
                }
            }
        }
        m_valid = true;
    }

    /**
     * @brief Keep bounds that intersect or touch the clip volume, including invalid bounds or clip planes.
     * @param[in] lower World-space minimum coordinates.
     * @param[in] upper World-space maximum coordinates.
     * @param[in] uncertainty Optional four-component world-homogeneous error bounds for float model/MVP evaluation.
     *                       Invalid error bounds retain the geometry.
     * @return False only when a clip plane excludes the complete bounds with a floating-point margin.
     */
    bool intersectsBounds(const float (&lower)[3], const float (&upper)[3], const float* uncertainty = nullptr) const
    {
        if (!m_valid)
        {
            return true;
        }
        for (size_t axis = 0; axis < 3; ++axis)
        {
            if (!std::isfinite(lower[axis]) || !std::isfinite(upper[axis]) || lower[axis] > upper[axis])
            {
                return true;
            }
        }
        if (uncertainty)
        {
            for (size_t component = 0; component < 4; ++component)
            {
                if (!std::isfinite(uncertainty[component]) || uncertainty[component] < 0.0f)
                {
                    return true;
                }
            }
        }
        for (size_t index = 0; index < m_planes.size(); ++index)
        {
            const auto& plane = m_planes[index];
            double maximum = plane[3];
            double magnitude = std::fabs(plane[3]);
            for (size_t axis = 0; axis < 3; ++axis)
            {
                const double term = plane[axis] * (plane[axis] >= 0.0 ? upper[axis] : lower[axis]);
                maximum += term;
                magnitude += std::fabs(term);
            }
            // Bounds and GPU matrices are floats; keep the rounding band around each plane.
            double margin = 64.0 * std::numeric_limits<float>::epsilon() * std::max(1.0, magnitude);
            if (uncertainty)
            {
                for (size_t component = 0; component < 4; ++component)
                {
                    margin += m_errorWeights[index][component] * uncertainty[component];
                }
            }
            if (maximum < -margin)
            {
                return false;
            }
        }
        return true;
    }

private:
    std::array<std::array<double, 4>, 6> m_planes{};
    std::array<std::array<double, 4>, 6> m_errorWeights{};
    bool m_valid = false;
};

} // namespace details
} // namespace gl
} // namespace lite
} // namespace rendering
} // namespace isaacsim
