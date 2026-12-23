// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <algorithm>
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

/** @brief Homogeneous world-coordinate uncertainty, or a request to retain the mesh unconditionally. */
struct CullingBounds
{
    float uncertainty[4]{};
    bool conservative = true;
};

/**
 * @brief Bound floating-point transform uncertainty for conservative camera visibility tests.
 * @param[in] localLower Object-space lower bounds of the uploaded float vertices.
 * @param[in] localUpper Object-space upper bounds of the uploaded float vertices.
 * @param[in] world Composed USD row-vector world matrix, transposed when uploaded as a column-vector model matrix.
 * @return Finite, upward-rounded uncertainty for ordinary affine transforms. Extreme, non-affine, invalid or
 * subnormal inputs request unconditional retention.
 */
inline CullingBounds computeCullingBounds(const float (&localLower)[3],
                                          const float (&localUpper)[3],
                                          const double (&world)[16]) noexcept
{
    CullingBounds result;
    double localMaximum[4] = { 0.0, 0.0, 0.0, 1.0 };
    const double normalMinimum = std::numeric_limits<float>::min();
    for (size_t axis = 0; axis < 3; ++axis)
    {
        if (!std::isfinite(localLower[axis]) || !std::isfinite(localUpper[axis]) || localLower[axis] > localUpper[axis])
        {
            return result;
        }
        const double lowerMagnitude = std::fabs(static_cast<double>(localLower[axis]));
        const double upperMagnitude = std::fabs(static_cast<double>(localUpper[axis]));
        localMaximum[axis] = std::max(lowerMagnitude, upperMagnitude);
        // GPU flush-to-zero behavior is not bounded by a relative float rounding estimate.
        if (localMaximum[axis] > 1.0e12 || (lowerMagnitude > 0.0 && lowerMagnitude < normalMinimum) ||
            (upperMagnitude > 0.0 && upperMagnitude < normalMinimum))
        {
            return result;
        }
        localMaximum[axis] = std::max(1.0, localMaximum[axis]);
    }
    for (const double value : world)
    {
        const double magnitude = std::fabs(value);
        if (!std::isfinite(value) || magnitude > std::numeric_limits<float>::max() ||
            (magnitude > 0.0 && magnitude < normalMinimum))
        {
            return result;
        }
    }
    if (world[3] != 0.0 || world[7] != 0.0 || world[11] != 0.0 || world[15] != 1.0)
    {
        return result;
    }
    for (size_t row = 0; row < 4; ++row)
    {
        double magnitude = 0.0;
        for (size_t column = 0; column < 4; ++column)
        {
            magnitude += std::fabs(world[column * 4 + row]) * localMaximum[column];
        }
        if (magnitude > 1.0e20)
        {
            return result;
        }
        // Cover conversion, CPU matrix composition, GPU vertex products, and the float world-bound conversion.
        const double uncertainty = 128.0 * std::numeric_limits<float>::epsilon() * std::max(1.0, magnitude);
        if (!std::isfinite(uncertainty) || uncertainty >= std::numeric_limits<float>::max())
        {
            return result;
        }
        const float rounded = std::nextafter(static_cast<float>(uncertainty), std::numeric_limits<float>::infinity());
        if (!std::isfinite(rounded))
        {
            return result;
        }
        result.uncertainty[row] = rounded;
    }
    result.conservative = false;
    return result;
}

} // namespace details
} // namespace gl
} // namespace lite
} // namespace rendering
} // namespace isaacsim
