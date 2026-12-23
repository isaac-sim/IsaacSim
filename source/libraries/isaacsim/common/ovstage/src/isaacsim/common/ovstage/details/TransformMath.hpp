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

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <optional>

namespace isaacsim::common::ovstage::details
{

/// Pi for angle math (C++17 has no @c std::numbers::pi).
constexpr double g_kPi = 3.14159265358979323846;

/**
 * @brief Row-major 4x4 transform in USD's row-vector convention: the first three rows are the scaled, rotated axes
 * and the last row is the translation, as OVStage stores @c omni:xform and @c omni:fabric:worldMatrix.
 */
using Matrix = std::array<double, 16>;

/** @brief Three-component vector, such as a point, a direction, or a row of a 3x3 matrix. */
using Vector3 = std::array<double, 3>;

/** @brief Row-major 3x3 matrix. */
using Matrix3 = std::array<Vector3, 3>;

/**
 * @brief Returns the cross product of two vectors.
 */
inline Vector3 cross(const Vector3& first, const Vector3& second)
{
    return { first[1] * second[2] - first[2] * second[1], first[2] * second[0] - first[0] * second[2],
             first[0] * second[1] - first[1] * second[0] };
}

/**
 * @brief Returns the Euclidean length of a vector.
 */
inline double norm(const Vector3& value)
{
    return std::sqrt(value[0] * value[0] + value[1] * value[1] + value[2] * value[2]);
}

/**
 * @brief Scales a vector to unit length.
 * @param[in] value   Vector to scale.
 * @param[in] epsilon Length at or below which the vector counts as zero.
 * @return The unit vector, or a zero vector if @p value is not longer than @p epsilon.
 */
inline Vector3 normalized(const Vector3& value, double epsilon = 0.0)
{
    const double length = norm(value);
    if (!(length > epsilon))
    {
        return { 0.0, 0.0, 0.0 };
    }
    return { value[0] / length, value[1] / length, value[2] / length };
}

/**
 * @brief Translation, rotation and scale of a transform.
 */
struct Trs
{
    std::array<double, 3> translation{ 0.0, 0.0, 0.0 };
    /// Unit quaternion in xyzw order.
    std::array<double, 4> orientation{ 0.0, 0.0, 0.0, 1.0 };
    std::array<double, 3> scale{ 1.0, 1.0, 1.0 };
};

/**
 * @brief Returns the identity transform.
 */
inline Matrix identityMatrix()
{
    return { 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0 };
}

/**
 * @brief Multiplies two transforms; in the row-vector convention, @p first is applied before @p second.
 */
inline Matrix multiply(const Matrix& first, const Matrix& second)
{
    Matrix product{};
    for (size_t row = 0; row < 4; ++row)
    {
        for (size_t column = 0; column < 4; ++column)
        {
            double sum = 0.0;
            for (size_t k = 0; k < 4; ++k)
            {
                sum += first[row * 4 + k] * second[k * 4 + column];
            }
            product[row * 4 + column] = sum;
        }
    }
    return product;
}

/**
 * @brief Inverts an affine transform (last column (0, 0, 0, 1)).
 * @return The inverse, or no value if the linear part is singular.
 */
inline std::optional<Matrix> invertAffine(const Matrix& m)
{
    // Inverse of the upper 3x3 block through its cofactors.
    const double c00 = m[5] * m[10] - m[6] * m[9];
    const double c01 = m[6] * m[8] - m[4] * m[10];
    const double c02 = m[4] * m[9] - m[5] * m[8];
    const double determinant = m[0] * c00 + m[1] * c01 + m[2] * c02;
    if (std::abs(determinant) < 1e-30)
    {
        return std::nullopt;
    }
    const double inverse = 1.0 / determinant;
    Matrix result{};
    result[0] = c00 * inverse;
    result[1] = (m[2] * m[9] - m[1] * m[10]) * inverse;
    result[2] = (m[1] * m[6] - m[2] * m[5]) * inverse;
    result[4] = c01 * inverse;
    result[5] = (m[0] * m[10] - m[2] * m[8]) * inverse;
    result[6] = (m[2] * m[4] - m[0] * m[6]) * inverse;
    result[8] = c02 * inverse;
    result[9] = (m[1] * m[8] - m[0] * m[9]) * inverse;
    result[10] = (m[0] * m[5] - m[1] * m[4]) * inverse;
    // The translation row maps back to the origin: t' = -t * A^-1.
    for (size_t column = 0; column < 3; ++column)
    {
        result[12 + column] = -(m[12] * result[column] + m[13] * result[4 + column] + m[14] * result[8 + column]);
    }
    result[15] = 1.0;
    return result;
}

/**
 * @brief Factors a transform into its translation, rotation and scale.
 * @details The scale of each axis is the length of its row. A transform that mirrors (its row directions have a
 *          negative determinant) gets a negative scale on every axis, so that the rotation stays proper, as USD's
 *          GfTransform does. A transform with an axis that reads as zero does not mirror. Shear is not
 *          represented: the rotation is the one nearest to the normalized rows (their polar decomposition). An axis
 *          shorter than 1e-15 of the longest one gets a scale of zero and a direction that completes the other
 *          rows to a proper rotation, so that composing the factors reproduces the transform. Coplanar rows have no
 *          nearest rotation; the orientation is then a unit quaternion derived from them.
 */
inline Trs decompose(const Matrix& m)
{
    Trs trs;
    trs.translation = { m[12], m[13], m[14] };
    Matrix3 r{};
    std::array<bool, 3> zero{};
    Vector3 lengths{};
    for (size_t row = 0; row < 3; ++row)
    {
        const double* axis = m.data() + row * 4;
        lengths[row] = std::hypot(axis[0], axis[1], axis[2]);
    }
    // An axis shorter than 1e-15 of the longest one reads as zero (see above), so a uniformly tiny scale keeps its
    // directions.
    const double longest = std::max({ lengths[0], lengths[1], lengths[2] });
    Matrix3 unit{};
    for (size_t row = 0; row < 3; ++row)
    {
        zero[row] = lengths[row] <= 1e-15 * longest;
        for (size_t column = 0; column < 3; ++column)
        {
            unit[row][column] = zero[row] ? 0.0 : m[row * 4 + column] / lengths[row];
        }
    }
    // Whether the transform mirrors, from the unit rows, so that no scale underflows or overflows the determinant.
    const double determinant = unit[0][0] * (unit[1][1] * unit[2][2] - unit[1][2] * unit[2][1]) -
                               unit[0][1] * (unit[1][0] * unit[2][2] - unit[1][2] * unit[2][0]) +
                               unit[0][2] * (unit[1][0] * unit[2][1] - unit[1][1] * unit[2][0]);
    const double sign = determinant < 0.0 ? -1.0 : 1.0;
    for (size_t row = 0; row < 3; ++row)
    {
        trs.scale[row] = zero[row] ? 0.0 : sign * lengths[row];
        for (size_t column = 0; column < 3; ++column)
        {
            r[row][column] = sign * unit[row][column];
        }
    }
    // Unit cross product of two rows, or zero if they are parallel.
    const auto unitCross = [](const Vector3& first, const Vector3& second)
    { return normalized(cross(first, second), 1e-15); };
    const int zeroCount = int(zero[0]) + int(zero[1]) + int(zero[2]);
    if (zeroCount == 3)
    {
        for (size_t row = 0; row < 3; ++row)
        {
            r[row][row] = 1.0;
        }
    }
    else if (zeroCount == 2)
    {
        // Complete the one axis a, at row k, with a unit b orthogonal to it at row k+1 and a x b at row k+2: the rows
        // are then proper.
        const size_t k = !zero[0] ? 0 : !zero[1] ? 1 : 2;
        const Vector3 a = r[k];
        size_t least = 0;
        for (size_t column = 1; column < 3; ++column)
        {
            if (std::abs(a[column]) < std::abs(a[least]))
            {
                least = column;
            }
        }
        Vector3 helper{ 0.0, 0.0, 0.0 };
        helper[least] = 1.0;
        const Vector3 ortho = unitCross(a, helper);
        r[(k + 1) % 3] = unitCross(ortho, a);
        r[(k + 2) % 3] = unitCross(a, r[(k + 1) % 3]);
    }
    else if (zeroCount == 1)
    {
        // The missing axis is the cross product of the next two, in cyclic order.
        const size_t k = zero[0] ? 0 : zero[1] ? 1 : 2;
        r[k] = unitCross(r[(k + 1) % 3], r[(k + 2) % 3]);
    }
    // Sheared rows are not orthogonal: replace them with the nearest rotation, the fixed point of the Newton iteration
    // R <- (g R + R^-T / g) / 2. The scale g = |det R|^(-1/3) keeps the iteration count small for ill-conditioned rows.
    for (int iteration = 0; iteration < 32; ++iteration)
    {
        // The nearest rotation does not change under a positive scale: keep the entries near one, so that neither the
        // determinant nor the cofactors overflow or underflow.
        double largest = 0.0;
        for (const auto& row : r)
        {
            for (const double entry : row)
            {
                largest = std::max(largest, std::abs(entry));
            }
        }
        if (largest == 0.0)
        {
            break;
        }
        for (auto& row : r)
        {
            for (double& entry : row)
            {
                entry /= largest;
            }
        }
        Matrix3 cofactors{};
        for (size_t row = 0; row < 3; ++row)
        {
            for (size_t column = 0; column < 3; ++column)
            {
                const size_t r1 = (row + 1) % 3;
                const size_t r2 = (row + 2) % 3;
                const size_t c1 = (column + 1) % 3;
                const size_t c2 = (column + 2) % 3;
                cofactors[row][column] = r[r1][c1] * r[r2][c2] - r[r1][c2] * r[r2][c1];
            }
        }
        const double rowsDeterminant = r[0][0] * cofactors[0][0] + r[0][1] * cofactors[0][1] + r[0][2] * cofactors[0][2];
        // Coplanar rows have no nearest rotation; below this the step's gain would overflow.
        if (!(std::abs(rowsDeterminant) >= 1e-300))
        {
            break;
        }
        // R^-T is the cofactor matrix over the determinant.
        const double gain = std::cbrt(1.0 / std::abs(rowsDeterminant));
        double change = 0.0;
        for (size_t row = 0; row < 3; ++row)
        {
            for (size_t column = 0; column < 3; ++column)
            {
                const double next = 0.5 * (gain * r[row][column] + cofactors[row][column] / (rowsDeterminant * gain));
                // Compare with the iterate before its rescale, so that a rotation is a fixed point at once.
                change = std::max(change, std::abs(next - largest * r[row][column]));
                r[row][column] = next;
            }
        }
        if (change < 1e-15)
        {
            break;
        }
    }
    // Rotation (row-vector convention, so r is the transpose of the column-vector rotation) to an xyzw quaternion.
    auto& q = trs.orientation;
    const double trace = r[0][0] + r[1][1] + r[2][2];
    if (trace > 0.0)
    {
        const double s = 0.5 / std::sqrt(trace + 1.0);
        q = { (r[1][2] - r[2][1]) * s, (r[2][0] - r[0][2]) * s, (r[0][1] - r[1][0]) * s, 0.25 / s };
    }
    else if (r[0][0] > r[1][1] && r[0][0] > r[2][2])
    {
        const double s = 2.0 * std::sqrt(1.0 + r[0][0] - r[1][1] - r[2][2]);
        q = { 0.25 * s, (r[1][0] + r[0][1]) / s, (r[2][0] + r[0][2]) / s, (r[1][2] - r[2][1]) / s };
    }
    else if (r[1][1] > r[2][2])
    {
        const double s = 2.0 * std::sqrt(1.0 + r[1][1] - r[0][0] - r[2][2]);
        q = { (r[1][0] + r[0][1]) / s, 0.25 * s, (r[2][1] + r[1][2]) / s, (r[2][0] - r[0][2]) / s };
    }
    else
    {
        const double s = 2.0 * std::sqrt(1.0 + r[2][2] - r[0][0] - r[1][1]);
        q = { (r[2][0] + r[0][2]) / s, (r[2][1] + r[1][2]) / s, 0.25 * s, (r[0][1] - r[1][0]) / s };
    }
    const double length = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    if (length > 1e-15)
    {
        for (double& component : q)
        {
            component /= length;
        }
    }
    return trs;
}

/**
 * @brief Composes a transform that scales, then rotates, then translates.
 * @details The orientation is normalized first; one shorter than 1e-10 is the identity, as USD normalizes it.
 */
inline Matrix compose(const Trs& trs)
{
    auto q = trs.orientation;
    const double length = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    if (length < 1e-10)
    {
        q = { 0.0, 0.0, 0.0, 1.0 };
    }
    else
    {
        for (double& component : q)
        {
            component /= length;
        }
    }
    const double x = q[0], y = q[1], z = q[2], w = q[3];
    // Rows of the rotation in the row-vector convention, each scaled by its axis' scale.
    const Matrix3 r{ { { 1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y) },
                       { 2 * (x * y - w * z), 1 - 2 * (x * x + z * z), 2 * (y * z + w * x) },
                       { 2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y) } } };
    Matrix m{};
    for (size_t row = 0; row < 3; ++row)
    {
        for (size_t column = 0; column < 3; ++column)
        {
            m[row * 4 + column] = trs.scale[row] * r[row][column];
        }
        m[12 + row] = trs.translation[row];
    }
    m[15] = 1.0;
    return m;
}

} // namespace isaacsim::common::ovstage::details
