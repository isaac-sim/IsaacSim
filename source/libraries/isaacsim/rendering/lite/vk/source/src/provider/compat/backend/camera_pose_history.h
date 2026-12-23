// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once

/* Pure camera endpoint/history helpers for portable OVRTX rendering.
 *
 * Official OVRTX samples a moving camera between the previous and current
 * simulation endpoints. This helper deliberately handles camera pose only:
 * translation is linear and rigid orientation uses shortest-path quaternion
 * slerp. Scene geometry is never interpolated. A scale, reflection, shear, or
 * otherwise non-rigid matrix fails closed to the current endpoint.
 */

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace ovrtx_ovgl_camera_history {

using Matrix4 = std::array<double, 16>;

struct ViewDefinition {
    int32_t width = 0;
    int32_t height = 0;
    // 0 perspective, 1 orthographic, 2 unsupported/other. The portable
    // rasterizer currently expresses perspective only, but a projection edit
    // still defines a new view and must not inherit warm camera history.
    int32_t projection_kind = 0;
    float focal_length = 0.0f;
    float horizontal_aperture = 0.0f;
    bool has_data_window = false;
    std::array<float, 4> data_window{0.0f, 0.0f, 1.0f, 1.0f};
};

inline bool same_view_definition(const ViewDefinition& lhs,
                                 const ViewDefinition& rhs) noexcept {
    return lhs.width == rhs.width && lhs.height == rhs.height &&
           lhs.projection_kind == rhs.projection_kind &&
           lhs.focal_length == rhs.focal_length &&
           lhs.horizontal_aperture == rhs.horizontal_aperture &&
           lhs.has_data_window == rhs.has_data_window &&
           (!lhs.has_data_window || lhs.data_window == rhs.data_window);
}

struct EndpointHistory {
    Matrix4 endpoint{};
    bool endpoint_valid = false;
    // Endpoint history alone is insufficient for warm interpolation. The
    // first actual render of a product is cold even if earlier selected steps
    // produced no cadence tick and therefore only observed endpoints.
    bool has_rendered = false;
};

struct ProductHistory {
    ViewDefinition view{};
    bool view_valid = false;
    EndpointHistory pose{};
};

// Returns true when history was retained. A view redefinition starts cold;
// transform-only motion is intentionally absent from ViewDefinition.
inline bool prepare_view_definition(ProductHistory* history,
                                    const ViewDefinition& view) noexcept {
    if (!history) return false;
    const bool retained =
        history->view_valid && same_view_definition(history->view, view);
    if (!retained) history->pose = EndpointHistory{};
    history->view = view;
    history->view_valid = true;
    return retained;
}

namespace detail {

struct Quaternion {
    double w = 1.0;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

inline double dot3(const Matrix4& matrix, int row_a, int row_b) noexcept {
    return matrix[static_cast<size_t>(row_a) * 4 + 0] *
               matrix[static_cast<size_t>(row_b) * 4 + 0] +
           matrix[static_cast<size_t>(row_a) * 4 + 1] *
               matrix[static_cast<size_t>(row_b) * 4 + 1] +
           matrix[static_cast<size_t>(row_a) * 4 + 2] *
               matrix[static_cast<size_t>(row_b) * 4 + 2];
}

inline bool rigid_matrix(const Matrix4& matrix) noexcept {
    for (double value : matrix)
        if (!std::isfinite(value)) return false;
    constexpr double kTolerance = 1.0e-6;
    if (std::abs(matrix[3]) > kTolerance ||
        std::abs(matrix[7]) > kTolerance ||
        std::abs(matrix[11]) > kTolerance ||
        std::abs(matrix[15] - 1.0) > kTolerance)
        return false;
    for (int row = 0; row < 3; ++row)
        if (std::abs(dot3(matrix, row, row) - 1.0) > kTolerance)
            return false;
    if (std::abs(dot3(matrix, 0, 1)) > kTolerance ||
        std::abs(dot3(matrix, 0, 2)) > kTolerance ||
        std::abs(dot3(matrix, 1, 2)) > kTolerance)
        return false;
    const double determinant =
        matrix[0] * (matrix[5] * matrix[10] - matrix[6] * matrix[9]) -
        matrix[1] * (matrix[4] * matrix[10] - matrix[6] * matrix[8]) +
        matrix[2] * (matrix[4] * matrix[9] - matrix[5] * matrix[8]);
    return std::abs(determinant - 1.0) <= kTolerance;
}

inline bool normalized(Quaternion* quaternion) noexcept {
    if (!quaternion) return false;
    const double norm = std::sqrt(
        quaternion->w * quaternion->w + quaternion->x * quaternion->x +
        quaternion->y * quaternion->y + quaternion->z * quaternion->z);
    if (!std::isfinite(norm) || !(norm > 0.0)) return false;
    quaternion->w /= norm;
    quaternion->x /= norm;
    quaternion->y /= norm;
    quaternion->z /= norm;
    return true;
}

inline bool rotation_to_quaternion(const Matrix4& matrix,
                                   Quaternion* out) noexcept {
    if (!out || !rigid_matrix(matrix)) return false;
    const double m00 = matrix[0], m01 = matrix[1], m02 = matrix[2];
    const double m10 = matrix[4], m11 = matrix[5], m12 = matrix[6];
    const double m20 = matrix[8], m21 = matrix[9], m22 = matrix[10];
    Quaternion quaternion;
    const double trace = m00 + m11 + m22;
    if (trace > 0.0) {
        const double scale = 2.0 * std::sqrt(trace + 1.0);
        if (!(scale > 0.0)) return false;
        quaternion.w = 0.25 * scale;
        quaternion.x = (m21 - m12) / scale;
        quaternion.y = (m02 - m20) / scale;
        quaternion.z = (m10 - m01) / scale;
    } else if (m00 > m11 && m00 > m22) {
        const double scale = 2.0 * std::sqrt(1.0 + m00 - m11 - m22);
        if (!(scale > 0.0)) return false;
        quaternion.w = (m21 - m12) / scale;
        quaternion.x = 0.25 * scale;
        quaternion.y = (m01 + m10) / scale;
        quaternion.z = (m02 + m20) / scale;
    } else if (m11 > m22) {
        const double scale = 2.0 * std::sqrt(1.0 + m11 - m00 - m22);
        if (!(scale > 0.0)) return false;
        quaternion.w = (m02 - m20) / scale;
        quaternion.x = (m01 + m10) / scale;
        quaternion.y = 0.25 * scale;
        quaternion.z = (m12 + m21) / scale;
    } else {
        const double scale = 2.0 * std::sqrt(1.0 + m22 - m00 - m11);
        if (!(scale > 0.0)) return false;
        quaternion.w = (m10 - m01) / scale;
        quaternion.x = (m02 + m20) / scale;
        quaternion.y = (m12 + m21) / scale;
        quaternion.z = 0.25 * scale;
    }
    if (!normalized(&quaternion)) return false;
    *out = quaternion;
    return true;
}

inline bool shortest_slerp(Quaternion from, Quaternion to, double alpha,
                           Quaternion* out) noexcept {
    if (!out || !normalized(&from) || !normalized(&to) ||
        !std::isfinite(alpha))
        return false;
    alpha = std::clamp(alpha, 0.0, 1.0);
    double cosine = from.w * to.w + from.x * to.x +
                    from.y * to.y + from.z * to.z;
    if (cosine < 0.0) {
        cosine = -cosine;
        to.w = -to.w;
        to.x = -to.x;
        to.y = -to.y;
        to.z = -to.z;
    }
    cosine = std::clamp(cosine, -1.0, 1.0);
    Quaternion result;
    if (cosine > 0.9995) {
        result.w = from.w + alpha * (to.w - from.w);
        result.x = from.x + alpha * (to.x - from.x);
        result.y = from.y + alpha * (to.y - from.y);
        result.z = from.z + alpha * (to.z - from.z);
    } else {
        const double angle = std::acos(cosine);
        const double sine = std::sin(angle);
        if (!(sine > 0.0)) return false;
        const double from_weight = std::sin((1.0 - alpha) * angle) / sine;
        const double to_weight = std::sin(alpha * angle) / sine;
        result.w = from_weight * from.w + to_weight * to.w;
        result.x = from_weight * from.x + to_weight * to.x;
        result.y = from_weight * from.y + to_weight * to.y;
        result.z = from_weight * from.z + to_weight * to.z;
    }
    if (!normalized(&result)) return false;
    *out = result;
    return true;
}

inline void quaternion_to_rotation(const Quaternion& quaternion,
                                   Matrix4* matrix) noexcept {
    const double w = quaternion.w;
    const double x = quaternion.x;
    const double y = quaternion.y;
    const double z = quaternion.z;
    (*matrix)[0] = 1.0 - 2.0 * (y * y + z * z);
    (*matrix)[1] = 2.0 * (x * y - z * w);
    (*matrix)[2] = 2.0 * (x * z + y * w);
    (*matrix)[4] = 2.0 * (x * y + z * w);
    (*matrix)[5] = 1.0 - 2.0 * (x * x + z * z);
    (*matrix)[6] = 2.0 * (y * z - x * w);
    (*matrix)[8] = 2.0 * (x * z - y * w);
    (*matrix)[9] = 2.0 * (y * z + x * w);
    (*matrix)[10] = 1.0 - 2.0 * (x * x + y * y);
}

}  // namespace detail

inline bool is_rigid_transform(const Matrix4& matrix) noexcept {
    return detail::rigid_matrix(matrix);
}

inline bool interpolate_rigid(const Matrix4& from, const Matrix4& to,
                              double alpha, Matrix4* out) noexcept {
    if (!out || !std::isfinite(alpha) ||
        !detail::rigid_matrix(from) || !detail::rigid_matrix(to))
        return false;
    alpha = std::clamp(alpha, 0.0, 1.0);
    if (alpha <= 0.0) {
        *out = from;
        return true;
    }
    if (alpha >= 1.0) {
        *out = to;
        return true;
    }
    detail::Quaternion from_rotation;
    detail::Quaternion to_rotation;
    detail::Quaternion sampled_rotation;
    if (!detail::rotation_to_quaternion(from, &from_rotation) ||
        !detail::rotation_to_quaternion(to, &to_rotation) ||
        !detail::shortest_slerp(from_rotation, to_rotation, alpha,
                                &sampled_rotation))
        return false;
    Matrix4 sampled{
        1.0, 0.0, 0.0, 0.0,
        0.0, 1.0, 0.0, 0.0,
        0.0, 0.0, 1.0, 0.0,
        0.0, 0.0, 0.0, 1.0,
    };
    detail::quaternion_to_rotation(sampled_rotation, &sampled);
    for (int axis = 0; axis < 3; ++axis)
        sampled[12 + axis] =
            from[12 + axis] + alpha * (to[12 + axis] - from[12 + axis]);
    *out = sampled;
    return true;
}

enum class SampleMode {
    kCurrentEndpoint,
    kRigidInterpolation,
    kNonRigidFallback,
};

inline SampleMode sample_camera(const EndpointHistory& history,
                                const Matrix4& current_endpoint,
                                double frame_end, double step_start,
                                double step_end, Matrix4* out) noexcept {
    if (!out) return SampleMode::kCurrentEndpoint;
    *out = current_endpoint;
    if (!history.endpoint_valid || !history.has_rendered ||
        !std::isfinite(frame_end) || !std::isfinite(step_start) ||
        !std::isfinite(step_end) || !(step_end > step_start))
        return SampleMode::kCurrentEndpoint;
    const double alpha = std::clamp(
        (frame_end - step_start) / (step_end - step_start), 0.0, 1.0);
    Matrix4 sampled;
    if (!interpolate_rigid(history.endpoint, current_endpoint, alpha,
                           &sampled))
        return SampleMode::kNonRigidFallback;
    *out = sampled;
    return SampleMode::kRigidInterpolation;
}

inline void observe_endpoint(EndpointHistory* history,
                             const Matrix4& endpoint,
                             bool rendered_frame) noexcept {
    if (!history) return;
    history->endpoint = endpoint;
    history->endpoint_valid = true;
    history->has_rendered = history->has_rendered || rendered_frame;
}

}  // namespace ovrtx_ovgl_camera_history
