#include "context.h"

namespace ovr::provider::collection {

void release_gaussian_field(SceneGaussianField& field){
    std::free(field.splats);
    std::free(field.radiance_sh);
    std::free(field.path);
    std::memset(&field, 0, sizeof(field));
}

float gaussian_half_to_float(uint16_t half){
    const uint32_t sign = static_cast<uint32_t>(half & 0x8000u) << 16;
    uint32_t exponent = (half >> 10) & 0x1fu;
    uint32_t mantissa = half & 0x03ffu;
    uint32_t bits;
    if (exponent == 0) {
        if (mantissa == 0) {
            bits = sign;
        } else {
            exponent = 127u - 15u + 1u;
            while ((mantissa & 0x0400u) == 0) {
                mantissa <<= 1;
                --exponent;
            }
            bits = sign | (exponent << 23) |
                   ((mantissa & 0x03ffu) << 13);
        }
    } else if (exponent == 0x1fu) {
        bits = sign | 0x7f800000u | (mantissa << 13);
    } else {
        bits = sign | ((exponent + 112u) << 23) | (mantissa << 13);
    }
    float output;
    std::memcpy(&output, &bits, sizeof(output));
    return output;
}

bool read_gaussian_array(const ovr::source::SceneReadContext& read_context,
                         const std::string& path, const char* float_name,
                         const char* half_name, std::vector<uint8_t>& bytes,
                         bool& is_half){
    is_half = false;
    if (read_attr_host(read_context, path, float_name, bytes)) return true;
    bytes.clear();
    if (read_attr_host(read_context, path, half_name, bytes)) {
        is_half = true;
        return true;
    }
    return false;
}

float gaussian_component(const std::vector<uint8_t>& bytes, bool is_half,
                         size_t component){
    if (is_half) {
        uint16_t value = 0;
        std::memcpy(&value, bytes.data() + component * sizeof(value),
                    sizeof(value));
        return gaussian_half_to_float(value);
    }
    float value = 0.0f;
    std::memcpy(&value, bytes.data() + component * sizeof(value), sizeof(value));
    return value;
}

void refresh_gaussian_world_bounds(SceneGaussianField& field){
    float lo[3] = { 1e30f, 1e30f, 1e30f };
    float hi[3] = { -1e30f, -1e30f, -1e30f };
    const double* w = field.world_xform;
    for (uint32_t i = 0; i < field.count; ++i) {
        const SceneGaussianSplat& splat = field.splats[i];
        const float* lp = splat.position;
        float wp[3];
        for (int c = 0; c < 3; ++c)
            wp[c] = static_cast<float>(lp[0] * w[c] + lp[1] * w[4 + c] +
                                       lp[2] * w[8 + c] + w[12 + c]);
        double q[4] = {
            splat.orientation_wxyz[0], splat.orientation_wxyz[1],
            splat.orientation_wxyz[2], splat.orientation_wxyz[3]};
        double qnorm = std::sqrt(
            q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
        if (!(qnorm > 0.0) || !std::isfinite(qnorm)) qnorm = 1.0;
        for (double& component : q) component /= qnorm;
        const double qw = q[0], qx = q[1], qy = q[2], qz = q[3];
        const double rotation[3][3] = {
            {1.0 - 2.0 * (qy * qy + qz * qz),
             2.0 * (qx * qy - qz * qw),
             2.0 * (qx * qz + qy * qw)},
            {2.0 * (qx * qy + qz * qw),
             1.0 - 2.0 * (qx * qx + qz * qz),
             2.0 * (qy * qz - qx * qw)},
            {2.0 * (qx * qz - qy * qw),
             2.0 * (qy * qz + qx * qw),
             1.0 - 2.0 * (qx * qx + qy * qy)}};
        /* The exact axis-aligned extent of a covariance ellipsoid is three
         * times sqrt of each covariance diagonal.  Compute B=A*R*scale and
         * use each row norm; unlike a max-basis approximation this remains
         * conservative for legal sheared parent transforms. */
        float radius[3]{};
        for (int row = 0; row < 3; ++row) {
            double variance = 0.0;
            for (int axis = 0; axis < 3; ++axis) {
                double basis = 0.0;
                for (int k = 0; k < 3; ++k)
                    basis += w[k * 4 + row] * rotation[k][axis];
                basis *= splat.scale[axis];
                variance += basis * basis;
            }
            radius[row] = static_cast<float>(3.0 * std::sqrt(variance));
        }
        for (int c = 0; c < 3; ++c) {
            lo[c] = std::min(lo[c], wp[c] - radius[c]);
            hi[c] = std::max(hi[c], wp[c] + radius[c]);
        }
    }
    std::memcpy(field.bounds_min, lo, sizeof(lo));
    std::memcpy(field.bounds_max, hi, sizeof(hi));
}

bool make_gaussian_field(const ovr::source::SceneReadContext& read_context,
                         const std::string& path, SceneGaussianField& field){
    std::memset(&field, 0, sizeof(field));
    field.path = static_cast<char*>(std::malloc(path.size() + 1));
    if (!field.path) {
        g_err = "allocating Gaussian field path failed";
        return false;
    }
    std::memcpy(field.path, path.c_str(), path.size() + 1);
    field.visible = included_purpose(read_context, path) &&
                    included_visibility(read_context, path);
    read_inherited_world_matrix(read_context, path, field.world_xform);

    std::vector<uint8_t> positions;
    bool positions_half = false;
    const bool positions_authored = read_gaussian_array(read_context, path, "positions", "positionsh", positions,
        positions_half);
    const size_t position_stride = 3 * (positions_half ? sizeof(uint16_t)
                                                       : sizeof(float));
    if (!positions_authored || positions.empty()) {
        refresh_gaussian_world_bounds(field);
        return true;  /* The USD contract defines this as an empty field. */
    }
    if (positions.size() % position_stride != 0) {
        std::free(field.path);
        std::memset(&field, 0, sizeof(field));
        g_err = "invalid Gaussian position storage at " + path;
        return false;
    }
    const size_t count = positions.size() / position_stride;
    if (count > UINT32_MAX || count > SIZE_MAX / sizeof(SceneGaussianSplat)) {
        std::free(field.path);
        std::memset(&field, 0, sizeof(field));
        g_err = "Gaussian field is too large: " + path;
        return false;
    }

    std::vector<uint8_t> scales, orientations, opacities, radiance, degree_bytes;
    bool scales_half = false, orientations_half = false;
    bool opacities_half = false, radiance_half = false;
    const bool scales_authored = read_gaussian_array(read_context, path, "scales", "scalesh", scales, scales_half);
    const bool orientations_authored = read_gaussian_array(read_context, path, "orientations", "orientationsh", orientations,
        orientations_half);
    const bool opacities_authored = read_gaussian_array(read_context, path, "opacities", "opacitiesh", opacities,
        opacities_half);
    const bool radiance_authored = read_gaussian_array(read_context, path, "radiance:sphericalHarmonicsCoefficients",
        "radiance:sphericalHarmonicsCoefficientsh", radiance, radiance_half);
    const bool degree_authored = read_attr_host(read_context, path, "radiance:sphericalHarmonicsDegree",
        degree_bytes);

    auto invalid_shape = [&](const std::string& reason) {
        std::free(field.path);
        std::memset(&field, 0, sizeof(field));
        g_err = "invalid Gaussian field " + path + ": " + reason;
        return false;
    };

    int degree = 0;
    if (degree_authored) {
        if (degree_bytes.size() != sizeof(int32_t))
            return invalid_shape("SH degree storage has the wrong size");
        std::memcpy(&degree, degree_bytes.data(), sizeof(int32_t));
        if (degree < 0 || degree > 16)
            return invalid_shape("SH degree is outside [0, 16]");
    }
    const size_t coefficients_per_splat =
        static_cast<size_t>(degree + 1) * static_cast<size_t>(degree + 1);
    const size_t scale_component_bytes = scales_half ? 2 : 4;
    const size_t orientation_component_bytes = orientations_half ? 2 : 4;
    const size_t opacity_component_bytes = opacities_half ? 2 : 4;
    const size_t radiance_component_bytes = radiance_half ? 2 : 4;
    auto exact_array_size = [&](const std::vector<uint8_t>& values,
                                bool authored, size_t components,
                                size_t component_bytes, const char* label) {
        if (!authored) return true;
        if (components > SIZE_MAX / count ||
            count * components > SIZE_MAX / component_bytes)
            return invalid_shape(std::string(label) + " storage is too large");
        const size_t expected = count * components * component_bytes;
        if (values.size() != expected)
            return invalid_shape(
                std::string(label) + " count does not match positions");
        return true;
    };
    if (!exact_array_size(scales, scales_authored, 3, scale_component_bytes,
                          "scale") ||
        !exact_array_size(orientations, orientations_authored, 4,
                          orientation_component_bytes, "orientation") ||
        !exact_array_size(opacities, opacities_authored, 1,
                          opacity_component_bytes, "opacity"))
        return false;
    const bool have_scales = scales_authored;
    const bool have_orientations = orientations_authored;
    const bool have_opacities = opacities_authored;
    size_t radiance_value_count = 0;
    const bool radiance_shape_fits =
        coefficients_per_splat <= SIZE_MAX / count &&
        count * coefficients_per_splat <= SIZE_MAX / 3;
    if (radiance_shape_fits)
        radiance_value_count = count * coefficients_per_splat * 3;
    if (!radiance_shape_fits ||
        radiance_value_count > SIZE_MAX / radiance_component_bytes)
        return invalid_shape("SH coefficient storage is too large");
    const size_t expected_radiance_bytes =
        radiance_value_count * radiance_component_bytes;
    if (radiance_authored && radiance.size() != expected_radiance_bytes)
        return invalid_shape(
            "SH coefficient count does not match degree and positions");
    if (!radiance_authored && degree != 0)
        return invalid_shape("SH degree requires authored coefficients");
    const bool have_radiance = radiance_authored;

    field.splats = static_cast<SceneGaussianSplat*>(
        std::calloc(count, sizeof(SceneGaussianSplat)));
    if (!field.splats) {
        std::free(field.splats);
        std::free(field.path);
        std::memset(&field, 0, sizeof(field));
        g_err = "allocating Gaussian field failed";
        return false;
    }
    field.count = static_cast<uint32_t>(count);
    field.sh_degree = have_radiance ? degree : 0;
    const size_t higher_coefficient_count =
        have_radiance && coefficients_per_splat > 1
            ? radiance_value_count - count * 3
            : 0;
    if (higher_coefficient_count) {
        if (higher_coefficient_count > SIZE_MAX / sizeof(float)) {
            release_gaussian_field(field);
            g_err = "Gaussian SH storage is too large: " + path;
            return false;
        }
        field.radiance_sh = static_cast<float*>(
            std::malloc(higher_coefficient_count * sizeof(float)));
        if (!field.radiance_sh) {
            release_gaussian_field(field);
            g_err = "allocating Gaussian SH storage failed";
            return false;
        }
    }
    auto invalid = [&](const char* reason) {
        release_gaussian_field(field);
        g_err = std::string("invalid Gaussian field ") + path + ": " + reason;
        return false;
    };
    for (size_t i = 0; i < count; ++i) {
        SceneGaussianSplat& splat = field.splats[i];
        for (size_t c = 0; c < 3; ++c)
            splat.position[c] = gaussian_component(
                positions, positions_half, i * 3 + c);
        for (size_t c = 0; c < 3; ++c)
            splat.scale[c] = have_scales
                ? gaussian_component(scales, scales_half, i * 3 + c) : 1.0f;
        if (have_orientations) {
            /* ovpopulation preserves GfQuat's in-memory XYZW payload.  The
             * scene contract is real-first WXYZ, so normalize the ordering at
             * this adapter boundary before covariance projection consumes it. */
            splat.orientation_wxyz[0] = gaussian_component(
                orientations, orientations_half, i * 4 + 3);
            for (size_t c = 0; c < 3; ++c)
                splat.orientation_wxyz[c + 1] = gaussian_component(
                    orientations, orientations_half, i * 4 + c);
        } else {
            splat.orientation_wxyz[0] = 1.0f;
            splat.orientation_wxyz[1] = 0.0f;
            splat.orientation_wxyz[2] = 0.0f;
            splat.orientation_wxyz[3] = 0.0f;
        }
        splat.opacity = have_opacities
            ? gaussian_component(opacities, opacities_half, i) : 1.0f;
        for (size_t c = 0; c < 3; ++c)
            splat.radiance_dc[c] = have_radiance
                ? gaussian_component(
                      radiance, radiance_half,
                      (i * coefficients_per_splat) * 3 + c)
                : 0.0f;
        if (field.radiance_sh) {
            const size_t higher_per_splat = (coefficients_per_splat - 1) * 3;
            for (size_t component = 0; component < higher_per_splat;
                 ++component) {
                const float value = gaussian_component(
                    radiance, radiance_half,
                    i * coefficients_per_splat * 3 + 3 + component);
                if (!std::isfinite(value))
                    return invalid("higher-order radiance is not finite");
                field.radiance_sh[i * higher_per_splat + component] = value;
            }
        }
        if (!std::isfinite(splat.position[0]) ||
            !std::isfinite(splat.position[1]) ||
            !std::isfinite(splat.position[2]))
            return invalid("position is not finite");
        if (!(splat.scale[0] > 0.0f) || !(splat.scale[1] > 0.0f) ||
            !(splat.scale[2] > 0.0f) || !std::isfinite(splat.scale[0]) ||
            !std::isfinite(splat.scale[1]) || !std::isfinite(splat.scale[2]))
            return invalid("scale must be finite and positive");
        double quaternion_norm2 = 0.0;
        for (float component : splat.orientation_wxyz) {
            if (!std::isfinite(component))
                return invalid("orientation is not finite");
            quaternion_norm2 += static_cast<double>(component) * component;
        }
        if (!(quaternion_norm2 > 0.0))
            return invalid("orientation has zero length");
        if (!std::isfinite(splat.opacity) || splat.opacity < 0.0f ||
            splat.opacity > 1.0f)
            return invalid("opacity is outside [0, 1]");
        if (!std::isfinite(splat.radiance_dc[0]) ||
            !std::isfinite(splat.radiance_dc[1]) ||
            !std::isfinite(splat.radiance_dc[2]))
            return invalid("radiance is not finite");
    }

    refresh_gaussian_world_bounds(field);
    return true;
}

} // namespace ovr::provider::collection
