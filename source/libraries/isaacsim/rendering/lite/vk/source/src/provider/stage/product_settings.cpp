// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "products.h"
#include "provider/source/scene_read_context.h"
#include <cstdio>
#include <cstdlib>

namespace ovr::provider::stage {

template<class Column>
static bool derive_product(Column&& column,
                           path_dictionary_instance_t* dict,
                           const std::string& product, const char* stage_word,
                           DerivedProduct* out, std::string* err){
    std::string product_type;
    if (const auto type = column(product, "usd-prim-type"); type && type->bytes().size() == sizeof(uint64_t))
        (void)dict_token_string(dict, load_u64_at(type->bytes().data()), &product_type);
    if (product_type != "RenderProduct") {
        *err = "render product '" + product + "' is not a RenderProduct prim on the " + stage_word;
        return false;
    }
    auto product_col = [&](const char* name) { return column(product, name); };
    const auto cam_rel = product_col("camera");
    if (!cam_rel || cam_rel->bytes().size() < sizeof(uint64_t)) {
        *err = "render product '" + product + "' has no camera relationship";
        return false;
    }
    if (!dict_path_string(dict, load_u64_at(cam_rel->bytes().data()), &out->camera_path)) {
        *err = "render product camera target could not be resolved";
        return false;
    }
    const auto resolution = product_col("resolution");
    if (!resolution || resolution->bytes().size() < 2 * sizeof(int32_t)) {
        *err = "render product '" + product + "' has no resolution";
        return false;
    }
    int32_t res_wh[2];
    std::memcpy(res_wh, resolution->bytes().data(), sizeof(res_wh));
    if (res_wh[0] <= 0 || res_wh[1] <= 0) {
        *err = "render product resolution must be positive";
        return false;
    }
    out->width = res_wh[0];
    out->height = res_wh[1];

    if (const auto window = product_col("dataWindowNDC")) {
        // Official RenderProduct crop: outputs are clipped to the NDC window
        // (top-left origin). Populated as four float32s.
        if (window->bytes().size() < 4 * sizeof(float)) {
            *err = "render product dataWindowNDC must hold four floats";
            return false;
        }
        float w4[4];
        std::memcpy(w4, window->bytes().data(), sizeof(w4));
        if (!(w4[0] >= 0.f && w4[1] >= 0.f && w4[2] <= 1.f && w4[3] <= 1.f &&
              w4[0] < w4[2] && w4[1] < w4[3])) {
            *err = "render product dataWindowNDC must satisfy 0 <= x0 < x1 <= 1 "
                   "and 0 <= y0 < y1 <= 1";
            return false;
        }
        out->has_data_window = true;
        for (int i = 0; i < 4; ++i) out->data_window[i] = w4[i];
    }

    if (const auto ordered = product_col("orderedVars")) {
        const size_t n = ordered->bytes().size() / sizeof(uint64_t);
        for (size_t i = 0; i < n; ++i) {
            std::string var_path;
            if (!dict_path_string(dict, load_u64_at(ordered->bytes().data() + i * 8), &var_path)) {
                *err = "orderedVars target could not be resolved";
                return false;
            }
            const auto sn = column(var_path, "sourceName");
            if (!sn) continue;
            std::string source_name;
            if (sn->semantic == OVSTAGE_SEMANTIC_TOKEN_ID &&
                sn->bytes().size() == sizeof(uint64_t)) {
                if (!dict_token_string(dict, load_u64_at(sn->bytes().data()), &source_name)) {
                    *err = "RenderVar sourceName token could not be resolved";
                    return false;
                }
            } else {
                source_name.assign(reinterpret_cast<const char*>(sn->bytes().data()),
                                   sn->bytes().size());
            }
            if (source_name.empty()) continue;

            std::string source_type = "raw";
            if (const auto st = column(var_path, "sourceType")) {
                if (st->semantic == OVSTAGE_SEMANTIC_TOKEN_ID &&
                    st->bytes().size() == sizeof(uint64_t)) {
                    if (!dict_token_string(dict, load_u64_at(st->bytes().data()),
                                           &source_type)) {
                        *err = "RenderVar sourceType token could not be resolved";
                        return false;
                    }
                } else {
                    source_type.assign(
                        reinterpret_cast<const char*>(st->bytes().data()),
                        st->bytes().size());
                }
                if (source_type.empty()) source_type = "raw";
            }
            out->vars.push_back(
                DerivedRenderVar{std::move(var_path), std::move(source_name),
                                 std::move(source_type)});
        }
    }
    out->path = product;
    // Camera projection scalars + meters-per-unit, captured from the same
    // pulled snapshot so a cached derivation renders without a re-pull.
    // verticalAperture is not pulled, and neither are the product's
    // pixelAspectRatio / aspectRatioConformPolicy: official ovrtx 0.4 renders
    // byte-identical frames whatever any of the three say, so reading them
    // could only reintroduce a divergence. The measurements are in
    // render_derived_product.
    out->focal = kUsdDefaultFocalLength;
    out->h_aperture = kUsdDefaultHorizontalAperture;
    const auto scalar = [&](const char* name, float& value) {
        if (const auto c = column(out->camera_path, name); c && c->bytes().size() >= sizeof(float))
            std::memcpy(&value, c->bytes().data(), sizeof(float));
    };
    scalar("focalLength", out->focal);
    scalar("horizontalAperture", out->h_aperture);
    scalar("horizontalApertureOffset", out->aperture_offset[0]);
    scalar("verticalApertureOffset", out->aperture_offset[1]);
    // clippingRange is float2 (some writers publish double2).
    if (const auto c = column(out->camera_path, "clippingRange")) {
        const auto bytes = c->bytes();
        double range[2]{0, 0};
        if (bytes.size() == 2 * sizeof(double)) {
            std::memcpy(range, bytes.data(), sizeof(range));
        } else if (bytes.size() == 2 * sizeof(float)) {
            float value[2];
            std::memcpy(value, bytes.data(), sizeof(value));
            range[0] = value[0]; range[1] = value[1];
        }
        // The projection is built in float. Keep the default range unless the
        // range is still valid there: a far plane beyond float range overflows,
        // and a near plane can underflow to zero or round onto the far plane.
        const float near_clip = float(range[0]), far_clip = float(range[1]);
        if (std::isfinite(far_clip) && near_clip > 0 && far_clip > near_clip) {
            out->clipping_range[0] = near_clip;
            out->clipping_range[1] = far_clip;
        }
    }
    const char* exposure_names[]={"exposure","exposure:iso","exposure:fStop","exposure:time","exposure:responsivity"};
    double exposure_values[]={0,100,1,1,1};
    for(int i=0;i<5;++i) {
        if(const auto exposure=column(out->camera_path,exposure_names[i])) {
            if(!pulled_float_scalar(*exposure,&exposure_values[i]) || !std::isfinite(exposure_values[i])) {
                *err="Invalid camera exposure attribute: "+std::string(exposure_names[i]);return false;
            }
        }
    }
    if(exposure_values[1]<0 || exposure_values[2]<=0 || exposure_values[3]<0 || exposure_values[4]<0) {
        *err="Camera exposure requires nonnegative ISO/time/responsivity and positive f-stop";return false;
    }
    double exposure_scale=exposure_values[4]*exposure_values[3]*(exposure_values[1]/100)*std::exp2(exposure_values[0])/
        (exposure_values[2]*exposure_values[2]);
    if(!std::isfinite(exposure_scale) || exposure_scale>std::numeric_limits<float>::max()) {
        *err="Camera exposure scale is out of range";return false;
    }
    out->camera_exposure=float(exposure_scale);
    if (std::getenv("OVR_PROFILE_LOAD"))
        std::fprintf(stderr,
            "OVR camera-exposure path=%s stops=%.9g iso=%.9g f-stop=%.9g time=%.9g responsivity=%.9g scale=%.9g\n",
            out->camera_path.c_str(), exposure_values[0], exposure_values[1],
            exposure_values[2], exposure_values[3], exposure_values[4], exposure_scale);
    out->projection_kind = 0;
    if (const auto projection = column(out->camera_path, "projection")) {
        std::string projection_name;
        if (projection->semantic == OVSTAGE_SEMANTIC_TOKEN_ID &&
            projection->bytes().size() == sizeof(uint64_t)) {
            (void)dict_token_string(
                dict, load_u64_at(projection->bytes().data()),
                &projection_name);
        } else {
            projection_name.assign(
                reinterpret_cast<const char*>(projection->bytes().data()),
                projection->bytes().size());
        }
        out->projection_kind = projection_name == "orthographic" ? 1
                             : projection_name == "perspective" ? 0
                                                                  : 2;
    }
    out->meters_per_unit = kUsdFallbackMetersPerUnit;
    if (const auto c = column("/", "usd-metadata:metersPerUnit"); c && c->bytes().size() >= sizeof(double)) {
        double value = 0;
        std::memcpy(&value, c->bytes().data(), sizeof(double));
        if (std::isfinite(value) && value > 0) out->meters_per_unit = value;
    }

    // SensorConfigUtils in OVRTX 0.4 compares the exact USD prim type name.
    // Camera's config fallback is auto-triggered; all other sensor types use
    // the Config default of 30 Hz. An unresolved type consequently follows
    // the non-Camera fallback, just as the source's string comparison does.
    std::string sensor_type;
    if (const auto type = column(out->camera_path, "usd-prim-type");
        type && type->bytes().size() == sizeof(uint64_t))
        (void)dict_token_string(dict, load_u64_at(type->bytes().data()), &sensor_type);
    const bool is_camera = sensor_type == "Camera";

    // Modern frameRate presence always wins, including when its value/type is
    // invalid. Legacy tickRate is only a compatibility spelling when the
    // modern column is absent. Invalid config does not reject the step: the
    // official loader retains Camera auto or the non-Camera 30-Hz default.
    ovrtx_ovgl_cadence::Definition cadence;
    cadence.frame_rate = ovrtx_ovgl_cadence::Rational{30.0, 1.0};
    const auto modern_rate = column(out->camera_path, "omni:sensor:frameRate");
    const auto legacy_rate = modern_rate ? decltype(modern_rate){} : column(out->camera_path, "omni:sensor:tickRate");
    bool scheduled_rate = false;
    bool valid_legacy_rate = false;
    double effective_rate_hz = 30.0;

    if (modern_rate) {
        ovrtx_ovgl_cadence::Rational authored;
        double period_seconds = 0.0;
        double start_seconds = 0.0;
        if (pulled_rational_f64(*modern_rate, &authored) &&
            authored.numerator > 1.0e-9 &&
            authored.denominator > 1.0e-9) {
            cadence.frame_rate = authored;
            scheduled_rate = ovrtx_ovgl_cadence::definition_values(
                cadence, &period_seconds, &start_seconds) &&
                ovrtx_ovgl_cadence::rational_value(
                    cadence.frame_rate, &effective_rate_hz);
        }
    } else if (legacy_rate) {
        double hz = 0.0;
        double period_seconds = 0.0;
        double start_seconds = 0.0;
        if (pulled_float_scalar(*legacy_rate, &hz) && hz > 0.0) {
            cadence.frame_rate = ovrtx_ovgl_cadence::Rational{hz, 1.0};
            scheduled_rate = ovrtx_ovgl_cadence::definition_values(
                cadence, &period_seconds, &start_seconds);
            if (scheduled_rate) {
                effective_rate_hz = hz;
                valid_legacy_rate = true;
            }
        }
    }

    if (!scheduled_rate) {
        cadence.frame_rate = ovrtx_ovgl_cadence::Rational{30.0, 1.0};
        effective_rate_hz = 30.0;
        out->auto_triggered_sensor = is_camera;
        out->has_sensor_rate = !is_camera;
    } else {
        out->auto_triggered_sensor = false;
        out->has_sensor_rate = true;
    }

    // startTime and frameLimit are loaded independently of frameRate. A bad or
    // missing startTime keeps zero and a bad or missing frameLimit keeps
    // unlimited. A valid legacy-only rate may pair with the scalar startTime
    // used by older SDG scenes; every modern/fallback path expects the
    // official double2 spelling.
    if (const auto start = column(out->camera_path, "omni:sensor:startTime")) {
        ovrtx_ovgl_cadence::Rational authored_start;
        bool valid_start = false;
        if (valid_legacy_rate) {
            double value = 0.0;
            valid_start = pulled_float_scalar(*start, &value) && value >= 0.0;
            authored_start = ovrtx_ovgl_cadence::Rational{value, 1.0};
        } else {
            valid_start = pulled_rational_f64(*start, &authored_start) &&
                authored_start.numerator > 1.0e-9 &&
                authored_start.denominator > 1.0e-9;
        }
        double start_seconds = 0.0;
        int64_t start_nanoseconds = 0;
        valid_start = valid_start &&
            ovrtx_ovgl_cadence::rational_value(
                authored_start, &start_seconds) &&
            start_seconds >= 0.0 &&
            ovrtx_ovgl_cadence::fixed_precision_time_nanoseconds(
                start_seconds, &start_nanoseconds) ==
                ovrtx_ovgl_cadence::ScheduleError::kNone &&
            start_nanoseconds >= 0;
        if (valid_start) cadence.start_time = authored_start;
    }
    // frameLimit applies with or without an OmniSensor API schema, as in OVRTX.
    if (const auto limit = column(out->camera_path, "omni:sensor:frameLimit"))
        (void)pulled_frame_limit(*limit, &cadence.frame_limit);
    out->sensor_cadence = cadence;

    // captureDuration is another independent safe fallback. Preserve a valid
    // positive authored rational even when it rounds below one nanosecond:
    // official OVRTX then selects the instant path instead of supplying a
    // default exposure. Missing/invalid non-Camera exposure defaults to one
    // frame period; Camera's fallback remains instantaneous.
    bool valid_authored_duration = false;
    if (const auto duration = column(out->camera_path, "omni:sensor:captureDuration")) {
        ovrtx_ovgl_cadence::Rational authored_duration;
        double duration_seconds = 0.0;
        int64_t duration_nanoseconds = 0;
        valid_authored_duration =
            pulled_rational_f64(*duration, &authored_duration) &&
            authored_duration.numerator > 0.0 &&
            authored_duration.denominator > 0.0 &&
            ovrtx_ovgl_cadence::rational_value(
                authored_duration, &duration_seconds) &&
            duration_seconds > 0.0 &&
            ovrtx_ovgl_cadence::fixed_precision_time_nanoseconds(
                duration_seconds, &duration_nanoseconds) ==
                ovrtx_ovgl_cadence::ScheduleError::kNone &&
            duration_nanoseconds >= 0;
        if (valid_authored_duration) {
            out->capture_duration = authored_duration;
            out->continuous_exposure = duration_nanoseconds > 0;
        }
    }
    if (!is_camera && !valid_authored_duration) {
        out->capture_duration =
            ovrtx_ovgl_cadence::Rational{1.0, effective_rate_hz};
        double duration_seconds = 0.0;
        int64_t duration_nanoseconds = 0;
        if (ovrtx_ovgl_cadence::rational_value(
                out->capture_duration, &duration_seconds) &&
            ovrtx_ovgl_cadence::fixed_precision_time_nanoseconds(
                duration_seconds, &duration_nanoseconds) ==
                ovrtx_ovgl_cadence::ScheduleError::kNone)
            out->continuous_exposure = duration_nanoseconds > 0;
    }

    // The public schema fallback is true. Wrong-typed authored values are
    // ignored rather than rejecting the product.
    if (const auto partial = column(out->camera_path,
            "omni:sensor:Core:partialOutputs")) {
        bool authored_partial = true;
        if (pulled_bool_scalar(*partial, &authored_partial))
            out->partial_outputs = authored_partial;
    }
    return true;
}

bool derive_render_product(const PulledScene& scene, path_dictionary_instance_t* dict,
                           const std::string& product, const char* stage_word,
                           DerivedProduct* out, std::string* err) {
    return derive_product([&](const std::string& path, const char* name) {
        return ovr::source::columnValue(pulled_live_column(scene, path, name));
    }, dict, product, stage_word, out, err);
}

bool derive_render_product(const ovr::source::SceneReadContext& source,
                           const std::string& product, const char* stage_word,
                           DerivedProduct* out, std::string* err) {
    if (!source.hasSnapshot()) {
        *err = "render product derivation requires acquired inputs";
        return false;
    }
    try {
        return derive_product([&](const std::string& path, const char* name) {
            source.requireAcquired(path, name);
            const auto value = source.snapshotValue(path, name);
            return value && !value->deleted ? value : std::nullopt;
        }, ovstage_get_path_dictionary(source.sourceStage()), product, stage_word, out, err);
    } catch (const std::exception& error) {
        *err = error.what();
        return false;
    }
}

}
