// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "provider/source/attribute_snapshot.h"
#include "provider/compat/backend/sensor_cadence.h"
#include <ovx/path_dictionary/path_dictionary.h>
#include <string>
#include <vector>

struct DerivedRenderVar {
    std::string path;
    std::string source_name;
    std::string source_type;
};

struct DerivedProduct {
    std::string path;
    std::string camera_path;
    int32_t width = 0, height = 0;
    std::vector<DerivedRenderVar> vars;
    // Optional RenderProduct dataWindowNDC crop (x0, y0, x1, y1 in [0,1]).
    bool has_data_window = false;
    float data_window[4] = {0.f, 0.f, 1.f, 1.f};
    // Camera projection scalars + stage meters-per-unit, resolved from the
    // same pulled snapshot the product was derived from. Carrying them here
    // lets a cached derivation render without re-pulling the scene (the
    // local lane's per-step full pull measured 292 ms on Kitchen_set); any
    // edit to these authored values is a non-transform change, which the
    // fast-path classifier routes back through a full re-derive.
    float focal = 50.0f;               // kUsdDefaultFocalLength
    float h_aperture = 20.955f;        // kUsdDefaultHorizontalAperture
    float camera_exposure = 1.f;       // UsdGeomCamera linear exposure scale
    // UsdGeomCamera horizontal/verticalApertureOffset (aperture units) and
    // clippingRange; zero clipping keeps the renderer's automatic range.
    float aperture_offset[2] = {0.f, 0.f};
    float clipping_range[2] = {0.f, 0.f};
    int32_t projection_kind = 0;       // perspective=0, orthographic=1
    // No verticalAperture: the vertical half-angle is conformed from
    // horizontalAperture and this product's own aspect, so the camera's
    // verticalAperture never reaches the projection. See the aperture-axis
    // note in render_derived_product for the measurements behind that.
    double meters_per_unit = 0.0;
    // Sensor cadence is authored on the bound Camera/Lidar prim.  The released
    // schema uses rational double2 values plus a signed int frameLimit (an
    // unsigned int in earlier schemas); old SDG fixtures use float
    // tickRate/startTime. Missing or invalid modern timing takes the official
    // type fallback: Camera is auto-triggered and every other prim runs
    // periodically at 30 Hz.
    bool has_sensor_rate = false;
    // Camera's fallback (including modern frameRate=(0, positive denominator))
    // is auto-triggered: one frame on every public step, including delta=0.
    // This remains distinct from an ordinary viewport so frameLimit and
    // omission/reset activation history can be honored.
    bool auto_triggered_sensor = false;
    // A positive captureDuration that survives OVRTX's double -> fixed-ns
    // conversion selects continuous-exposure scheduling. Keep the authored
    // rational so a timing-definition edit can rebuild its tick grid using
    // the same value semantics as frameRate/startTime while retaining the
    // official SensorInfo completion/split state.
    bool continuous_exposure = false;
    ovrtx_ovgl_cadence::Rational capture_duration{0.0, 1.0};
    // Core schema default is true: publish incomplete exposure slices unless
    // the sensor explicitly requests completion-only output. Full
    // completions are always published.
    bool partial_outputs = true;
    // Preserve both authored double2 components.  Collapsing frameRate to Hz
    // and then repeatedly adding 1/Hz loses the rational phase over long runs.
    // Legacy scalar tickRate/startTime are represented as value/1.
    ovrtx_ovgl_cadence::Definition sensor_cadence{};
};

namespace ovr::source { class SceneReadContext; }
namespace ovr::provider::stage {
// One derived render product (camera binding, resolution, ordered vars),
// resolved from a pulled scene BEFORE any mirror mutation so a bad product
// fails the step without advancing the mirror ordinal. `stage_word` keeps the
// t60-pinned attached-lane messages byte-exact while the detached lane
// (extra E2) names its own stage.
bool derive_render_product(const ovr::source::PulledScene& scene,
                           path_dictionary_instance_t* dict,
                           const std::string& product, const char* stage_word,
                           DerivedProduct* out, std::string* err);

bool derive_render_product(const ovr::source::SceneReadContext&,
                           const std::string& product, const char* stage_word,
                           DerivedProduct* out, std::string* err);

} // namespace ovr::provider::stage
