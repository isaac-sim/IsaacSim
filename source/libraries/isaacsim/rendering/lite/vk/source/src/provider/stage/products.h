// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include "scene_sync.h"

extern "C++" {
namespace ovr::provider::stage {

// Speculative first-use backend construction from public product metadata.
// Ordinary full-source derivation remains authoritative before rendering.
ovr_backend_preparation* prepare_product_backend(be_ctx*, ovstage_ordinal_t,
    const char* const*, size_t, double step_start, double step_end) noexcept;

struct ScheduledFrame {
    // Renderer interval can differ from the public frame interval for a
    // completed exposure: the final slice renders only its intersection with
    // this simulation step, while output metadata spans the retained full
    // exposure. Incomplete completion-only slices execute but do not publish.
    double render_start_time = 0.0;
    double render_end_time = 0.0;
    double output_start_time = 0.0;
    double output_end_time = 0.0;
    bool publish_output = true;
};
using SensorRenderPlan = std::vector<std::vector<ScheduledFrame>>;

void camera_view_definition(
    const DerivedProduct& product,
    ovrtx_ovgl_camera_history::ViewDefinition* view) noexcept;

void prepare_camera_history(const DerivedProduct& product,
                            be_ctx::SensorHistory* history) noexcept;

void set_instant_frame(double timestamp, ScheduledFrame* frame) noexcept;

bool same_capture_definition(const be_ctx::SensorHistory& history,
                             const DerivedProduct& product) noexcept;

void assign_capture_definition(const DerivedProduct& product,
                               be_ctx::SensorHistory* history) noexcept;

uint64_t completed_callback_count(
    const be_ctx::SensorHistory& history) noexcept;

// updateSensorConfig in official OVRTX replaces timing configuration without
// recreating SensorInfo. SensorInfo is keyed by RenderProduct path, so its
// callback bookkeeping survives both a config edit and a different sensor
// binding on that same product. Omission/reset remain cold. Camera/view pose
// history is a separate concern and is preserved only for the same binding.
// Split/full-start are mode-independent SensorInfo fields: even a transition
// to instant/auto retains them until an accepted full callback clears the
// partial exposure.
void inherit_live_sensor_state(const be_ctx::SensorHistory& previous,
                               be_ctx::SensorHistory* next,
                               bool preserve_camera_history) noexcept;

void apply_full_callback_metadata(be_ctx::SensorHistory* history,
                                  ScheduledFrame* frame) noexcept;

// Official callForEachSampleInWindow discards generated sampleTime, so a wide
// intersection can issue multiple callbacks with the same render interval.
// Keep every callback and its public-output cardinality even though OVGL's
// raster images are duplicate: partial policy can hide incomplete callbacks,
// while the completing callback carries full-exposure metadata.
void append_continuous_execution(
    const ovrtx_ovgl_cadence::ExposureSlice& slice, bool partial_outputs,
    std::vector<ScheduledFrame>* frames);

// Build a transactional cadence plan. `next_history` contains exactly the
// selected products in this set, so committing it after a successful render
// also implements the 0.4 omission rule for cadence and camera endpoints. The
// public interval for an instant sensor is (step_start, step_end], with the
// official paused-capture exception at startTime. Fresh/reintroduced sensors
// discard completion counters while retaining the authored startTime tick
// grid.
bool plan_sensor_frames(
    const be_ctx* be, const std::vector<DerivedProduct>& products,
    double step_start, double step_end, SensorRenderPlan* out_plan,
    std::map<std::string, be_ctx::SensorHistory>* next_history,
    std::string* err);

// Render one derived product on the (already sealed + hierarchy-updated)
// backend stage at `render_ordinal`: the caller supplies the sampled camera
// world pose while projection comes from the derivation snapshot. Scene
// geometry remains at `render_ordinal`; this path does not claim motion
// interpolation for anything except the camera. One ovgl_render_frame then
// publishes the rasterizer-expressible vars: LdrColor/LdrColorSD and
// DistanceToImagePlaneSD. Non-expressible vars (HdrColor, NormalSD,
// PointCloud, ...) are ABSENT — an honest, documented gap.
bool render_derived_product(be_ctx* be,
                            const DerivedProduct& product,
                            ovstage_ordinal_t render_ordinal,
                            const ovrtx_ovgl_camera_history::Matrix4&
                                camera_world_xform,
                            double frame_start_time, double frame_end_time,
                            bool publish_output,
                            std::string* err);

bool render_sensor_plan(be_ctx* be,
                        const std::vector<DerivedProduct>& products,
                        const SensorRenderPlan& plan,
                        ovstage_ordinal_t render_ordinal,
                        double step_start, double step_end,
                        std::map<std::string, be_ctx::SensorHistory>*
                            next_history,
                        std::string* err,
                        const ovr::source::SceneReadContext* source_context = nullptr);

}
}
