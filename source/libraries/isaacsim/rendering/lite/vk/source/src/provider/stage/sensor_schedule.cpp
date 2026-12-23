// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "products.h"

namespace ovr::provider::stage {

void camera_view_definition(
    const DerivedProduct& product,
    ovrtx_ovgl_camera_history::ViewDefinition* view) noexcept{
    if (!view) return;
    view->width = product.width;
    view->height = product.height;
    view->projection_kind = product.projection_kind;
    view->focal_length = product.focal;
    view->horizontal_aperture = product.h_aperture;
    view->has_data_window = product.has_data_window;
    for (size_t i = 0; i < view->data_window.size(); ++i)
        view->data_window[i] = product.data_window[i];
}

void prepare_camera_history(const DerivedProduct& product,
                            be_ctx::SensorHistory* history) noexcept{
    if (!history) return;
    ovrtx_ovgl_camera_history::ViewDefinition view;
    camera_view_definition(product, &view);
    // Official evidence establishes history on a configured sensor view but
    // does not establish preservation across view replacement. Be
    // conservative: resolution, projection, consumed intrinsics, and crop
    // edits start cold. Camera transform is deliberately not in this key.
    (void)ovrtx_ovgl_camera_history::prepare_view_definition(
        &history->camera, view);
}

void set_instant_frame(double timestamp, ScheduledFrame* frame) noexcept{
    if (!frame) return;
    frame->render_start_time = timestamp;
    frame->render_end_time = timestamp;
    frame->output_start_time = timestamp;
    frame->output_end_time = timestamp;
}

bool same_capture_definition(const be_ctx::SensorHistory& history,
                             const DerivedProduct& product) noexcept{
    return history.continuous_exposure == product.continuous_exposure &&
           ovrtx_ovgl_cadence::equivalent_rational(
               history.capture_duration, product.capture_duration);
}

void assign_capture_definition(const DerivedProduct& product,
                               be_ctx::SensorHistory* history) noexcept{
    if (!history) return;
    history->continuous_exposure = product.continuous_exposure;
    history->partial_outputs = product.partial_outputs;
    history->capture_duration = product.capture_duration;
}

// Counts include frames the limit blocked, and a timing-mode switch carries
// the count over as is: a periodic sensor switched to continuous exposure
// starts with its blocked ticks as completed exposures.
uint64_t completed_callback_count(
    const be_ctx::SensorHistory& history) noexcept{
    if (!history.has_sensor_rate) return 0;
    if (history.auto_triggered) return history.auto_frames_produced;
    if (history.continuous_exposure)
        return history.continuous.completed_frame_count;
    return history.cadence.completed_frame_count;
}

void inherit_live_sensor_state(const be_ctx::SensorHistory& previous,
                               be_ctx::SensorHistory* next,
                               bool preserve_camera_history) noexcept{
    if (!next) return;
    if (preserve_camera_history) next->camera = previous.camera;
    next->frame_split_index = previous.frame_split_index;
    next->full_frame_start_nanoseconds =
        previous.full_frame_start_nanoseconds;
    next->full_frame_start_time = previous.full_frame_start_time;
    const uint64_t completed = completed_callback_count(previous);
    if (!next->has_sensor_rate) return;
    if (next->auto_triggered) {
        next->auto_frames_produced = completed;
    } else if (next->continuous_exposure) {
        next->continuous.completed_frame_count = completed;
        // A limit edit keeps dropping the slices of an interrupted exposure
        // while the tick grid is unchanged.
        if (previous.has_sensor_rate && !previous.auto_triggered &&
            previous.continuous_exposure &&
            ovrtx_ovgl_cadence::equivalent_rational(
                previous.continuous.definition.cadence.frame_rate,
                next->continuous.definition.cadence.frame_rate) &&
            ovrtx_ovgl_cadence::equivalent_rational(
                previous.continuous.definition.cadence.start_time,
                next->continuous.definition.cadence.start_time)) {
            next->continuous.dropping = previous.continuous.dropping;
            next->continuous.dropping_until_tick =
                previous.continuous.dropping_until_tick;
        }
        next->continuous.frame_split_index = next->frame_split_index;
        next->continuous.full_frame_start_nanoseconds =
            next->full_frame_start_nanoseconds;
        next->continuous.full_frame_start_time =
            next->full_frame_start_time;
    } else {
        next->cadence.completed_frame_count = completed;
    }
}

void apply_full_callback_metadata(be_ctx::SensorHistory* history,
                                  ScheduledFrame* frame) noexcept{
    if (!history || !frame) return;
    if (history->frame_split_index == 0) {
        history->full_frame_start_time = frame->render_start_time;
        int64_t start_nanoseconds = 0;
        if (ovrtx_ovgl_cadence::fixed_precision_time_nanoseconds(
                frame->render_start_time, &start_nanoseconds) ==
            ovrtx_ovgl_cadence::ScheduleError::kNone)
            history->full_frame_start_nanoseconds = start_nanoseconds;
    }
    frame->output_start_time = history->full_frame_start_time;
    frame->output_end_time = frame->render_end_time;
    history->frame_split_index = 0;
}

void append_continuous_execution(
    const ovrtx_ovgl_cadence::ExposureSlice& slice, bool partial_outputs,
    std::vector<ScheduledFrame>* frames){
    ScheduledFrame frame;
    frame.render_start_time = slice.render_start_time;
    frame.render_end_time = slice.render_end_time;
    frame.output_start_time = slice.is_full_frame
        ? slice.full_frame_start_time : slice.render_start_time;
    frame.output_end_time = slice.render_end_time;
    frame.publish_output = partial_outputs || slice.is_full_frame;
    frames->push_back(frame);
}

bool plan_sensor_frames(
    const be_ctx* be, const std::vector<DerivedProduct>& products,
    double step_start, double step_end, SensorRenderPlan* out_plan,
    std::map<std::string, be_ctx::SensorHistory>* next_history,
    std::string* err){
    if (!be || !out_plan || !next_history || !err ||
        !std::isfinite(step_start) || !std::isfinite(step_end) ||
        step_start < 0.0 || step_end < step_start) {
        if (err) *err = "invalid sensor step interval";
        return false;
    }
    constexpr size_t kMaxFramesPerStep =
        ovrtx_ovgl_cadence::kMaxFramesPerStep;
    // The safety limit applies to the source callback stream, including
    // duplicate render intervals emitted by official continuous scheduling.
    size_t total_callbacks = 0;
    out_plan->assign(products.size(), {});
    next_history->clear();

    for (size_t i = 0; i < products.size(); ++i) {
        const DerivedProduct& product = products[i];
        if (!product.has_sensor_rate && !product.auto_triggered_sensor) {
            be_ctx::SensorHistory history;
            const auto previous = be->sensor_history.find(product.path);
            if (previous != be->sensor_history.end() &&
                previous->second.sensor_path == product.camera_path &&
                !previous->second.has_sensor_rate) {
                history = previous->second;
            } else {
                history.sensor_path = product.camera_path;
                history.has_sensor_rate = false;
                history.auto_triggered = false;
                if (previous != be->sensor_history.end() &&
                    previous->second.sensor_path == product.camera_path)
                    history.camera = previous->second.camera;
            }
            // Delivery policy is not scheduler identity. Preserve frame-limit
            // and split state when partialOutputs changes mid-exposure.
            history.partial_outputs = product.partial_outputs;
            prepare_camera_history(product, &history);
            // Official 0.4 treats an ordinary RenderProduct as an instant
            // endpoint sample, including for a zero-duration step.
            ScheduledFrame frame;
            set_instant_frame(step_end, &frame);
            (*out_plan)[i].push_back(frame);
            if (++total_callbacks > kMaxFramesPerStep) {
                *err = "sensor schedule exceeds the per-step frame safety limit";
                return false;
            }
            (*next_history)[product.path] = history;
            continue;
        }

        if (product.auto_triggered_sensor) {
            be_ctx::SensorHistory history;
            auto previous = be->sensor_history.find(product.path);
            if (previous != be->sensor_history.end() &&
                previous->second.sensor_path == product.camera_path &&
                previous->second.has_sensor_rate &&
                previous->second.auto_triggered &&
                previous->second.auto_frame_limit ==
                    product.sensor_cadence.frame_limit &&
                same_capture_definition(previous->second, product)) {
                history = previous->second;
            } else {
                history.sensor_path = product.camera_path;
                history.has_sensor_rate = true;
                history.auto_triggered = true;
                history.auto_frame_limit = product.sensor_cadence.frame_limit;
                assign_capture_definition(product, &history);
                if (previous != be->sensor_history.end())
                    inherit_live_sensor_state(
                        previous->second, &history,
                        previous->second.sensor_path == product.camera_path);
            }
            history.partial_outputs = product.partial_outputs;
            prepare_camera_history(product, &history);
            // As in OVRTX, a step the limit blocks still advances the frame
            // count, so a limit raised later admits none that have passed.
            // Continuous exposures count only the callbacks they schedule.
            if (history.auto_frames_produced >= history.auto_frame_limit) {
                if (!product.continuous_exposure) ++history.auto_frames_produced;
            } else {
                bool schedule_callback = true;
                ScheduledFrame frame;
                set_instant_frame(step_end, &frame);
                if (product.continuous_exposure) {
                    // Auto-trigger bypasses the authored tick grid. Official
                    // OVRTX schedules one full callback over the complete
                    // public simulation interval and applies the continuous
                    // 10 us filter before budget and frame-limit state.
                    int64_t start_nanoseconds = 0;
                    int64_t end_nanoseconds = 0;
                    const auto start_error =
                        ovrtx_ovgl_cadence::fixed_precision_time_nanoseconds(
                            step_start, &start_nanoseconds);
                    const auto end_error =
                        ovrtx_ovgl_cadence::fixed_precision_time_nanoseconds(
                            step_end, &end_nanoseconds);
                    if (start_error !=
                            ovrtx_ovgl_cadence::ScheduleError::kNone ||
                        end_error !=
                            ovrtx_ovgl_cadence::ScheduleError::kNone ||
                        end_nanoseconds < start_nanoseconds) {
                        *err = "invalid sensor step interval";
                        return false;
                    }
                    schedule_callback =
                        end_nanoseconds - start_nanoseconds >=
                        ovrtx_ovgl_cadence::
                            kDefaultMinimumContinuousRenderDurationNanoseconds;
                    if (schedule_callback) {
                        frame.render_start_time = std::clamp(
                            ovrtx_ovgl_cadence::nanoseconds_to_seconds(
                                start_nanoseconds),
                            step_start, step_end);
                        frame.render_end_time = std::clamp(
                            ovrtx_ovgl_cadence::nanoseconds_to_seconds(
                                end_nanoseconds),
                            step_start, step_end);
                        frame.output_start_time = frame.render_start_time;
                        frame.output_end_time = frame.render_end_time;
                    }
                }
                if (schedule_callback) {
                    if (total_callbacks >= kMaxFramesPerStep) {
                        *err = "sensor schedule exceeds the per-step frame safety limit";
                        return false;
                    }
                    apply_full_callback_metadata(&history, &frame);
                    (*out_plan)[i].push_back(frame);
                    ++history.auto_frames_produced;
                    ++total_callbacks;
                }
            }
            (*next_history)[product.path] = history;
            continue;
        }

        if (product.continuous_exposure) {
            ovrtx_ovgl_cadence::ContinuousDefinition definition;
            definition.cadence = product.sensor_cadence;
            definition.capture_duration = product.capture_duration;

            be_ctx::SensorHistory history;
            const auto previous = be->sensor_history.find(product.path);
            if (previous != be->sensor_history.end() &&
                previous->second.sensor_path == product.camera_path &&
                previous->second.has_sensor_rate &&
                !previous->second.auto_triggered &&
                previous->second.continuous_exposure &&
                ovrtx_ovgl_cadence::same_continuous_definition(
                    previous->second.continuous, definition)) {
                history = previous->second;
            } else {
                history.sensor_path = product.camera_path;
                history.has_sensor_rate = true;
                history.auto_triggered = false;
                assign_capture_definition(product, &history);
                const auto init_error =
                    ovrtx_ovgl_cadence::initialize_continuous_history(
                        definition, step_start, &history.continuous);
                if (init_error !=
                    ovrtx_ovgl_cadence::ScheduleError::kNone) {
                    *err = "sensor prim '" + product.camera_path + "': " +
                           ovrtx_ovgl_cadence::schedule_error_string(
                               init_error);
                    return false;
                }
                if (previous != be->sensor_history.end())
                    inherit_live_sensor_state(
                        previous->second, &history,
                        previous->second.sensor_path == product.camera_path);
            }
            history.partial_outputs = product.partial_outputs;
            prepare_camera_history(product, &history);

            history.continuous.frame_split_index =
                history.frame_split_index;
            history.continuous.full_frame_start_nanoseconds =
                history.full_frame_start_nanoseconds;
            history.continuous.full_frame_start_time =
                history.full_frame_start_time;

            std::vector<ovrtx_ovgl_cadence::ExposureSlice> slices;
            ovrtx_ovgl_cadence::ContinuousHistory next_continuous;
            const auto schedule_error =
                ovrtx_ovgl_cadence::schedule_continuous_interval(
                    history.continuous, step_start, step_end,
                    kMaxFramesPerStep - total_callbacks, &slices,
                    &next_continuous);
            if (schedule_error !=
                ovrtx_ovgl_cadence::ScheduleError::kNone) {
                if (schedule_error ==
                    ovrtx_ovgl_cadence::ScheduleError::kTooManyFrames) {
                    *err = ovrtx_ovgl_cadence::schedule_error_string(
                        schedule_error);
                } else {
                    *err = "sensor prim '" + product.camera_path + "': " +
                           ovrtx_ovgl_cadence::schedule_error_string(
                               schedule_error);
                }
                return false;
            }
            total_callbacks += slices.size();
            for (const auto& slice : slices) {
                append_continuous_execution(
                    slice, product.partial_outputs, &(*out_plan)[i]);
            }
            history.continuous = next_continuous;
            history.frame_split_index =
                next_continuous.frame_split_index;
            history.full_frame_start_nanoseconds =
                next_continuous.full_frame_start_nanoseconds;
            history.full_frame_start_time =
                next_continuous.full_frame_start_time;
            (*next_history)[product.path] = history;
            continue;
        }

        be_ctx::SensorHistory history;
        auto previous = be->sensor_history.find(product.path);
        if (previous != be->sensor_history.end() &&
            previous->second.sensor_path == product.camera_path &&
            previous->second.has_sensor_rate &&
            !previous->second.auto_triggered &&
            !previous->second.continuous_exposure &&
            same_capture_definition(previous->second, product) &&
            ovrtx_ovgl_cadence::same_definition(
                previous->second.cadence, product.sensor_cadence)) {
            history = previous->second;
        } else {
            history.sensor_path = product.camera_path;
            history.has_sensor_rate = true;
            history.auto_triggered = false;
            assign_capture_definition(product, &history);
            const ovrtx_ovgl_cadence::ScheduleError init_error =
                ovrtx_ovgl_cadence::initialize_history(
                    product.sensor_cadence, step_start, &history.cadence);
            if (init_error != ovrtx_ovgl_cadence::ScheduleError::kNone) {
                *err = "sensor prim '" + product.camera_path + "': " +
                       ovrtx_ovgl_cadence::schedule_error_string(init_error);
                return false;
            }
            if (previous != be->sensor_history.end())
                inherit_live_sensor_state(
                    previous->second, &history,
                    previous->second.sensor_path == product.camera_path);
        }
        history.partial_outputs = product.partial_outputs;
        prepare_camera_history(product, &history);

        std::vector<double> timestamps;
        ovrtx_ovgl_cadence::History next_cadence;
        const ovrtx_ovgl_cadence::ScheduleError schedule_error =
            ovrtx_ovgl_cadence::schedule_interval(
                history.cadence, step_start, step_end,
                kMaxFramesPerStep - total_callbacks, &timestamps,
                &next_cadence);
        if (schedule_error != ovrtx_ovgl_cadence::ScheduleError::kNone) {
            if (schedule_error ==
                ovrtx_ovgl_cadence::ScheduleError::kTooManyFrames) {
                *err = ovrtx_ovgl_cadence::schedule_error_string(schedule_error);
            } else {
                *err = "sensor prim '" + product.camera_path + "': " +
                       ovrtx_ovgl_cadence::schedule_error_string(schedule_error);
            }
            return false;
        }
        for (double timestamp : timestamps) {
            ScheduledFrame frame;
            set_instant_frame(timestamp, &frame);
            apply_full_callback_metadata(&history, &frame);
            (*out_plan)[i].push_back(frame);
        }
        total_callbacks += timestamps.size();
        history.cadence = next_cadence;
        (*next_history)[product.path] = history;
    }
    return true;
}

}
