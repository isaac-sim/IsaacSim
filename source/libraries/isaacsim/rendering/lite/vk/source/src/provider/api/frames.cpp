// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "dispatch.h"
#include <chrono>
#include <ctime>

using namespace ovr::provider::api;

extern "C" {
// ── Sensor step / render output ──────────────────────────────────────────────

extern "C++" {
namespace {

// Validate + gather a step's render-product set. Duplicate paths are folded
// to one output in set order — the measured official shape (one step of
// {Front, Front} returns one /Render/Front output; verify-multiproduct edge
// probe, 2026-07-17). An empty set is rejected (official bindings refuse it:
// "At least one valid render product is required to step the renderer").
bool gather_product_set(const ovrtx_render_product_set_t& render_products,
                        const char* fn, std::vector<std::string>* out) {
    if (render_products.num_render_products > 0 && !render_products.render_products) {
        set_err(std::string(fn) + ": render product array is null");
        return false;
    }
    if (render_products.num_render_products < 1) {
        set_err(std::string(fn) + ": at least one render product is required");
        return false;
    }
    out->clear();
    out->reserve(render_products.num_render_products);
    for (size_t i = 0; i < render_products.num_render_products; ++i) {
        if (!validate_string_repr(render_products.render_products[i], fn,
                                  "render product path", false, true)) {
            return false;
        }
        std::string p = sv(render_products.render_products[i]);
        bool seen = false;
        for (const std::string& existing : *out)
            if (existing == p) { seen = true; break; }
        if (!seen) out->push_back(std::move(p));
    }
    return true;
}

// Collect the backend's per-product outputs (attached step or the detached
// real-RenderProduct step) into a StepResult, consuming per-product pending
// picks. Returns false with the thread error set on a malformed output.
bool collect_product_results(ovrtx_renderer_t* instance, StepResult* sr,
                             const char* fn) {
    size_t product_count = 0;
    if (be_attached_product_count(instance->be, &product_count) != 0) {
        set_err(std::string(fn) + ": step outputs are unavailable");
        return false;
    }
    for (size_t pi = 0; pi < product_count; ++pi) {
        const char* product_path = nullptr;
        double frame_start_time = 0.0;
        double frame_end_time = 0.0;
        if (be_attached_product_path(instance->be, pi, &product_path) != 0 ||
            be_attached_product_frame_time(instance->be, pi, &frame_start_time,
                                           &frame_end_time) != 0 ||
            !product_path || !std::isfinite(frame_start_time) ||
            !std::isfinite(frame_end_time) || frame_end_time < frame_start_time) {
            set_err(std::string(fn) + ": malformed attached output");
            return false;
        }
        auto product_it = std::find_if(
            sr->product_results.begin(), sr->product_results.end(),
            [&](const ProductResult& value) {
                return value.product_path == product_path;
            });
        if (product_it == sr->product_results.end()) {
            ProductResult product;
            product.product_path = product_path;
            sr->product_results.push_back(std::move(product));
            product_it = std::prev(sr->product_results.end());
        }
        ProductResult& pr = *product_it;
        FrameResult frame_result;
        frame_result.start_time = frame_start_time;
        frame_result.end_time = frame_end_time;
        int converged = 1;
        if (be_attached_product_converged(instance->be, pi, &converged) != 0) {
            set_err(std::string(fn) + ": malformed convergence status");
            return false;
        }
        frame_result.converged = converged != 0;
        size_t var_count = 0;
        if (be_attached_product_var_count(instance->be, pi, &var_count) != 0) {
            set_err(std::string(fn) + ": malformed attached output");
            return false;
        }
        for (size_t i = 0; i < var_count; ++i) {
            void* owner = nullptr;
            const char* render_var_path = nullptr;
            const char* source_name = nullptr;
            const char* source_type = nullptr;
            const uint8_t* data = nullptr;
            size_t nbytes = 0;
            int width = 0, height = 0;
            int format = 0;
            if (be_acquire_attached_product_var(
                    instance->be, pi, i, &owner, &render_var_path, &source_name,
                    &source_type, &data, &nbytes, &width, &height, &format) != 0) {
                set_err(std::string(fn) + ": malformed attached output");
                return false;
            }
            BackendFrameLease lease(owner);
            const size_t width_size = width > 0 ? static_cast<size_t>(width) : 0;
            const size_t height_size = height > 0 ? static_cast<size_t>(height) : 0;
            const bool dimensions_overflow =
                height_size != 0 && width_size >
                    std::numeric_limits<size_t>::max() / height_size / 4;
            if (!render_var_path || !source_name || !source_type || !data ||
                width <= 0 || height <= 0 ||
                dimensions_overflow ||
                // Both seam formats are 4 bytes/pixel: RGBA8 and f32 depth.
                nbytes != width_size * height_size * 4 ||
                (format != BE_VAR_FMT_RGBA8 && format != BE_VAR_FMT_F32_DEPTH)) {
                set_err(std::string(fn) + ": malformed attached output");
                return false;
            }
            auto frame = std::make_shared<RenderedFrame>();
            frame->backend_owner = lease.release();
            frame->backend_pixels = data;
            frame->backend_size = nbytes;
            if (format == BE_VAR_FMT_F32_DEPTH) {
                // Official depth-class payload: float32, channel-last (H,W,1)
                // (measured on the official 0.4 engine + upstream
                // test_camera_aovs spec).
                frame->shape = {height, width, 1};
                DLDataType f32;
                f32.code = kDLFloat;
                f32.bits = 32;
                f32.lanes = 1;
                frame->dtype = f32;
            } else {
                frame->shape = {height, width, 4};
            }
            StepVar var;
            var.render_var_path = render_var_path;
            var.source_name = source_name;
            var.source_type = source_type;
            var.frame = std::move(frame);
            var.handle = {instance->next_output_handle++};
            frame_result.vars.push_back(std::move(var));
        }
        // A pick consumed by this product's render surfaces as the PICK_HIT
        // var with the backend's REAL hits (GPU visibility query, sampled with this
        // product's camera current). Path ids are interned at collect time so
        // the mapped rows resolve through the renderer's path dictionary.
        auto pick_it = instance->pending_picks.find(pr.product_path);
        const bool include_tracked =
            pick_it != instance->pending_picks.end() &&
            (pick_it->second.flags & OVRTX_PICK_FLAG_INCLUDE_TRACKED_INFO) != 0;
        int has_pick = 0;
        size_t hit_count = 0;
        (void)be_pick_result(instance->be, pi, &has_pick, &hit_count);
        if (pick_it != instance->pending_picks.end() || has_pick) {
            StepVar pick;
            pick.render_var_path = OVRTX_RENDER_VAR_PICK_HIT;
            pick.source_name = OVRTX_RENDER_VAR_PICK_HIT;
            pick.source_type = "raw";
            pick.is_pick = true;
            for (size_t i = 0; i < hit_count; ++i) {
                const char* hit_path = nullptr;
                double pos[3] = {0, 0, 0};
                if (be_pick_hit(instance->be, pi, i, &hit_path, pos) != 0 || !hit_path)
                    continue;
                PickHit hit;
                hit.geometry_id = ovr_product_selection_geometry_id(instance->be, pi, i);
                hit.path_id = intern_path_id(instance, hit_path);
                if (hit.path_id == 0) {
                    set_err(std::string(fn) + ": failed to intern a pick-hit prim path");
                    return false;
                }
                if (include_tracked) {
                    hit.world_pos[0] = pos[0];
                    hit.world_pos[1] = pos[1];
                    hit.world_pos[2] = pos[2];
                }
                pick.pick_hits.push_back(hit);
            }
            pick.tracked_count = include_tracked ? static_cast<uint32_t>(pick.pick_hits.size()) : 0;
            pick.handle = {instance->next_output_handle++};
            frame_result.vars.push_back(std::move(pick));
            if (pick_it != instance->pending_picks.end())
                instance->pending_picks.erase(pick_it);
        }
        pr.frames.push_back(std::move(frame_result));
    }
    return true;
}

// The backend renders synchronously but stages cadence until all API-side
// vectors, handles and lookup entries are safely stored. This also covers an
// exception caught by guard_c_api: unwinding discards the staged history.
class BackendSensorHistoryTransaction {
public:
    explicit BackendSensorHistoryTransaction(be_ctx* backend) : backend_(backend) {}
    BackendSensorHistoryTransaction(const BackendSensorHistoryTransaction&) = delete;
    BackendSensorHistoryTransaction& operator=(
        const BackendSensorHistoryTransaction&) = delete;
    ~BackendSensorHistoryTransaction() {
        if (armed_) be_discard_sensor_history(backend_);
    }
    void arm() noexcept { armed_ = true; }
    void commit() noexcept {
        if (!armed_) return;
        be_commit_sensor_history(backend_);
        armed_ = false;
    }

private:
    be_ctx* backend_ = nullptr;
    bool armed_ = false;
};

// Register a finalized StepResult and advance the sensor clock.
ovrtx_step_result_handle_t store_step_result(
    ovrtx_renderer_t* instance, std::unique_ptr<StepResult> sr,
    const ovrtx_ovgl_cadence::CompensatedClock& next_clock) {
    sr->finalize();
    const ovrtx_step_result_handle_t h{instance->next_step_handle++};
    for (size_t pi = 0; pi < sr->product_results.size(); ++pi)
        for (size_t fi = 0; fi < sr->product_results[pi].frames.size(); ++fi)
            for (size_t vi = 0;
                 vi < sr->product_results[pi].frames[fi].vars.size(); ++vi)
                instance->output_to_step[
                    sr->product_results[pi].frames[fi].vars[vi].handle] =
                    std::make_tuple(h, pi, fi, vi);
    instance->steps[h] = std::move(sr);
    instance->simulation_clock = next_clock;
    return h;
}

}  // namespace
}  // extern "C++"

ovrtx_enqueue_result_t provider_step(ovrtx_renderer_t* instance,
                                  ovrtx_render_product_set_t render_products,
                                  double delta_time,
                                  ovrtx_step_result_handle_t* out_step_result_handle) {
    if (out_step_result_handle) *out_step_result_handle = {};
    return guard_c_api("provider_step",
                       ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE},
                       [&]() -> ovrtx_enqueue_result_t {
    clear_err();
    if (!instance || !instance->be || !out_step_result_handle) {
        set_err("provider_step: null argument");
        return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    }
    if (instance->attached) {
        set_err("provider_step: renderer is attached to an ovstage; use provider_step_with_stage");
        return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    }
    std::vector<std::string> product_set;
    if (!gather_product_set(render_products, "provider_step", &product_set))
        return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    ovrtx_ovgl_cadence::CompensatedClock next_clock;
    const ovrtx_ovgl_cadence::ClockError clock_error =
        instance->simulation_clock.advanced(delta_time, &next_clock);
    if (clock_error != ovrtx_ovgl_cadence::ClockError::kNone) {
        if (clock_error ==
            ovrtx_ovgl_cadence::ClockError::kCollapsedDelta) {
            set_err("provider_step: positive delta time does not advance the "
                    "portable integer-nanosecond ABI timeline");
        } else if (clock_error ==
                   ovrtx_ovgl_cadence::ClockError::kOutOfRange) {
            set_err("provider_step: end time is outside the portable "
                    "integer-nanosecond timeline");
        } else {
            set_err("provider_step: delta time must be finite and non-negative");
        }
        return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    }
    // The backend commits cadence history transactionally and retains only
    // the products in this set. Raster accumulation itself remains one-pass
    // (progression 1); materials may still be preparing asynchronously.

    // Lane routing (extra E2): a set naming real RenderProduct prims on the
    // renderer's own (population-ingested) stage renders them exactly like
    // the attach lane; the synthetic /Render/Product + camera side-channel
    // remains the legacy fallback when the stage holds no such product.
    const bool synthetic_lane =
        product_set.size() == 1 && product_set[0] == kSyntheticRenderProduct &&
        !be_stage_has_render_product(instance->be, kSyntheticRenderProduct);

    auto sr = std::make_unique<StepResult>();
    sr->start_time = instance->simulation_clock.value();
    sr->end_time = next_clock.value();

    if (synthetic_lane) {
        char err[256] = {0};
        if (be_step(instance->be, err, sizeof(err)) != 0) {
            set_err(std::string("provider_step: ") + err);
            return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
        }
        void* owner = nullptr;
        const uint8_t* rendered = nullptr;
        size_t rendered_size = 0;
        int width = 0;
        int height = 0;
        if (be_acquire_output(instance->be, &owner, &rendered, &rendered_size,
                              &width, &height) != 0) {
            set_err("provider_step: rendered output is unavailable");
            return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
        }
        BackendFrameLease lease(owner);
        if (!rendered || width <= 0 || height <= 0) {
            set_err("provider_step: rendered output is unavailable");
            return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
        }
        const size_t w = static_cast<size_t>(width);
        const size_t hgt = static_cast<size_t>(height);
        if (w > std::numeric_limits<size_t>::max() / hgt / 4) {
            set_err("provider_step: rendered output dimensions overflow host storage");
            return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
        }
        if (rendered_size != w * hgt * 4) {
            set_err("provider_step: rendered output byte size is malformed");
            return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
        }
        auto frame = std::make_shared<RenderedFrame>();
        frame->backend_owner = lease.release();
        frame->backend_pixels = rendered;
        frame->backend_size = rendered_size;
        frame->shape = {height, width, 4};

        ProductResult pr;
        pr.product_path = kSyntheticRenderProduct;
        FrameResult frame_result;
        frame_result.start_time = sr->start_time;
        frame_result.end_time = sr->end_time;
        frame_result.converged = !be_materials_pending(instance->be);
        StepVar color;
        color.render_var_path = "rgb";  // the legacy lane's synthetic single var
        color.source_name = "rgb";
        color.source_type = "raw";
        color.frame = std::move(frame);
        color.handle = {instance->next_output_handle++};
        frame_result.vars.push_back(std::move(color));

        // A pick enqueued for this product is consumed by this step: the rect
        // is sampled against the just-rendered scene via the GPU visibility query
        // (the synthetic lane has exactly one camera, current right now).
        auto pick_it = instance->pending_picks.find(pr.product_path);
        if (pick_it != instance->pending_picks.end()) {
            StepVar pick;
            pick.render_var_path = OVRTX_RENDER_VAR_PICK_HIT;
            pick.source_name = OVRTX_RENDER_VAR_PICK_HIT;
            pick.source_type = "raw";
            pick.is_pick = true;
            const PendingPick& rect = pick_it->second;
            const bool include_tracked =
                (rect.flags & OVRTX_PICK_FLAG_INCLUDE_TRACKED_INFO) != 0;
            const size_t kMaxHits = 4096;
            std::vector<const char*> hit_paths(kMaxHits, nullptr);
            std::vector<double> hit_pos(kMaxHits * 3, 0.0);
            size_t hits = kMaxHits;
            if (be_pick_rect(instance->be, rect.left, rect.top, rect.right, rect.bottom,
                             hit_paths.data(), hit_pos.data(), &hits) != 0) {
                set_err(std::string("provider_step: ") + be_last_error());
                return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
            }
            for (size_t i = 0; i < hits; ++i) {
                if (!hit_paths[i]) continue;
                PickHit hit;
                hit.geometry_id = ovr_immediate_selection_geometry_id(instance->be, i);
                hit.path_id = intern_path_id(instance, hit_paths[i]);
                if (hit.path_id == 0) {
                    set_err("provider_step: failed to intern a pick-hit prim path");
                    return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
                }
                if (include_tracked) {
                    hit.world_pos[0] = hit_pos[i * 3 + 0];
                    hit.world_pos[1] = hit_pos[i * 3 + 1];
                    hit.world_pos[2] = hit_pos[i * 3 + 2];
                }
                pick.pick_hits.push_back(hit);
            }
            pick.tracked_count = include_tracked ? static_cast<uint32_t>(pick.pick_hits.size()) : 0;
            pick.handle = {instance->next_output_handle++};
            frame_result.vars.push_back(std::move(pick));
            instance->pending_picks.erase(pick_it);
        }
        pr.frames.push_back(std::move(frame_result));
        sr->product_results.push_back(std::move(pr));
    } else {
        BackendSensorHistoryTransaction sensor_transaction(instance->be);
        sensor_transaction.arm();
        std::vector<const char*> cpaths;
        cpaths.reserve(product_set.size());
        for (const std::string& p : product_set) cpaths.push_back(p.c_str());
        char err[512] = {0};
        if (be_step_products(instance->be, cpaths.data(), cpaths.size(),
                             sr->start_time, sr->end_time, err,
                             sizeof(err)) != 0) {
            set_err(std::string("provider_step: ") + err);
            return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
        }
        if (!collect_product_results(instance, sr.get(), "provider_step"))
            return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};

        const auto h = store_step_result(instance, std::move(sr), next_clock);
        sensor_transaction.commit();
        if (out_step_result_handle) *out_step_result_handle = h;
        return ovrtx_enqueue_result_t{OVRTX_API_SUCCESS, instance->next_op()};
    }

    const auto h = store_step_result(instance, std::move(sr), next_clock);
    if (out_step_result_handle) *out_step_result_handle = h;
    return ovrtx_enqueue_result_t{OVRTX_API_SUCCESS, instance->next_op()};
    });
}

ovrtx_enqueue_result_t provider_step_with_stage(ovrtx_renderer_t* instance,
                                             ovrtx_render_product_set_t render_products,
                                             double delta_time,
                                             ovstage_ordinal_t ordinal,
                                             ovrtx_step_result_handle_t* out_step_result_handle) {
    if (out_step_result_handle) *out_step_result_handle = {};
    // OVR_PROFILE_STEP_SUMMARY=N: mean wall and thread CPU time of attached
    // steps, every N steps, with no per-phase output.
    struct StepSummary {
        uint64_t every{};
        uint64_t count{};
        double wall{}, cpu{};
        std::chrono::steady_clock::time_point start;
        timespec cpuStart{};
        StepSummary() {
            if (const char* value = std::getenv("OVR_PROFILE_STEP_SUMMARY"))
                every = std::strtoull(value, nullptr, 10);
        }
    };
    static thread_local StepSummary summary;
    struct SummaryScope {
        StepSummary& s;
        explicit SummaryScope(StepSummary& summary) : s(summary) {
            if (!s.every) return;
            s.start = std::chrono::steady_clock::now();
#if !defined(_WIN32)
            clock_gettime(CLOCK_THREAD_CPUTIME_ID, &s.cpuStart);
#endif
        }
        ~SummaryScope() {
            if (!s.every) return;
            timespec end{};
#if !defined(_WIN32)
            // Windows reads no per-thread CPU clock here, so its summary reports zero CPU time.
            clock_gettime(CLOCK_THREAD_CPUTIME_ID, &end);
#endif
            s.wall += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - s.start).count();
            s.cpu += double(end.tv_sec - s.cpuStart.tv_sec) * 1e3 + double(end.tv_nsec - s.cpuStart.tv_nsec) * 1e-6;
            if (++s.count == s.every) {
                std::fprintf(stderr, "OVRSTEPSUMMARY steps=%llu wall_ms=%.4f cpu_ms=%.4f\n",
                             static_cast<unsigned long long>(s.count), s.wall / double(s.count),
                             s.cpu / double(s.count));
                s.count = 0;
                s.wall = s.cpu = 0;
            }
        }
    } summaryScope(summary);
    return guard_c_api("provider_step_with_stage",
                       ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE},
                       [&]() -> ovrtx_enqueue_result_t {
    clear_err();
    const ovrtx_enqueue_result_t bad{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    if (!instance || !instance->be || !out_step_result_handle) {
        set_err("provider_step_with_stage: null argument");
        return bad;
    }
    if (!instance->attached) {
        set_err("provider_step_with_stage: renderer is not attached to an ovstage; use provider_step");
        return bad;
    }
    std::vector<std::string> product_set;
    if (!gather_product_set(render_products, "provider_step_with_stage", &product_set))
        return bad;
    ovrtx_ovgl_cadence::CompensatedClock next_clock;
    const ovrtx_ovgl_cadence::ClockError clock_error =
        instance->simulation_clock.advanced(delta_time, &next_clock);
    if (clock_error != ovrtx_ovgl_cadence::ClockError::kNone) {
        if (clock_error ==
            ovrtx_ovgl_cadence::ClockError::kCollapsedDelta) {
            set_err("provider_step_with_stage: positive delta time does not "
                    "advance the portable integer-nanosecond ABI timeline");
        } else if (clock_error ==
                   ovrtx_ovgl_cadence::ClockError::kOutOfRange) {
            set_err("provider_step_with_stage: end time is outside the portable "
                    "integer-nanosecond timeline");
        } else {
            set_err("provider_step_with_stage: delta time must be finite and "
                    "non-negative");
        }
        return bad;
    }

    // Reject ordinals the attached stage has not committed yet.
    int64_t floor_ord = 0;
    if (be_external_write_floor(instance->be, &floor_ord) != 0) {
        set_err(std::string("provider_step_with_stage: ") + be_last_error());
        return bad;
    }
    if (!be_ordinal_committed(ordinal, floor_ord)) {
        set_err("provider_step_with_stage: ordinal " + std::to_string(ordinal) +
                " exceeds the attached stage's write floor " + std::to_string(floor_ord));
        return bad;
    }
    // The backend's successful-step cadence commit discards history for
    // products omitted from this set.

    std::vector<const char*> cpaths;
    cpaths.reserve(product_set.size());
    for (const std::string& p : product_set) cpaths.push_back(p.c_str());
    const double step_start = instance->simulation_clock.value();
    const double step_end = next_clock.value();
    BackendSensorHistoryTransaction sensor_transaction(instance->be);
    sensor_transaction.arm();
    char err[512] = {0};
    if (be_step_attached(instance->be, ordinal, cpaths.data(), cpaths.size(),
                         step_start, step_end, err, sizeof(err)) != 0) {
        set_err(std::string("provider_step_with_stage: ") + err);
        return bad;
    }

    auto sr = std::make_unique<StepResult>();
    sr->start_time = step_start;
    sr->end_time = step_end;
    if (!collect_product_results(instance, sr.get(), "provider_step_with_stage"))
        return bad;

    const auto h = store_step_result(instance, std::move(sr), next_clock);
    sensor_transaction.commit();
    *out_step_result_handle = h;
    return ovrtx_enqueue_result_t{OVRTX_API_SUCCESS, instance->next_op()};
    });
}

ovrtx_result_t provider_fetch_results(ovrtx_renderer_t* instance,
                                   ovrtx_step_result_handle_t result_handle,
                                   ovrtx_timeout_t /*timeout*/,
                                   ovrtx_render_product_set_outputs_t* out) {
    clear_err();
    if (out) std::memset(out, 0, sizeof(*out));
    if (!instance || !out) { set_err("provider_fetch_results: null argument"); return {OVRTX_API_ERROR}; }
    auto it = instance->steps.find(result_handle);
    if (it == instance->steps.end()) { set_err("provider_fetch_results: invalid step handle"); return {OVRTX_API_ERROR}; }
    StepResult* sr = it->second.get();

    out->status = OVRTX_EVENT_COMPLETED;
    out->error_message = ovx_string_t{nullptr, 0};
    out->simulation_start_time = sr->start_time;
    out->simulation_end_time = sr->end_time;
    out->outputs = sr->products.empty() ? nullptr : sr->products.data();
    out->output_count = sr->products.size();
    out->start_time = sr->start_time;
    out->end_time = sr->end_time;
    return {OVRTX_API_SUCCESS};
}

extern "C++" {
namespace {

// CPU DLTensor helper for mapped slots. `shape` must outlive the tensor.
void fill_slot_tensor(MappedSlot& s, void* data, DLDataType dtype) {
    s.dl.data = data;
    s.dl.device.device_type = kDLCPU;
    s.dl.device.device_id = 0;
    s.dl.ndim = static_cast<int32_t>(s.shape.size());
    s.dl.dtype = dtype;
    s.dl.shape = s.shape.empty() ? nullptr : s.shape.data();
    s.dl.strides = nullptr;
    s.dl.byte_offset = 0;
}

MappedSlot make_u32_param(const char* name, const char* doc, uint32_t value) {
    MappedSlot s;
    s.name = name;
    s.doc = doc;
    s.owned.resize(sizeof(uint32_t));
    std::memcpy(s.owned.data(), &value, sizeof(uint32_t));
    // PICK_HIT validity/header params are scalar uint32, not length-one arrays.
    s.shape.clear();
    DLDataType u32{};
    u32.code = kDLUInt;
    u32.bits = 32;
    u32.lanes = 1;
    fill_slot_tensor(s, s.owned.data(), u32);
    return s;
}

// A pick-hit column of `count` rows backed by slot-owned bytes. When count is
// zero this degenerates to the empty named tensor of the no-hit shape.
MappedSlot make_owned_tensor(const char* name, const char* doc,
                             uint8_t code, uint8_t bits, uint16_t lanes,
                             size_t count, const void* payload) {
    MappedSlot s;
    s.name = name;
    s.doc = doc;
    s.shape = {static_cast<int64_t>(count)};
    DLDataType dt{};
    dt.code = code;
    dt.bits = bits;
    dt.lanes = lanes;
    const size_t elem = (static_cast<size_t>(bits) * lanes + 7) / 8;
    s.owned.assign(count * elem, 0);
    if (payload && count) std::memcpy(s.owned.data(), payload, count * elem);
    fill_slot_tensor(s, s.owned.empty() ? nullptr : s.owned.data(), dt);
    return s;
}

// A scalar-lane matrix matching the public PICK_HIT [N, width] contract.
// DLPack's dtype.lanes describes a packed scalar type; it is not a substitute
// for the second tensor dimension exposed by OVRTX.
MappedSlot make_owned_matrix_tensor(const char* name, const char* doc,
                                    uint8_t code, uint8_t bits, size_t width,
                                    size_t count, const void* payload) {
    MappedSlot s;
    s.name = name;
    s.doc = doc;
    s.shape = {static_cast<int64_t>(count), static_cast<int64_t>(width)};
    DLDataType dt{};
    dt.code = code;
    dt.bits = bits;
    dt.lanes = 1;
    const size_t elem = (static_cast<size_t>(bits) + 7) / 8;
    s.owned.assign(count * width * elem, 0);
    if (payload && count) std::memcpy(s.owned.data(), payload, count * width * elem);
    fill_slot_tensor(s, s.owned.empty() ? nullptr : s.owned.data(), dt);
    return s;
}

}  // namespace
}  // extern "C++"

ovrtx_result_t provider_map_output(ovrtx_renderer_t* instance,
                                           ovrtx_render_var_output_handle_t output_handle,
                                           const ovrtx_map_output_description_t* desc,
                                           ovrtx_timeout_t /*timeout*/,
                                           ovrtx_render_var_output_t* out) {
    if (out) std::memset(out, 0, sizeof(*out));
    return guard_c_api("provider_map_output", ovrtx_result_t{OVRTX_API_ERROR}, [&]() -> ovrtx_result_t {
    clear_err();
    if (!instance || !instance->be || !desc || !out) {
        set_err("provider_map_output: null argument");
        return {OVRTX_API_ERROR};
    }
    if (desc->sync_stream != 0) {
        set_err("provider_map_output: CUDA stream synchronization is not supported for CPU output");
        return {OVRTX_API_ERROR};
    }
    if (desc->device_type != OVRTX_MAP_DEVICE_TYPE_DEFAULT &&
        desc->device_type != OVRTX_MAP_DEVICE_TYPE_CPU) {
        if (desc->device_type == OVRTX_MAP_DEVICE_TYPE_CUDA ||
            desc->device_type == OVRTX_MAP_DEVICE_TYPE_CUDA_ARRAY) {
            set_err("provider_map_output: CUDA output mapping is not supported by the ovgl backend");
        } else {
            set_err("provider_map_output: invalid map device type");
        }
        return {OVRTX_API_ERROR};
    }
    auto output_it = instance->output_to_step.find(output_handle);
    if (output_it == instance->output_to_step.end()) {
        set_err("provider_map_output: invalid output handle");
        return {OVRTX_API_ERROR};
    }
    auto step_it = instance->steps.find(std::get<0>(output_it->second));
    const size_t product_index = std::get<1>(output_it->second);
    const size_t frame_index = std::get<2>(output_it->second);
    const size_t var_index = std::get<3>(output_it->second);
    if (step_it == instance->steps.end() ||
        product_index >= step_it->second->product_results.size() ||
        frame_index >= step_it->second->product_results[product_index].frames.size() ||
        var_index >= step_it->second->product_results[product_index]
                         .frames[frame_index].vars.size()) {
        set_err("provider_map_output: output storage is unavailable");
        return {OVRTX_API_ERROR};
    }
    const StepVar& var = step_it->second->product_results[product_index]
                             .frames[frame_index].vars[var_index];

    auto mapped = std::make_unique<MappedOutput>();
    mapped->var_name = var.render_var_path;
    if (var.is_pick) {
        // The documented PICK_HIT shape (magic 0x56505448 v1) carrying the
        // GPU-visible hits. Row-zero tracked metadata includes geometry identity
        // and meter-space position; normals remain explicitly unavailable.
        // Prim path IDs resolve through ovrtx_get_path_dictionary.
        const size_t n = var.pick_hits.size();
        mapped->type = "pick";
        mapped->doc = "NDC pick results (GPU visibility query over the rasterizer scene cache)";
        mapped->params.push_back(make_u32_param("magic", "OVRTX_PICK_HIT_MAGIC handshake", OVRTX_PICK_HIT_MAGIC));
        mapped->params.push_back(make_u32_param("version", "OVRTX_PICK_HIT_VERSION schema version", OVRTX_PICK_HIT_VERSION));
        mapped->params.push_back(make_u32_param("hitCount", "number of valid pick records",
                                                static_cast<uint32_t>(n)));
        // The public validity contract describes row zero only. Keep unavailable
        // or nonfinite tracked data explicitly invalid, including a no-hit result.
        const bool tracked = var.tracked_count != 0 && n != 0 && var.pick_hits[0].geometry_id != 0 &&
            std::isfinite(var.pick_hits[0].world_pos[0]) &&
            std::isfinite(var.pick_hits[0].world_pos[1]) &&
            std::isfinite(var.pick_hits[0].world_pos[2]);
        mapped->params.push_back(make_u32_param(
            "trackedCount", "row-zero tracked position is available", tracked ? 1u : 0u));
        mapped->params.push_back(make_u32_param(
            "normalCount", "surface normal is unavailable from the visibility query", 0u));
        std::vector<uint64_t> path_ids(n, 0), geometry_ids(n, 0);
        std::vector<uint32_t> object_types(n, 0);
        if (tracked) {
            geometry_ids[0] = var.pick_hits[0].geometry_id;
            object_types[0] = 1; // ViewTrackedObjectType::eGeometry
        }
        std::vector<double> positions(n * 3, 0.0);
        for (size_t i = 0; i < n; ++i) {
            path_ids[i] = var.pick_hits[i].path_id;
            positions[i * 3 + 0] = var.pick_hits[i].world_pos[0];
            positions[i * 3 + 1] = var.pick_hits[i].world_pos[1];
            positions[i * 3 + 2] = var.pick_hits[i].world_pos[2];
        }
        mapped->tensors.push_back(make_owned_tensor(
            "primPath", "ovx_primpath_t ids of hit prims", kDLUInt, 64, 1, n,
            path_ids.data()));
        mapped->tensors.push_back(make_owned_tensor(
            "objectType", "tracked geometry classification (row zero)",
            kDLUInt, 32, 1, n, object_types.data()));
        mapped->tensors.push_back(make_owned_tensor(
            "geometryInstanceId", "opaque renderer geometry identity (row zero)",
            kDLUInt, 64, 1, n, geometry_ids.data()));
        mapped->tensors.push_back(make_owned_matrix_tensor(
            "worldPositionM", "hit position in meters", kDLFloat, 64, 3, n,
            positions.data()));
        mapped->tensors.push_back(make_owned_matrix_tensor(
            "worldNormal", "hit surface normal (not reported by the CPU pick; zero)",
            kDLFloat, 32, 3, n, nullptr));
    } else {
        if (!var.frame) {
            set_err("provider_map_output: output storage is unavailable");
            return {OVRTX_API_ERROR};
        }
        // The official 0.4 engine maps every image var with an EMPTY type/doc
        // (official-depth probe, 2026-07-20). Only the legacy LdrColor spelling
        // keeps its long-standing "color" divergence; stock LdrColorSD and
        // depth retain the measured empty type.
        mapped->type = var.source_name == "LdrColor" ? "color" : "";
        mapped->doc = "";
        MappedSlot s;
        s.name = var.source_name;
        s.doc = "";
        s.frame = var.frame;
        s.shape.assign(var.frame->shape.begin(), var.frame->shape.end());
        fill_slot_tensor(s, const_cast<uint8_t*>(var.frame->data()),
                         var.frame->dtype);
        mapped->tensors.push_back(std::move(s));
    }
    mapped->finalize();

    const ovrtx_render_var_output_map_handle_t mh{instance->next_map_handle++};
    MappedOutput* mp = mapped.get();
    instance->mapped_outputs[mh] = std::move(mapped);

    out->status = OVRTX_EVENT_COMPLETED;
    out->error_message = ovx_string_t{nullptr, 0};
    out->map_handle = mh;
    out->cuda_sync = ovrtx_cuda_sync_t{0, 0};
    out->name = ovx_of(mp->var_name);
    out->type = ovx_of(mp->type);
    out->doc = ovx_of(mp->doc);
    out->version = 1;
    out->num_tensors = mp->tensor_slots.size();
    out->tensors = mp->tensor_slots.empty() ? nullptr : mp->tensor_slots.data();
    out->num_params = mp->param_slots.size();
    out->params = mp->param_slots.empty() ? nullptr : mp->param_slots.data();
    return ovrtx_result_t{OVRTX_API_SUCCESS};
    });
}

ovrtx_result_t provider_unmap_output(ovrtx_renderer_t* instance,
                                             ovrtx_render_var_output_map_handle_t map_handle,
                                             ovrtx_cuda_sync_t sync) {
    clear_err();
    if (!instance) { set_err("provider_unmap_output: null renderer"); return {OVRTX_API_ERROR}; }
    if (sync.stream != 0 || sync.wait_event != 0) {
        set_err("provider_unmap_output: CUDA synchronization is not supported for CPU output");
        return {OVRTX_API_ERROR};
    }
    auto it = instance->mapped_outputs.find(map_handle);
    if (it == instance->mapped_outputs.end()) {
        set_err("provider_unmap_output: invalid map handle");
        return {OVRTX_API_ERROR};
    }
    instance->mapped_outputs.erase(it);
    return {OVRTX_API_SUCCESS};
}

ovrtx_result_t ovrtx_destroy_results(ovrtx_renderer_t* instance,
                                     ovrtx_step_result_handle_t result_handle) {
    clear_err();
    if (!instance) { set_err("ovrtx_destroy_results: null renderer"); return {OVRTX_API_ERROR}; }
    auto it = instance->steps.find(result_handle);
    if (it == instance->steps.end()) {
        set_err("ovrtx_destroy_results: invalid step result handle");
        return {OVRTX_API_ERROR};
    }
    for (const ProductResult& product : it->second->product_results)
        for (const FrameResult& frame : product.frames)
            for (const StepVar& var : frame.vars)
                instance->output_to_step.erase(var.handle);
    instance->steps.erase(it);
    return {OVRTX_API_SUCCESS};
}

// ── Stream wait / errors ─────────────────────────────────────────────────────

ovrtx_result_t ovrtx_wait_op(ovrtx_renderer_t* instance, ovrtx_op_id_t op_id,
                             ovrtx_timeout_t /*time_out*/, ovrtx_op_wait_result_t* out) {
    if (out) std::memset(out, 0, sizeof(*out));
    return guard_c_api("ovrtx_wait_op", ovrtx_result_t{OVRTX_API_ERROR}, [&]() -> ovrtx_result_t {
    clear_err();
    if (!instance || !out || op_id == OVRTX_INVALID_OP_ID || op_id.raw_id >= instance->op_counter) {
        set_err("ovrtx_wait_op: invalid renderer, output, or operation id");
        return ovrtx_result_t{OVRTX_API_ERROR};
    }
    // Extra E1: report "any errors observed since the last wait call" (header
    // contract). Operations run synchronously here, so every recorded failure
    // is already final; drain them into this thread's transient storage,
    // which ovrtx_get_last_op_error reads until the next wait on this thread.
    g_last_wait_error_ids.clear();
    g_last_wait_errors.clear();
    for (auto& failed : instance->pending_op_errors) {
        g_last_wait_error_ids.push_back(failed.first);
        g_last_wait_errors.emplace(failed.first, std::move(failed.second));
    }
    instance->pending_op_errors.clear();
    out->error_op_ids =
        g_last_wait_error_ids.empty() ? nullptr : g_last_wait_error_ids.data();
    out->num_error_ops = g_last_wait_error_ids.size();
    out->lowest_pending_op_id = OVRTX_INVALID_OP_ID;  // sync backend: everything already complete
    return ovrtx_result_t{OVRTX_API_SUCCESS};
    });
}

ovx_string_t ovrtx_get_last_error() {
    ovx_string_t s;
    s.ptr = g_err.c_str();
    s.length = g_err.size();
    return s;
}

ovx_string_t ovrtx_get_last_op_error(ovrtx_op_id_t op_id) {
    // Extra E1: reports failures ONLY as observed by the last ovrtx_wait_op
    // on this thread (header contract) — never the unrelated last API-call
    // error. The string stays valid until the next wait on this thread.
    const auto it = g_last_wait_errors.find(op_id);
    if (it == g_last_wait_errors.end()) return ovx_string_t{nullptr, 0};
    ovx_string_t s;
    s.ptr = it->second.c_str();
    s.length = it->second.size();
    return s;
}


} // extern C

namespace {
thread_local bool deferredFrameAllowed = false;
struct DeferredFrameScope {
  bool previous = deferredFrameAllowed;
  explicit DeferredFrameScope(const ovrtx_renderer_t* instance) {
    const char* setting = std::getenv("OVR_DEFER_GPU_COMPLETION");
    // Sync mode defers too: products of one step are recorded back to back
    // and the step waits once for all of them (finishSyncStep). Waiting per
    // product serialized CPU recording with each product's GPU work.
    deferredFrameAllowed = instance && (!setting || !std::strcmp(setting, "1"));
  }
  ~DeferredFrameScope() { deferredFrameAllowed = previous; }
};
bool waitRenderedFrame(const std::shared_ptr<const RenderedFrame>& frame, uint64_t timeoutNs) {
  if (!frame || !frame->backend_owner) return true;
  using Snapshot = ovrtx_ovgl_detail::FrameStorage::Snapshot;
  const auto& output = **static_cast<const Snapshot*>(frame->backend_owner);
  return !output.gpu || output.gpu.wait(timeoutNs);
}
bool waitStepOutputs(const StepResult& result, uint64_t timeoutNs) {
  using Clock = std::chrono::steady_clock;
  const auto started = Clock::now();
  for (const auto& product : result.product_results) {
    for (const auto& frame : product.frames) {
      for (const auto& var : frame.vars) {
        uint64_t remaining = timeoutNs;
        if (timeoutNs != UINT64_MAX) {
          const auto elapsed = std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now()-started).count();
          remaining = uint64_t(elapsed) >= timeoutNs ? 0 : timeoutNs - uint64_t(elapsed);
        }
        if (!waitRenderedFrame(var.frame, remaining)) return false;
      }
    }
  }
  return true;
}
} // namespace

bool ovr_allow_deferred_frame() noexcept { return deferredFrameAllowed; }

namespace {
// A sync-mode step returns only after its outputs completed on the GPU.
ovrtx_enqueue_result_t finishSyncStep(ovrtx_renderer_t* instance,
    ovrtx_enqueue_result_t result, const ovrtx_step_result_handle_t* handle) {
  if (!instance || !instance->sync_mode || result.status != OVRTX_API_SUCCESS || !handle)
    return result;
  return guard_c_api("ovrtx_step", ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE}, [&] {
    const auto found = instance->steps.find(*handle);
    if (found != instance->steps.end())
      waitStepOutputs(*found->second, UINT64_MAX);
    return result;
  });
}
} // namespace

extern "C" ovrtx_enqueue_result_t ovrtx_step(ovrtx_renderer_t* instance,
    ovrtx_render_product_set_t products, double deltaTime, ovrtx_step_result_handle_t* result) {
  DeferredFrameScope scope(instance);
  return finishSyncStep(instance, provider_step(instance, products, deltaTime, result), result);
}
extern "C" ovrtx_enqueue_result_t ovrtx_step_with_stage(ovrtx_renderer_t* instance,
    ovrtx_render_product_set_t products, double deltaTime, ovstage_ordinal_t ordinal,
    ovrtx_step_result_handle_t* result) {
  DeferredFrameScope scope(instance);
  return finishSyncStep(instance,
      provider_step_with_stage(instance, products, deltaTime, ordinal, result), result);
}
extern "C" ovrtx_result_t ovrtx_fetch_results(ovrtx_renderer_t* instance,
    ovrtx_step_result_handle_t handle, ovrtx_timeout_t timeout,
    ovrtx_render_product_set_outputs_t* out) {
  if (out) std::memset(out, 0, sizeof(*out));
  return guard_c_api("ovrtx_fetch_results", ovrtx_result_t{OVRTX_API_ERROR}, [&]() {
    clear_err();
    if (instance && out) {
      const auto found = instance->steps.find(handle);
      if (found != instance->steps.end() && !waitStepOutputs(*found->second, timeout.time_out_ns))
        return ovrtx_result_t{OVRTX_API_TIMEOUT};
    }
    return provider_fetch_results(instance, handle, timeout, out);
  });
}

namespace {
const ovrtx_ovgl_detail::FrameBuffer &storage(const MappedSlot &slot) {
  if (!slot.frame || !slot.frame->backend_owner)
    throw std::runtime_error("CUDA mapping requires an image output");
  using Snapshot = ovrtx_ovgl_detail::FrameStorage::Snapshot;
  return **static_cast<const Snapshot *>(slot.frame->backend_owner);
}
} // namespace
extern "C" ovrtx_result_t ovrtx_map_render_var_output(
    ovrtx_renderer_t *instance, ovrtx_render_var_output_handle_t handle,
    const ovrtx_map_output_description_t *desc, ovrtx_timeout_t timeout,
    ovrtx_render_var_output_t *out) {
  if (out)
    std::memset(out, 0, sizeof(*out));
  return guard_c_api(
      "ovrtx_map_render_var_output", ovrtx_result_t{OVRTX_API_ERROR}, [&]() {
        if (!desc || !out || !instance)
          throw std::invalid_argument("Null output mapping argument");
        const bool cuda = desc->device_type == OVRTX_MAP_DEVICE_TYPE_CUDA;
        if (cuda && !ovrtx_ovgl_detail::cudaMappingEnabled) {
          // The inherited C ABI exception guard intentionally hides exception
          // text. Report an unsupported adapter directly, before creating a map.
          set_err(ovrtx_ovgl_detail::cudaMappingDisabledMessage);
          return ovrtx_result_t{OVRTX_API_ERROR};
        }
        if (!cuda && desc->device_type != OVRTX_MAP_DEVICE_TYPE_DEFAULT &&
            desc->device_type != OVRTX_MAP_DEVICE_TYPE_CPU)
          throw std::invalid_argument("Unsupported output mapping device type");
        if (!cuda && desc->sync_stream)
          throw std::invalid_argument(
              "CPU output mapping does not accept a CUDA stream");
        // Check production before creating a mapping or exposing its pointers.
        const auto output = instance->output_to_step.find(handle);
        if (output != instance->output_to_step.end()) {
          const auto step = instance->steps.find(std::get<0>(output->second));
          if (step != instance->steps.end()) {
            const auto productIndex = std::get<1>(output->second);
            const auto frameIndex = std::get<2>(output->second);
            const auto varIndex = std::get<3>(output->second);
            if (productIndex < step->second->product_results.size()) {
              const auto& product = step->second->product_results[productIndex];
              if (frameIndex < product.frames.size() && varIndex < product.frames[frameIndex].vars.size() &&
                  !waitRenderedFrame(product.frames[frameIndex].vars[varIndex].frame, timeout.time_out_ns))
                return ovrtx_result_t{OVRTX_API_TIMEOUT};
            }
          }
        }
        const ovrtx_map_output_description_t cpu{OVRTX_MAP_DEVICE_TYPE_CPU, 0};
        auto result =
            provider_map_output(instance, handle, &cpu, timeout, out);
        if (result.status != OVRTX_API_SUCCESS)
          return result;
        const auto mapHandle = out->map_handle;
        try {
          auto &mapping = *instance->mapped_outputs.at(mapHandle);
          for (auto &slot : mapping.tensors) {
            if (!slot.frame) {
              if (cuda)
                throw std::runtime_error(
                    "CUDA mapping requires an image output");
              continue;
            }
            const auto &frame = storage(slot);
            if (cuda) {
              const auto mapped = ovrtx_ovgl_detail::mapCuda(frame);
              slot.dl.data = reinterpret_cast<void *>(mapped.pointer);
              slot.dl.device = {kDLCUDA, mapped.device};
            } else {
              frame.ensureHost();
            }
          }
          // Backend completion and any host upload are synchronous. Data is
          // ready on return, including for consumers on desc->sync_stream.
          out->cuda_sync = {0, 0};
          return result;
        } catch (...) {
          provider_unmap_output(instance, mapHandle, {});
          std::memset(out, 0, sizeof(*out));
          throw;
        }
      });
}
extern "C" ovrtx_result_t
ovrtx_unmap_render_var_output(ovrtx_renderer_t *instance,
                              ovrtx_render_var_output_map_handle_t handle,
                              ovrtx_cuda_sync_t sync) {
  return guard_c_api(
      "ovrtx_unmap_render_var_output", ovrtx_result_t{OVRTX_API_ERROR}, [&]() {
        if (!instance)
          throw std::invalid_argument("Null renderer");
        auto found = instance->mapped_outputs.find(handle);
        if (found == instance->mapped_outputs.end())
          throw std::invalid_argument("Invalid output map handle");
        bool cuda = false;
        for (const auto &slot : found->second->tensors) {
          if (slot.dl.device.device_type != kDLCUDA)
            continue;
          cuda = true;
          ovrtx_ovgl_detail::synchronizeCuda(storage(slot), sync.stream,
                                            sync.wait_event);
        }
        return provider_unmap_output(instance, handle,
                                          cuda ? ovrtx_cuda_sync_t{} : sync);
      });
}

