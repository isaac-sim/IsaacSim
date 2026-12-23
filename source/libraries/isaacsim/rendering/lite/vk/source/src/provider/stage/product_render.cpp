// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "products.h"
#include "frame_layout.h"

namespace ovr::provider::stage {

namespace {
// Depth-only products capture depth and skip the color write.
bool is_depth_only(const DerivedProduct& product) {
    bool depth = false, color = false;
    for (const DerivedRenderVar& var : product.vars) {
        depth = depth || var.source_name == kDepthVarName;
        color = color || ovrtx_ovgl_detail::is_color_render_var(var.source_name);
    }
    return depth && !color;
}
} // namespace

bool render_derived_product(be_ctx* be,
                            const DerivedProduct& product,
                            ovstage_ordinal_t render_ordinal,
                            const ovrtx_ovgl_camera_history::Matrix4&
                                camera_world_xform,
                            double frame_start_time, double frame_end_time,
                            bool publish_output,
                            std::string* err){

    // Success rows only; outer whole-step diagnostics retain failure behavior.
    // CPU wall intervals include existing waits, never GPU execution durations.

    const double* cam = camera_world_xform.data();
    const double eye[3] = {cam[12], cam[13], cam[14]};
    const double fwd[3] = {-cam[8], -cam[9], -cam[10]};
    const double up[3] = {cam[4], cam[5], cam[6]};
    const double target[3] = {eye[0] + fwd[0], eye[1] + fwd[1], eye[2] + fwd[2]};
    const float focal = product.focal;
    const float h_aperture = product.h_aperture;
    if (product.projection_kind != 0 && product.projection_kind != 1) {
        *err = "camera prim has unsupported projection";
        return false;
    }
    const bool orthographic = product.projection_kind == 1;
    if (!std::isfinite(h_aperture) || !(h_aperture > 0.0f) ||
        (!orthographic && (!std::isfinite(focal) || !(focal > 0.0f)))) {
        *err = "camera prim has invalid focal length or aperture";
        return false;
    }
    if (product.width <= 0 || product.height <= 0) {
        *err = "render product has invalid resolution";
        return false;
    }
    // Aperture-axis precedence, as official ovrtx 0.4 and GfCamera do it:
    // horizontalAperture fixes the horizontal field of view and the VERTICAL
    // aperture is conformed to the render product's aspect (UsdRender's
    // "adjustApertureHeight", CameraUtilMatchHorizontally). The camera's own
    // verticalAperture is never consumed.
    //
    // This used to prefer an authored verticalAperture and conform only as a
    // fallback — which inverted the model, because the fallback was dead
    // code: population resolves the UsdGeomCamera SCHEMA DEFAULT
    // verticalAperture = 15.2908 for every typed camera, so every real scene
    // took the "authored" branch and horizontalAperture was never read at
    // all. On the repo's own robot-ovui/assets/robot_ground_scene.usda
    // (focalLength 42, horizontalAperture 36, no verticalAperture, square
    // 640x640 product) that rendered a 20.634-degree vertical fov against
    // official's 46.397: 100.00% of pixels differing, MAE 157.1 in the file
    // lane and 160.6 in the attach lane, silhouette IoU 0.547.
    //
    // Conforming unconditionally — rather than only when verticalAperture is
    // unauthored — is both what official does and the only honest option
    // here, since pulled_scalar_f32 reports success for a schema default just
    // as it does for an authored value and so cannot tell the two apart.
    // Measured on the official wheel, attach lane, same scene: overlaying
    // verticalAperture = 36, 72 or 100 yields three byte-identical PNGs, as
    // does overlaying the product's pixelAspectRatio = 2 or
    // aspectRatioConformPolicy = "adjustApertureWidth" (geometry top edge
    // y=252 and silhouette IoU >= 0.998 in all five; the <= 0.093 MAE
    // residual is official's own frame-to-frame sampling noise). Under USD's
    // schema-default "expandAperture" policy a verticalAperture of 100 would
    // have widened the horizontal aperture to match and opened the frame to a
    // 100-degree vertical fov, so official implements none of that policy
    // machinery — it conforms the height and ignores the rest.
    const double vert_ap = static_cast<double>(h_aperture) *
                           (static_cast<double>(product.height) / product.width);
    // USD aperture is in tenths of a stage unit (GfCamera::APERTURE_UNIT).
    // OVGL consumes a full visible height in stage units, not metres. Keep
    // the same horizontal-aperture conformity as the perspective path.
    ovgl_projection_t projection{};
    projection.type = orthographic ? OVGL_PROJECTION_ORTHOGRAPHIC
                                   : OVGL_PROJECTION_PERSPECTIVE;
    projection.vertical_scale = orthographic ? 0.1 * vert_ap : 0.0;
    // Authored clipping range and lens shift (UsdGeomCamera). The vertical
    // offset is relative to the conformed vertical aperture.
    projection.clipping_near = product.clipping_range[0];
    projection.clipping_far = product.clipping_range[1];
    projection.offset_x = 2.0 * product.aperture_offset[0] / h_aperture;
    projection.offset_y = 2.0 * product.aperture_offset[1] / vert_ap;
    if (!std::isfinite(projection.offset_x) || !std::isfinite(projection.offset_y))
        projection.offset_x = projection.offset_y = 0.0;
    // Zero clipping values retain this bridge's existing automatic fitting.
    // FOV is ignored by orthographic rendering, but the camera API requires
    // a valid value. A fixed value also keeps focalLength irrelevant here.
    const double fov_y = orthographic ? 1.5707963267948966
        : 2.0 * std::atan(vert_ap / (2.0 * static_cast<double>(focal)));
    if (be_set_camera(be, eye, target, up, fov_y, product.width, product.height) != 0) {
        *err = std::string("attached camera: ") + g_be_err;
        return false;
    }
    if(ovr::lighting::setExposure(be->renderer,product.camera_exposure).status!=0) {
        *err="Invalid camera exposure scale";return false;
    }

    // Projection persists on the shared renderer. Set it for EVERY product,
    // including perspective, so one orthographic product cannot affect the
    // next product or a later camera projection edit.
    if (ovgl_set_projection(be->renderer, &projection).status != 0) {
        const ovx_string_t e = ovgl_get_last_error();
        *err = std::string("attached ovgl_set_projection: ") +
               std::string(e.ptr ? e.ptr : "", e.ptr ? e.length : 0);
        return false;
    }

    be->last_projection = projection;
    // Apply the authored data window to native output.
    int x_lo = 0, y_lo = 0;
    int x_hi = product.width, y_hi = product.height;
    if (product.has_data_window) {
        x_lo = static_cast<int>(std::lround(product.data_window[0] * product.width));
        y_lo = static_cast<int>(std::lround(product.data_window[1] * product.height));
        x_hi = static_cast<int>(std::lround(product.data_window[2] * product.width));
        y_hi = static_cast<int>(std::lround(product.data_window[3] * product.height));
        x_lo = std::max(0, std::min(x_lo, product.width - 1));
        y_lo = std::max(0, std::min(y_lo, product.height - 1));
        x_hi = std::max(x_lo + 1, std::min(x_hi, product.width));
        y_hi = std::max(y_lo + 1, std::min(y_hi, product.height));
    }
    // Ordered vars select the work for every step mode. Mixed products capture
    // color and depth in one frame; depth-only products skip color and lighting.
    // LdrColor-only products do not allocate or copy depth.
    const bool want_depth = std::any_of(
        product.vars.begin(), product.vars.end(), [](const DerivedRenderVar& var) {
            return var.source_name == kDepthVarName;
        });
    const bool depth_only = is_depth_only(product);
    if (ovgl_set_depth_capture(be->renderer, want_depth ? 1 : 0).status != 0) {
        ovx_string_t e = ovgl_get_last_error();
        *err = std::string("ovgl_set_depth_capture: ") +
               std::string(e.ptr ? e.ptr : "", e.ptr ? e.length : 0);
        return false;
    }

    size_t frame_bytes = 0;
    if (!checked_image_byte_size(product.width, product.height, 4,
                                 &frame_bytes)) {
        *err = "render product resolution exceeds the 128 MiB host-frame limit";
        return false;
    }
    be->have_frame = false;
    auto *rendered_frame =
        depth_only ? nullptr : be->frame.beginWrite(frame_bytes);
    if (!depth_only && !rendered_frame) {
      *err = "allocating the render-product host frame failed";
      return false;
    }

    if (!publish_selection(be)) { *err = g_be_err; return false; }
    ovgl_result_t rr =
        depth_only
            ? ovr_render_depth_frame(be->renderer, render_ordinal,
                                     product.width, product.height, product.path.c_str())
            : ovr_render_frame(be->renderer, render_ordinal, rendered_frame,
                               product.width, product.height, product.path.c_str());

    if (rr.status != 0) {
        ovx_string_t e = ovgl_get_last_error();
        *err = std::string("attached ovgl_render_frame: ") +
               std::string(e.ptr ? e.ptr : "", e.ptr ? e.length : 0);
        return false;
    }
    be->have_frame = !depth_only;
    // Depth-only products never publish or composite an unrendered color
    // buffer.
    if (rendered_frame)
      force_opaque_alpha(*rendered_frame);

    // Completion-only continuous sensors still execute every accepted slice
    // so renderer/camera state advances on the official callback stream. OVGL
    // has no RTX temporal radiance/depth accumulator, however, and an
    // unpublished slice must not leak through result rows, consume a pending
    // pick, or composite an output-only selection overlay.
    if (!publish_output) {

        return true;
    }

    // Fail closed: a requested depth var either arrives from this exact
    // frame at this exact resolution or the whole step fails — never a
    // fabricated or stale buffer.
    const float* depth_su = nullptr;
    int depth_w = 0, depth_h = 0;
    if (want_depth) {
        ovgl_result_t dv = ovgl_get_depth_view(be->renderer, &depth_su,
                                               &depth_w, &depth_h);
        if (dv.status != 0 || !depth_su || depth_w != product.width ||
            depth_h != product.height) {
            ovx_string_t e = ovgl_get_last_error();
            *err = std::string("depth var readback: ") +
                   std::string(e.ptr ? e.ptr : "", e.ptr ? e.length : 0);
            return false;
        }
    }

    be_ctx::AttachedProduct out;
    out.path = product.path;
    out.frame_start_time = frame_start_time;
    out.frame_end_time = frame_end_time;
    out.converged = !ovr_materials_pending(be->renderer);
    // Consume a pending pick while this product's camera is current.
    // Selection outlines are already part of the GPU-produced color.

    auto pending = be->pending_pick_rects.find(product.path);
    if (pending != be->pending_pick_rects.end()) {
        out.has_pick = true;
        if (!sample_pick_rect(be, pending->second.l, pending->second.t,
                              pending->second.r, pending->second.b, &out.pick_hits, err))
            return false;
        for (auto& hit : out.pick_hits)
            for (double& component : hit.pos) component *= product.meters_per_unit;
        be->pending_pick_rects.erase(pending);
    }


    // Optional dataWindowNDC crop: publish only the window's pixel rows/cols.
    // The image-var filter: LdrColor/LdrColorSD and
    // DistanceToImagePlaneSD are expressible; every other requested var stays
    // ABSENT (fail-closed on the absent side — the contract tests pin both
    // directions). Keep the requested color spelling as the output identity.
    const double mpu = want_depth ? product.meters_per_unit : 0.0;
    for (const DerivedRenderVar& render_var : product.vars) {
        const std::string& name = render_var.source_name;
        const bool is_color = ovrtx_ovgl_detail::is_color_render_var(name);
        const bool is_depth = (name == kDepthVarName);
        if (!is_color && !is_depth) continue;
        be_ctx::AttachedVar var;
        var.render_var_path = render_var.path;
        var.source_name = render_var.source_name;
        var.source_type = render_var.source_type;
        var.w = x_hi - x_lo;
        var.h = y_hi - y_lo;
        size_t var_bytes = 0;
        if (!checked_image_byte_size(var.w, var.h, 4, &var_bytes)) {
            *err = "render product output dimensions overflow host storage";
            return false;
        }
        if (is_color) {
            var.format = BE_VAR_FMT_RGBA8;
            if (x_lo == 0 && y_lo == 0 && x_hi == product.width && y_hi == product.height) {
                // Publish the readback allocation itself.  A later render
                // reuses it only after every result/map releases this snapshot.
                var.data = be->frame.snapshot();
            } else {
                auto cropped = be->frame.allocateOutput(var_bytes);
                if (!cropped) {
                    *err = "allocating the cropped color output failed";
                    return false;
                }
                be->frame.ensureHost();
                for (int y = 0; y < var.h; ++y) {
                    const uint8_t* src = be->frame.data() +
                        (static_cast<size_t>(y + y_lo) * product.width + x_lo) * 4;
                    std::memcpy(cropped->data() + static_cast<size_t>(y) * var.w * 4,
                                src, static_cast<size_t>(var.w) * 4);
                }
                var.data = std::move(cropped);
            }
        } else {
            // Depth: ovgl's stage-unit image-plane distances scaled to the
            // official meter payload (+inf no-hit passes through the scale
            // untouched). The dataWindowNDC crop clips depth exactly like
            // color — same window, same rows.
            var.format = BE_VAR_FMT_F32_DEPTH;
            auto depth = be->frame.allocateOutput(var_bytes);
            if (!depth) {
                *err = "allocating the depth output failed";
                return false;
            }
            for (int y = 0; y < var.h; ++y) {
                const float* src = depth_su +
                    static_cast<size_t>(y + y_lo) * product.width + x_lo;
                for (int x = 0; x < var.w; ++x) {
                    const float meters = static_cast<float>(src[x] * mpu);
                    const size_t offset =
                        (static_cast<size_t>(y) * var.w + x) * sizeof(float);
                    std::memcpy(depth->data() + offset, &meters, sizeof(meters));
                }
            }
            var.data = std::move(depth);
        }
        out.vars.push_back(std::move(var));
    }
    be->attached_products.push_back(std::move(out));

    return true;
}

bool render_sensor_plan(be_ctx* be,
                        const std::vector<DerivedProduct>& products,
                        const SensorRenderPlan& plan,
                        ovstage_ordinal_t render_ordinal,
                        double step_start, double step_end,
                        std::map<std::string, be_ctx::SensorHistory>*
                            next_history,
                        std::string* err,
                        const ovr::source::SceneReadContext* source_context){
    if (!be || !err || !next_history || plan.size() != products.size()) {
        if (err) *err = "invalid sensor render plan";
        return false;
    }
    std::vector<std::string_view> selected_products;
    selected_products.reserve(products.size());
    for (const auto& product : products) selected_products.push_back(product.path);
    if (ovr_retain_render_products(be->renderer, selected_products).status != 0) {
        const auto error = ovgl_get_last_error();
        err->assign(error.ptr ? error.ptr : "", error.ptr ? error.length : 0);
        return false;
    }
    be->attached_products.clear();

    // Observe T1 for every selected product before rendering. This includes
    // products with zero due frames; the observations remain local to
    // next_history until the whole render/result transaction commits.
    std::vector<ovrtx_ovgl_camera_history::Matrix4> current_endpoints(
        products.size());
    for (size_t i = 0; i < products.size(); ++i) {
        auto history = next_history->find(products[i].path);
        if (history == next_history->end()) {
            *err = "camera history missing for render product '" +
                   products[i].path + "'";
            return false;
        }
        if (be->direct_bypass_active) {
            const auto* world = be->direct_pending->world(products[i].camera_path);
            if (!world) { *err = "Persistent camera node missing"; return false; }
            current_endpoints[i] = *world;
            continue;
        }
        std::vector<uint8_t> world;
        bool have_world = false;
        if (source_context) {
            ovr::source::SceneAttribute value;
            auto status = source_context->read(products[i].camera_path,
                "omni:fabric:worldMatrix", value, *err, sizeof(current_endpoints[i]));
            if (status == ovr::source::SceneReadStatus::Missing)
                status = source_context->read(products[i].camera_path,
                    "worldMatrix", value, *err, sizeof(current_endpoints[i]));
            if (status == ovr::source::SceneReadStatus::Invalid) return false;
            have_world = status == ovr::source::SceneReadStatus::Valid;
            world = std::move(value.bytes).takeBytes();
        } else {
            have_world = read_attr_host(be, render_ordinal, products[i].camera_path,
                                        "omni:fabric:worldMatrix", world) ||
                         read_attr_host(be, render_ordinal, products[i].camera_path,
                                        "worldMatrix", world);
        }
        if (!have_world) {
            *err = "camera prim '" + products[i].camera_path +
                   "' has no composed transform";
            return false;
        }
        if (world.size() != sizeof(current_endpoints[i])) {
            *err = "camera prim '" + products[i].camera_path +
                   "' has a malformed composed transform";
            return false;
        }
        std::memcpy(current_endpoints[i].data(), world.data(), world.size());
        if (be->direct_pending && std::getenv("OVR_VERIFY_DIRECT_SCENE")) {
            const auto* expected = be->direct_pending->world(products[i].camera_path);
            double max_relative = 0;
            if (!expected) { *err = "Direct camera node missing"; return false; }
            for (size_t component = 0; component < 16; ++component) {
                const double a = (*expected)[component], b = current_endpoints[i][component];
                const double relative = std::abs(a - b) / (1 + std::max(std::abs(a), std::abs(b)));
                if (!std::isfinite(relative) || relative > 1e-10) {
                    *err = "Direct camera transform mismatch"; return false;
                }
                max_relative = std::max(max_relative, relative);
            }
            std::fprintf(stderr, "OVRDIRECTCAMERA ordinal=%llu path=%s max-relative=%.17g\n",
                static_cast<unsigned long long>(render_ordinal), products[i].camera_path.c_str(), max_relative);
        }
    }

    // A step whose due frames are all depth-only reuses no pooled color
    // buffer; free the idle ones before the renderer allocates depth. Steps
    // that also write color keep them for reuse.
    bool writes_color = false, writes_depth_only = false;
    for (size_t i = 0; i < products.size(); ++i) {
        if (plan[i].empty()) continue;
        const bool depth_only = is_depth_only(products[i]);
        writes_color = writes_color || !depth_only;
        writes_depth_only = writes_depth_only || depth_only;
    }
    if (writes_depth_only && !writes_color) be->frame.releaseIdle();

    for (size_t i = 0; i < products.size(); ++i) {
        const auto history = next_history->find(products[i].path);
        for (const ScheduledFrame& frame : plan[i]) {
            ovrtx_ovgl_camera_history::Matrix4 sampled_camera;
            (void)ovrtx_ovgl_camera_history::sample_camera(
                history->second.camera.pose, current_endpoints[i],
                frame.render_end_time, step_start, step_end,
                &sampled_camera);
            if (!render_derived_product(be, products[i], render_ordinal,
                                        sampled_camera,
                                        frame.output_start_time,
                                        frame.output_end_time,
                                        frame.publish_output, err)) {
                be->attached_products.clear();
                return false;
            }
        }
    }
    for (size_t i = 0; i < products.size(); ++i) {
        auto history = next_history->find(products[i].path);
        ovrtx_ovgl_camera_history::observe_endpoint(
            &history->second.camera.pose, current_endpoints[i],
            !plan[i].empty());
    }
    return true;
}

}
