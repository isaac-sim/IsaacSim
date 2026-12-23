// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "dispatch.h"

using namespace ovr::provider::api;

extern "C" {
void* ovrtx_ovgl_get_ovgl_renderer(ovrtx_renderer_t* renderer) {
    if (!renderer || !renderer->be) return nullptr;
    return (void*)be_get_ovgl_renderer(renderer->be);
}

ovrtx_result_t ovrtx_ovgl_set_camera(ovrtx_renderer_t* renderer,
                                     const double eye[3], const double target[3],
                                     const double up[3], double fov_y_rad,
                                     int width, int height) {
    return guard_c_api("ovrtx_ovgl_set_camera", ovrtx_result_t{OVRTX_API_ERROR}, [&]() -> ovrtx_result_t {
    clear_err();
    if (!renderer || !renderer->be) { set_err("ovrtx_ovgl_set_camera: null renderer"); return {OVRTX_API_ERROR}; }
    if (renderer->attached) {
        set_err("ovrtx_ovgl_set_camera: not supported while attached to an ovstage "
                "(the camera derives from the stage's Camera prim and render-product binding)");
        return {OVRTX_API_ERROR};
    }
    if (!eye || !target || !up) {
        set_err("ovrtx_ovgl_set_camera: camera vectors are null");
        return {OVRTX_API_ERROR};
    }
    for (int i = 0; i < 3; ++i) {
        if (!std::isfinite(eye[i]) || !std::isfinite(target[i]) || !std::isfinite(up[i])) {
            set_err("ovrtx_ovgl_set_camera: camera vectors must be finite");
            return {OVRTX_API_ERROR};
        }
    }
    const double forward[3] = {
        target[0] - eye[0], target[1] - eye[1], target[2] - eye[2]};
    const double forward_norm =
        std::hypot(std::hypot(forward[0], forward[1]), forward[2]);
    const double up_norm = std::hypot(std::hypot(up[0], up[1]), up[2]);
    if (!std::isfinite(forward_norm) || !std::isfinite(up_norm) ||
        forward_norm <= 1e-12 || up_norm <= 1e-12) {
        set_err("ovrtx_ovgl_set_camera: eye/target direction and up vector must be non-zero");
        return {OVRTX_API_ERROR};
    }
    const double forward_unit[3] = {
        forward[0] / forward_norm, forward[1] / forward_norm, forward[2] / forward_norm};
    const double up_unit[3] = {up[0] / up_norm, up[1] / up_norm, up[2] / up_norm};
    const double side[3] = {
        forward_unit[1] * up_unit[2] - forward_unit[2] * up_unit[1],
        forward_unit[2] * up_unit[0] - forward_unit[0] * up_unit[2],
        forward_unit[0] * up_unit[1] - forward_unit[1] * up_unit[0]};
    const double side_sq =
        side[0] * side[0] + side[1] * side[1] + side[2] * side[2];
    if (side_sq <= 1e-24) {
        set_err("ovrtx_ovgl_set_camera: up vector must not be parallel to the view direction");
        return {OVRTX_API_ERROR};
    }
    if (!std::isfinite(fov_y_rad) || fov_y_rad <= 0.0 ||
        fov_y_rad >= 3.14159265358979323846) {
        set_err("ovrtx_ovgl_set_camera: field of view must be finite and in (0, pi)");
        return {OVRTX_API_ERROR};
    }
    if (width <= 0 || height <= 0) {
        set_err("ovrtx_ovgl_set_camera: image dimensions must be positive");
        return {OVRTX_API_ERROR};
    }
    const size_t w = static_cast<size_t>(width);
    const size_t h = static_cast<size_t>(height);
    if (w > std::numeric_limits<size_t>::max() / h / 4) {
        set_err("ovrtx_ovgl_set_camera: image dimensions overflow host storage");
        return {OVRTX_API_ERROR};
    }
    if (be_set_camera(renderer->be, eye, target, up, fov_y_rad, width, height) != 0) {
        set_err(std::string("ovrtx_ovgl_set_camera: ") + be_last_error());
        return {OVRTX_API_ERROR};
    }
    return {OVRTX_API_SUCCESS};
    });
}

// ── Adapter extension: ambient-occlusion settings (repo-ext, not part of the
// ovrtx ABI). Official ovrtx carries render settings as omni:rtx:* attributes
// on the RenderProduct; ovgl has no such schema, and its AO knobs are renderer
// state rather than scene state, so they get a side channel like the camera
// one above.
//
// Unlike that camera channel this is valid in BOTH lanes, attached and legacy:
// AO is a property of the renderer, not of how the scene reached it, and a
// front-end driving a live attached viewport is exactly the caller that needs
// it. Front-ends: the settings panels in robot-ovui and robot-usdview.
ovrtx_result_t ovrtx_ovgl_set_ao_settings(ovrtx_renderer_t* renderer, int enabled,
                                          float radius, float bias,
                                          float intensity, float strength) {
    return guard_c_api("ovrtx_ovgl_set_ao_settings", ovrtx_result_t{OVRTX_API_ERROR},
                       [&]() -> ovrtx_result_t {
        clear_err();
        if (!renderer || !renderer->be) {
            set_err("ovrtx_ovgl_set_ao_settings: null renderer");
            return {OVRTX_API_ERROR};
        }
        if (be_set_ao_settings(renderer->be, enabled, radius, bias,
                               intensity, strength) != 0) {
            set_err(std::string("ovrtx_ovgl_set_ao_settings: ") + be_last_error());
            return {OVRTX_API_ERROR};
        }
        return {OVRTX_API_SUCCESS};
    });
}

ovrtx_result_t ovrtx_ovgl_get_ao_settings(ovrtx_renderer_t* renderer, int* enabled,
                                          float* radius, float* bias,
                                          float* intensity, float* strength) {
    return guard_c_api("ovrtx_ovgl_get_ao_settings", ovrtx_result_t{OVRTX_API_ERROR},
                       [&]() -> ovrtx_result_t {
        clear_err();
        if (!renderer || !renderer->be) {
            set_err("ovrtx_ovgl_get_ao_settings: null renderer");
            return {OVRTX_API_ERROR};
        }
        if (be_get_ao_settings(renderer->be, enabled, radius, bias,
                               intensity, strength) != 0) {
            set_err(std::string("ovrtx_ovgl_get_ao_settings: ") + be_last_error());
            return {OVRTX_API_ERROR};
        }
        return {OVRTX_API_SUCCESS};
    });
}

namespace {
ovrtx_result_t set_gi_visibility_reuse(ovrtx_renderer_t* renderer,const ovr_gi_visibility_reuse_v1* s) {
    return guard_c_api("set_gi_visibility_reuse",ovrtx_result_t{OVRTX_API_ERROR},[&]() -> ovrtx_result_t {
        clear_err();
        if(!renderer || !renderer->be || !s || s->enabled>1) {
            set_err("Invalid GI visibility reuse settings");return {OVRTX_API_ERROR};
        }
        ovr_set_gi_visibility_reuse(be_get_ovgl_renderer(renderer->be),
            {{s->enabled!=0},{s->stationary_tolerance,s->camera_tolerance}});
        return {OVRTX_API_SUCCESS};
    });
}
ovrtx_result_t get_gi_visibility_reuse(ovrtx_renderer_t* renderer,ovr_gi_visibility_reuse_v1* s) {
    return guard_c_api("get_gi_visibility_reuse",ovrtx_result_t{OVRTX_API_ERROR},[&]() -> ovrtx_result_t {
        clear_err();
        if(!renderer || !renderer->be || !s) {
            set_err("Invalid GI visibility reuse query");return {OVRTX_API_ERROR};
        }
        const auto value=ovr_get_gi_visibility_reuse(be_get_ovgl_renderer(renderer->be));
        *s={uint32_t(value.resources.enabled),value.evaluation.stationaryTolerance,value.evaluation.cameraTolerance};
        return {OVRTX_API_SUCCESS};
    });
}
ovrtx_result_t set_filterable_area_shadows(ovrtx_renderer_t* renderer,const ovr_filterable_area_shadows_v1* s) {
    return guard_c_api("set_filterable_area_shadows",ovrtx_result_t{OVRTX_API_ERROR},[&]() -> ovrtx_result_t {
        clear_err();
        if(!renderer || !renderer->be || !s || s->enabled>1) {
            set_err("Invalid filterable area shadow settings");return {OVRTX_API_ERROR};
        }
        ovr_set_filterable_area_shadows(be_get_ovgl_renderer(renderer->be),
            {{s->enabled!=0,s->capture_origins,s->exponent},{s->taps,s->bleed_reduction,s->softness}});
        return {OVRTX_API_SUCCESS};
    });
}
ovrtx_result_t get_filterable_area_shadows(ovrtx_renderer_t* renderer,ovr_filterable_area_shadows_v1* settings) {
    return guard_c_api("get_filterable_area_shadows",ovrtx_result_t{OVRTX_API_ERROR},[&]() -> ovrtx_result_t {
        clear_err();
        if(!renderer || !renderer->be || !settings) {
            set_err("Invalid filterable area shadow query");return {OVRTX_API_ERROR};
        }
        const auto s=ovr_get_filterable_area_shadows(be_get_ovgl_renderer(renderer->be));
        *settings={uint32_t(s.resources.enabled),s.resources.captureOrigins,s.resources.exponent,
                   s.evaluation.taps,s.evaluation.bleedReduction,s.evaluation.softness};
        return {OVRTX_API_SUCCESS};
    });
}
ovrtx_result_t set_area_shadows(ovrtx_renderer_t *renderer, const ovr_area_shadows_v1 *settings) {
    return guard_c_api("set_area_shadows", ovrtx_result_t{OVRTX_API_ERROR}, [&]() -> ovrtx_result_t {
        clear_err();
        if(!renderer || !renderer->be || !settings) {
            set_err("Invalid area shadow settings");return {OVRTX_API_ERROR};
        }
        ovr_set_area_shadows(be_get_ovgl_renderer(renderer->be),
            {static_cast<ovr::AreaShadowMode>(settings->mode),settings->entries,
             settings->samples_per_patch,settings->samples_per_update,
             settings->fresh_connections,settings->patch_size});
        return {OVRTX_API_SUCCESS};
    });
}
ovrtx_result_t get_area_shadows(ovrtx_renderer_t *renderer, ovr_area_shadows_v1 *settings) {
    return guard_c_api("get_area_shadows", ovrtx_result_t{OVRTX_API_ERROR}, [&]() -> ovrtx_result_t {
        clear_err();
        if(!renderer || !renderer->be || !settings) {
            set_err("Invalid area shadow query");return {OVRTX_API_ERROR};
        }
        const auto options=ovr_get_area_shadows(be_get_ovgl_renderer(renderer->be));
        *settings={static_cast<uint32_t>(options.mode),options.entries,options.samplesPerPatch,
                   options.samplesPerUpdate,options.freshConnectionsPerFrame,options.patchSize};
        return {OVRTX_API_SUCCESS};
    });
}
ovrtx_result_t set_area_shadows_v2(ovrtx_renderer_t *renderer, const ovr_area_shadows_v2 *settings) {
    return guard_c_api("set_area_shadows_v2", ovrtx_result_t{OVRTX_API_ERROR}, [&]() -> ovrtx_result_t {
        clear_err();
        if(!renderer || !renderer->be || !settings) {
            set_err("Invalid area shadow settings");return {OVRTX_API_ERROR};
        }
        const auto &s=settings->resources;
        ovr_set_area_shadows(be_get_ovgl_renderer(renderer->be),
            {static_cast<ovr::AreaShadowMode>(s.mode),s.entries,s.samples_per_patch,
             s.samples_per_update,s.fresh_connections,s.patch_size,settings->max_visibility_uncertainty});
        return {OVRTX_API_SUCCESS};
    });
}
ovrtx_result_t get_area_shadows_v2(ovrtx_renderer_t *renderer, ovr_area_shadows_v2 *settings) {
    return guard_c_api("get_area_shadows_v2", ovrtx_result_t{OVRTX_API_ERROR}, [&]() -> ovrtx_result_t {
        clear_err();
        if(!renderer || !renderer->be || !settings) {
            set_err("Invalid area shadow query");return {OVRTX_API_ERROR};
        }
        const auto s=ovr_get_area_shadows(be_get_ovgl_renderer(renderer->be));
        *settings={{static_cast<uint32_t>(s.mode),s.entries,s.samplesPerPatch,
                    s.samplesPerUpdate,s.freshConnectionsPerFrame,s.patchSize},s.maxVisibilityUncertainty};
        return {OVRTX_API_SUCCESS};
    });
}
ovrtx_result_t set_screen_reflections(ovrtx_renderer_t *renderer,
                                     const ovr_screen_reflections_v1 *settings) {
    return guard_c_api("set_screen_reflections", ovrtx_result_t{OVRTX_API_ERROR}, [&]() -> ovrtx_result_t {
        clear_err();
        if(!renderer || !renderer->be || !settings || settings->enabled>1) {
            set_err("Invalid screen reflection settings");
            return {OVRTX_API_ERROR};
        }
        ovr_set_screen_reflections(be_get_ovgl_renderer(renderer->be),settings->enabled!=0);
        return {OVRTX_API_SUCCESS};
    });
}
ovrtx_result_t get_screen_reflections(ovrtx_renderer_t *renderer,
                                     ovr_screen_reflections_v1 *settings) {
    return guard_c_api("get_screen_reflections", ovrtx_result_t{OVRTX_API_ERROR}, [&]() -> ovrtx_result_t {
        clear_err();
        if(!renderer || !renderer->be || !settings) {
            set_err("Invalid screen reflection query");
            return {OVRTX_API_ERROR};
        }
        *settings={uint32_t(ovr_get_screen_reflections(be_get_ovgl_renderer(renderer->be)))};
        return {OVRTX_API_SUCCESS};
    });
}
ovrtx_result_t set_indirect_lighting(ovrtx_renderer_t *renderer,
                                    const ovr_indirect_lighting_v1 *settings) {
    return guard_c_api("set_indirect_lighting", ovrtx_result_t{OVRTX_API_ERROR}, [&]() -> ovrtx_result_t {
        clear_err();
        if(!renderer || !renderer->be || !settings) {
            set_err("Invalid indirect lighting settings");
            return {OVRTX_API_ERROR};
        }
        ovr_set_indirect_lighting(be_get_ovgl_renderer(renderer->be),
            {static_cast<ovr::IndirectLightingMode>(settings->mode),settings->probe_axis,settings->probe_updates});
        return {OVRTX_API_SUCCESS};
    });
}
ovrtx_result_t get_indirect_lighting(ovrtx_renderer_t *renderer,
                                    ovr_indirect_lighting_v1 *settings) {
    return guard_c_api("get_indirect_lighting", ovrtx_result_t{OVRTX_API_ERROR}, [&]() -> ovrtx_result_t {
        clear_err();
        if(!renderer || !renderer->be || !settings) {
            set_err("Invalid indirect lighting query");
            return {OVRTX_API_ERROR};
        }
        const auto options=ovr_get_indirect_lighting(be_get_ovgl_renderer(renderer->be));
        *settings={static_cast<uint32_t>(options.mode),options.probeAxis,options.probeUpdates};
        return {OVRTX_API_SUCCESS};
    });
}
ovrtx_result_t set_mesh_edges(ovrtx_renderer_t* renderer, const ovr_mesh_edges_v1* settings) {
    return guard_c_api("set_mesh_edges", ovrtx_result_t{OVRTX_API_ERROR}, [&]() -> ovrtx_result_t {
        clear_err();
        if (!renderer || !renderer->be || !settings || settings->mode>1 || settings->weld_positions>1 ||
            !std::isfinite(settings->crease_degrees) || settings->crease_degrees<0 || settings->crease_degrees>180)
            throw std::invalid_argument("Invalid mesh edge settings");
        const auto &style=settings->style;
        if (style.enabled>1 || style.depth_test>1 || !std::isfinite(style.width) || style.width<=0 || style.width>256 ||
            !std::isfinite(style.depth_bias) || style.depth_bias<0 || style.depth_bias>1)
            throw std::invalid_argument("Invalid mesh edge style");
        OvrMeshEdgeSettings value;
        value.style.enabled=style.enabled!=0;value.style.depthTest=style.depth_test!=0;
        value.style.width=style.width;value.style.depthBias=style.depth_bias;
        for(unsigned i=0;i<4;++i) {
            if(!std::isfinite(style.color[i]))throw std::invalid_argument("Nonfinite mesh edge color");
            value.style.color[i]=style.color[i];
        }
        value.mode=static_cast<ovr::geometry::EdgeMode>(settings->mode);
        value.weldPositions=settings->weld_positions!=0;value.creaseDegrees=settings->crease_degrees;
        ovr_set_mesh_edges(be_get_ovgl_renderer(renderer->be),value);
        return {OVRTX_API_SUCCESS};
    });
}
ovrtx_result_t get_mesh_edges(ovrtx_renderer_t* renderer, ovr_mesh_edges_v1* settings) {
    return guard_c_api("get_mesh_edges", ovrtx_result_t{OVRTX_API_ERROR}, [&]() -> ovrtx_result_t {
        clear_err();
        if(!renderer || !renderer->be || !settings)throw std::invalid_argument("Invalid mesh edge query");
        const auto value=ovr_get_mesh_edges(be_get_ovgl_renderer(renderer->be));
        const auto &style=value.style;
        *settings={{uint32_t(style.enabled),uint32_t(style.depthTest),style.width,style.depthBias,
          {style.color[0],style.color[1],style.color[2],style.color[3]}},
          uint32_t(value.mode),uint32_t(value.weldPositions),value.creaseDegrees};
        return {OVRTX_API_SUCCESS};
    });
}
ovrtx_result_t set_wireframe(ovrtx_renderer_t* renderer, const ovr_wireframe_v1* settings) {
    return guard_c_api("set_wireframe", ovrtx_result_t{OVRTX_API_ERROR}, [&]() -> ovrtx_result_t {
        clear_err();
        if (!renderer || !renderer->be || !settings || settings->enabled>1 || settings->depth_test>1 ||
            !std::isfinite(settings->width) || settings->width<=0 || settings->width>256 ||
            !std::isfinite(settings->depth_bias) || settings->depth_bias<0 || settings->depth_bias>1)
            throw std::invalid_argument("Invalid wireframe settings");
        ovr::Wireframe value;value.enabled=settings->enabled!=0;value.depthTest=settings->depth_test!=0;
        value.width=settings->width;value.depthBias=settings->depth_bias;
        for(unsigned i=0;i<4;++i){
            if(!std::isfinite(settings->color[i]))throw std::invalid_argument("Nonfinite wireframe color");
            value.color[i]=settings->color[i];
        }
        ovr_set_wireframe(be_get_ovgl_renderer(renderer->be),value);
        return {OVRTX_API_SUCCESS};
    });
}
ovrtx_result_t get_wireframe(ovrtx_renderer_t* renderer, ovr_wireframe_v1* settings) {
    return guard_c_api("get_wireframe", ovrtx_result_t{OVRTX_API_ERROR}, [&]() -> ovrtx_result_t {
        clear_err();
        if(!renderer || !renderer->be || !settings)throw std::invalid_argument("Invalid wireframe query");
        const auto value=ovr_get_wireframe(be_get_ovgl_renderer(renderer->be));
        *settings={uint32_t(value.enabled),uint32_t(value.depthTest),value.width,value.depthBias,
                   {value.color[0],value.color[1],value.color[2],value.color[3]}};
        return {OVRTX_API_SUCCESS};
    });
}
ovrtx_result_t set_debug_lines(ovrtx_renderer_t* renderer, const ovr_debug_line_v1* lines, uint32_t count) {
    return guard_c_api("set_debug_lines", ovrtx_result_t{OVRTX_API_ERROR}, [&]() -> ovrtx_result_t {
        clear_err();
        if (!renderer || !renderer->be || count > OVR_DEBUG_LINES_MAX_COUNT_V1 || (count && !lines))
            throw std::invalid_argument("Invalid debug-line batch");
        std::vector<ovr::DebugLine> next;
        next.reserve(count);
        for (uint32_t i=0; i<count; ++i) {
            const auto& line=lines[i];
            if (line.depth_test>1 || line.reserved[0] || line.reserved[1] || line.reserved[2] ||
                !std::isfinite(line.width) || line.width<=0 || line.width>256 ||
                !std::isfinite(line.depth_bias) || line.depth_bias<0 || line.depth_bias>1)
                throw std::invalid_argument("Invalid debug-line width, depth policy or reserved field");
            ovr::DebugLine converted;
            for (unsigned j=0;j<3;++j) {
                if (!std::isfinite(line.start[j]) || !std::isfinite(line.end[j]))
                    throw std::invalid_argument("Nonfinite debug-line endpoint");
                converted.start[j]=line.start[j];converted.end[j]=line.end[j];
            }
            for (unsigned j=0;j<4;++j) {
                if (!std::isfinite(line.color[j])) throw std::invalid_argument("Nonfinite debug-line color");
                converted.color[j]=line.color[j];
            }
            converted.width=line.width;converted.depthBias=line.depth_bias;converted.depthTest=line.depth_test!=0;
            next.push_back(converted);
        }
        ovr_replace_debug_lines(be_get_ovgl_renderer(renderer->be), std::move(next));
        return {OVRTX_API_SUCCESS};
    });
}
ovrtx_result_t get_debug_line_count(ovrtx_renderer_t* renderer, uint32_t* count) {
    return guard_c_api("get_debug_line_count", ovrtx_result_t{OVRTX_API_ERROR}, [&]() -> ovrtx_result_t {
        clear_err();
        if (!renderer || !renderer->be || !count) throw std::invalid_argument("Invalid debug-line count query");
        *count=ovr_debug_line_count(be_get_ovgl_renderer(renderer->be));
        return {OVRTX_API_SUCCESS};
    });
}
ovrtx_result_t set_render_settings(ovrtx_renderer_t *renderer,
                                   const ovr_render_settings_v1 *settings) {
    return guard_c_api("set_render_settings", ovrtx_result_t{OVRTX_API_ERROR}, [&]() -> ovrtx_result_t {
        clear_err();
        if (!renderer || !renderer->be || !settings ||
            settings->shading_mode > OVR_SHADING_FLAT_DIFFUSE ||
            settings->global_illumination > 1 || settings->shadows > 1 ||
            settings->reflections > 1) {
            set_err("Invalid raster render settings");
            return {OVRTX_API_ERROR};
        }
        auto effects = ovr_get_render_effects(be_get_ovgl_renderer(renderer->be));
        effects.shading = static_cast<ovr::ShadingMode>(settings->shading_mode);
        effects.globalIllumination = settings->global_illumination != 0;
        effects.shadows = settings->shadows != 0;
        effects.reflections = settings->reflections != 0;
        ovr_set_render_effects(be_get_ovgl_renderer(renderer->be), effects);
        return {OVRTX_API_SUCCESS};
    });
}
ovrtx_result_t get_render_settings(ovrtx_renderer_t *renderer,
                                   ovr_render_settings_v1 *settings) {
    return guard_c_api("get_render_settings", ovrtx_result_t{OVRTX_API_ERROR}, [&]() -> ovrtx_result_t {
        clear_err();
        if (!renderer || !renderer->be || !settings) {
            set_err("Invalid raster render settings query");
            return {OVRTX_API_ERROR};
        }
        const auto effects = ovr_get_render_effects(be_get_ovgl_renderer(renderer->be));
        *settings = {static_cast<uint32_t>(effects.shading), uint32_t(effects.globalIllumination),
                     uint32_t(effects.shadows), uint32_t(effects.reflections)};
        return {OVRTX_API_SUCCESS};
    });
}
ovrtx_result_t set_render_settings_v2(ovrtx_renderer_t *renderer,
                                      const ovr_render_settings_v2 *settings) {
    return guard_c_api("set_render_settings_v2", ovrtx_result_t{OVRTX_API_ERROR}, [&]() -> ovrtx_result_t {
        clear_err();
        if (!renderer || !renderer->be || !settings ||
            settings->base.shading_mode > OVR_SHADING_FLAT_DIFFUSE ||
            settings->base.global_illumination > 1 || settings->base.shadows > 1 ||
            settings->base.reflections > 1 || settings->screen_space_reflections > 1) {
            set_err("Invalid raster render settings");
            return {OVRTX_API_ERROR};
        }
        auto effects = ovr_get_render_effects(be_get_ovgl_renderer(renderer->be));
        effects.shading = static_cast<ovr::ShadingMode>(settings->base.shading_mode);
        effects.globalIllumination = settings->base.global_illumination != 0;
        effects.shadows = settings->base.shadows != 0;
        effects.reflections = settings->base.reflections != 0;
        effects.screenSpaceReflections = settings->screen_space_reflections != 0;
        ovr_set_render_effects(be_get_ovgl_renderer(renderer->be), effects);
        return {OVRTX_API_SUCCESS};
    });
}
ovrtx_result_t get_render_settings_v2(ovrtx_renderer_t *renderer,
                                      ovr_render_settings_v2 *settings) {
    return guard_c_api("get_render_settings_v2", ovrtx_result_t{OVRTX_API_ERROR}, [&]() -> ovrtx_result_t {
        clear_err();
        if (!settings) {
            set_err("Invalid raster render settings query");
            return {OVRTX_API_ERROR};
        }
        const auto result = get_render_settings(renderer, &settings->base);
        if (result.status != OVRTX_API_SUCCESS) return result;
        const auto effects = ovr_get_render_effects(be_get_ovgl_renderer(renderer->be));
        settings->screen_space_reflections = uint32_t(effects.screenSpaceReflections);
        return {OVRTX_API_SUCCESS};
    });
}
ovrtx_result_t set_display_transfer(ovrtx_renderer_t *renderer,
                                    const ovr_display_transfer_v1 *settings) {
    return guard_c_api("set_display_transfer", ovrtx_result_t{OVRTX_API_ERROR}, [&]() -> ovrtx_result_t {
        clear_err();
        if (!renderer || !renderer->be || !settings || settings->tone_curve > OVR_TONE_CURVE_NONE) {
            set_err("Invalid display transfer settings");
            return {OVRTX_API_ERROR};
        }
        auto effects = ovr_get_render_effects(be_get_ovgl_renderer(renderer->be));
        effects.toneCurve = static_cast<ovr::ToneCurve>(settings->tone_curve);
        ovr_set_render_effects(be_get_ovgl_renderer(renderer->be), effects);
        return {OVRTX_API_SUCCESS};
    });
}
ovrtx_result_t get_display_transfer(ovrtx_renderer_t *renderer,
                                    ovr_display_transfer_v1 *settings) {
    return guard_c_api("get_display_transfer", ovrtx_result_t{OVRTX_API_ERROR}, [&]() -> ovrtx_result_t {
        clear_err();
        if (!renderer || !renderer->be || !settings) {
            set_err("Invalid display transfer query");
            return {OVRTX_API_ERROR};
        }
        const auto effects = ovr_get_render_effects(be_get_ovgl_renderer(renderer->be));
        settings->tone_curve = static_cast<uint32_t>(effects.toneCurve);
        return {OVRTX_API_SUCCESS};
    });
}
ovrtx_result_t set_transform_precision(ovrtx_renderer_t *renderer,
                                      const ovr_transform_precision_v1 *settings) {
    return guard_c_api("set_transform_precision", ovrtx_result_t{OVRTX_API_ERROR}, [&]() -> ovrtx_result_t {
        clear_err();
        if (!renderer || !renderer->be || !settings || settings->strict > 1) {
            set_err("Invalid transform precision settings");
            return {OVRTX_API_ERROR};
        }
        ovr_set_transform_precision(be_get_ovgl_renderer(renderer->be), settings->strict != 0);
        return {OVRTX_API_SUCCESS};
    });
}
ovrtx_result_t get_transform_precision(ovrtx_renderer_t *renderer,
                                      ovr_transform_precision_v1 *settings) {
    return guard_c_api("get_transform_precision", ovrtx_result_t{OVRTX_API_ERROR}, [&]() -> ovrtx_result_t {
        clear_err();
        if (!renderer || !renderer->be || !settings) {
            set_err("Invalid transform precision settings query");
            return {OVRTX_API_ERROR};
        }
        *settings = {uint32_t(ovr_get_transform_precision(be_get_ovgl_renderer(renderer->be)))};
        return {OVRTX_API_SUCCESS};
    });
}
} // namespace

// ── Adapter extension: lidar/radar returns in the viewport (repo-ext, not
// part of the ovrtx ABI).
//
// WHY THIS IS HERE AT ALL. ovgl has had a complete point path since
// PLAN_FLEET_LIDAR §10 -- `ovgl_set_point_cloud`, a per-slot visibility
// toggle, and a zero-copy import of the producer's own GPU buffer. What it did
// NOT have was a way through this shim, and every editor in this repo renders
// THROUGH the shim, not through ovgl directly. So the renderer could draw a
// cloud that no editor could ask it to draw, and `ovsensors/viewport.py`'s
// standing claim -- "a per-editor toggle is the only per-editor work" -- was
// one seam short of true.
//
// This is deliberately NOT a `PointCloud` RENDER VAR. The shim publishes
// only LdrColor/LdrColorSD and DistanceToImagePlaneSD, and that gap is
// documented in three places; a render var would mean this backend claims to SIMULATE a
// lidar, which it does not and must not. This is the opposite direction: a
// cloud somebody else produced, drawn over the raster image. The viewport is a
// CONSUMER of a scan and never a producer, which is the whole rule
// `ovsensors/viewport.py` exists to keep.
//
// Valid in BOTH lanes, attached and legacy, like the AO channel and unlike the
// camera one: a published cloud is a property of the renderer, not of how the
// scene got there. Fields are flat rather than an `ovgl_point_cloud_t` so a
// ctypes front-end need not mirror a struct layout it would have to keep in
// step with ovgl.h; see ovgl.h for the record contract, the "zero xform means
// identity" rule, and the intensity ramp domain.
ovrtx_result_t ovrtx_ovgl_set_point_cloud(ovrtx_renderer_t* renderer, int32_t slot,
                                          const void* data, uint32_t count,
                                          uint32_t stride, uint32_t position_offset,
                                          int32_t intensity_offset,
                                          const double xform[16], float point_size,
                                          float intensity_min, float intensity_max) {
    return guard_c_api("ovrtx_ovgl_set_point_cloud", ovrtx_result_t{OVRTX_API_ERROR},
                       [&]() -> ovrtx_result_t {
        clear_err();
        if (!renderer || !renderer->be) {
            set_err("ovrtx_ovgl_set_point_cloud: null renderer");
            return {OVRTX_API_ERROR};
        }
        if (be_set_point_cloud(renderer->be, slot, data, count, stride,
                               position_offset, intensity_offset, xform,
                               point_size, intensity_min, intensity_max) != 0) {
            set_err(std::string("ovrtx_ovgl_set_point_cloud: ") + be_last_error());
            return {OVRTX_API_ERROR};
        }
        return {OVRTX_API_SUCCESS};
    });
}

ovrtx_result_t ovrtx_ovgl_set_point_cloud_visible(ovrtx_renderer_t* renderer,
                                                  int32_t slot, int visible) {
    return guard_c_api("ovrtx_ovgl_set_point_cloud_visible",
                       ovrtx_result_t{OVRTX_API_ERROR}, [&]() -> ovrtx_result_t {
        clear_err();
        if (!renderer || !renderer->be) {
            set_err("ovrtx_ovgl_set_point_cloud_visible: null renderer");
            return {OVRTX_API_ERROR};
        }
        if (be_set_point_cloud_visible(renderer->be, slot, visible) != 0) {
            set_err(std::string("ovrtx_ovgl_set_point_cloud_visible: ") + be_last_error());
            return {OVRTX_API_ERROR};
        }
        return {OVRTX_API_SUCCESS};
    });
}

ovrtx_result_t ovrtx_ovgl_clear_point_clouds(ovrtx_renderer_t* renderer) {
    return guard_c_api("ovrtx_ovgl_clear_point_clouds",
                       ovrtx_result_t{OVRTX_API_ERROR}, [&]() -> ovrtx_result_t {
        clear_err();
        if (!renderer || !renderer->be) {
            set_err("ovrtx_ovgl_clear_point_clouds: null renderer");
            return {OVRTX_API_ERROR};
        }
        if (be_clear_point_clouds(renderer->be) != 0) {
            set_err(std::string("ovrtx_ovgl_clear_point_clouds: ") + be_last_error());
            return {OVRTX_API_ERROR};
        }
        return {OVRTX_API_SUCCESS};
    });
}

// ── Adapter extension: immediate viewport pick (repo-ext, not part of the
// ovrtx ABI). The official protocol (ovrtx_enqueue_pick_query) resolves on
// the NEXT step that renders the product, so a click is answered a full
// frame later. The GPU visibility query needs no render: it samples the resident
// scene cache with the camera of the LAST drawn frame — which is exactly the
// frame the click landed on. Same [0,1] top-left-origin NDC rect as the
// enqueue path; hidden and pickable=false prims are excluded; unique prims,
// nearest hit per sample. *inout_hits is capacity in / hit count out; a rect
// over empty space (or a not-yet-rendered scene) succeeds with zero hits.
// Hit-path pointers stay valid until the next pick on the calling thread —
// the renderer is single-threaded by contract, same as every entry here.
// Valid in both lanes, attached and legacy. Front-ends: click picking in
// robot-ovui's viewer_session and robot-usdview's ovrtx engine.
ovrtx_result_t ovrtx_ovgl_pick_rect(ovrtx_renderer_t* renderer,
                                    float left_ndc, float top_ndc,
                                    float right_ndc, float bottom_ndc,
                                    const char** out_paths,
                                    double* out_world_pos /*3 per hit*/,
                                    size_t* inout_hits) {
    return guard_c_api("ovrtx_ovgl_pick_rect", ovrtx_result_t{OVRTX_API_ERROR},
                       [&]() -> ovrtx_result_t {
        clear_err();
        if (!renderer || !renderer->be) {
            set_err("ovrtx_ovgl_pick_rect: null renderer");
            return {OVRTX_API_ERROR};
        }
        if (!inout_hits) {
            set_err("ovrtx_ovgl_pick_rect: inout_hits is null");
            return {OVRTX_API_ERROR};
        }
        if (be_pick_rect(renderer->be, left_ndc, top_ndc, right_ndc, bottom_ndc,
                         out_paths, out_world_pos, inout_hits) != 0) {
            set_err(std::string("ovrtx_ovgl_pick_rect: ") + be_last_error());
            return {OVRTX_API_ERROR};
        }
        return {OVRTX_API_SUCCESS};
    });
}


ovrtx_result_t provider_query_extension(const char* name, const void** vtable) {
    clear_err();
    if (!name || !vtable) {
        if (vtable) *vtable = nullptr;
        set_err("provider_query_extension: name and vtable are required");
        return {OVRTX_API_ERROR};
    }
    *vtable = nullptr;
    set_err(std::string("provider_query_extension: unknown extension: ") + name);
    return {OVRTX_API_ERROR};
}


} // extern C

extern "C" int be_declare_transforms(be_ctx*, uint64_t, uint64_t, const uint64_t*, size_t);
extern "C" int be_declare_input_window(be_ctx*, uint64_t, uint64_t);
extern "C" int be_declare_input_window_flags(be_ctx*, uint64_t, uint64_t, uint32_t);
extern "C" int be_set_stage_notifications(be_ctx*, uint32_t);
extern "C" int be_get_stage_notifications(be_ctx*, uint32_t*);
namespace {
ovrtx_result_t declareStageNotifications(ovrtx_renderer_t* instance, uint32_t contract) {
  return guard_c_api("declare stage notifications", ovrtx_result_t{OVRTX_API_ERROR}, [&]() {
    if (!instance || be_set_stage_notifications(instance->be, contract)) {
      set_err("Invalid stage notification contract");
      return ovrtx_result_t{OVRTX_API_ERROR};
    }
    clear_err();
    return ovrtx_result_t{OVRTX_API_SUCCESS};
  });
}
ovrtx_result_t getStageNotifications(ovrtx_renderer_t* instance, uint32_t* contract) {
  return guard_c_api("get stage notifications", ovrtx_result_t{OVRTX_API_ERROR}, [&]() {
    if (!instance || be_get_stage_notifications(instance->be, contract)) {
      set_err("Invalid stage notification query");
      return ovrtx_result_t{OVRTX_API_ERROR};
    }
    clear_err();
    return ovrtx_result_t{OVRTX_API_SUCCESS};
  });
}
ovrtx_result_t declareInputWindow(ovrtx_renderer_t* instance, uint64_t input_start, uint64_t ordinal) {
  return guard_c_api("declare input window", ovrtx_result_t{OVRTX_API_ERROR}, [&]() {
    if (!instance || be_declare_input_window(instance->be, input_start, ordinal)) {
      set_err("Invalid attached input window");
      return ovrtx_result_t{OVRTX_API_ERROR};
    }
    clear_err();
    return ovrtx_result_t{OVRTX_API_SUCCESS};
  });
}
ovrtx_result_t declareInputWindowFlags(ovrtx_renderer_t* instance, uint64_t input_start, uint64_t ordinal,
                                      uint32_t flags) {
  return guard_c_api("declare input window", ovrtx_result_t{OVRTX_API_ERROR}, [&]() {
    if (!instance || be_declare_input_window_flags(instance->be, input_start, ordinal, flags)) {
      set_err("Invalid attached input window");
      return ovrtx_result_t{OVRTX_API_ERROR};
    }
    clear_err();
    return ovrtx_result_t{OVRTX_API_SUCCESS};
  });
}
ovrtx_result_t declareTransforms(ovrtx_renderer_t* instance, uint64_t after,
                                 uint64_t ordinal, const uint64_t* paths, size_t count) {
  return guard_c_api("declare transform window", ovrtx_result_t{OVRTX_API_ERROR}, [&]() {
    if (!instance || be_declare_transforms(instance->be, after, ordinal, paths, count)) {
      set_err("Invalid attached transform window");
      return ovrtx_result_t{OVRTX_API_ERROR};
    }
    clear_err();
    return ovrtx_result_t{OVRTX_API_SUCCESS};
  });
}
}

#if defined(__linux__)
namespace {
struct VulkanOutputLease {
  ovrtx_ovgl_detail::FrameStorage::Snapshot snapshot;
  int fd = -1;
  ~VulkanOutputLease() { if (fd >= 0) ::close(fd); }
};
struct DmaBufOutputLease {
  ovrtx_ovgl_detail::FrameStorage::Snapshot snapshot;
  int fd = -1;
  ~DmaBufOutputLease() { if (fd >= 0) ::close(fd); }
};
void releaseDmaBufOutput(void* lease) {
  delete static_cast<DmaBufOutputLease*>(lease);
}
ovrtx_result_t copyDmaBufOutputToHost(void* lease, uint8_t* destination,
                                      uint64_t destinationBytes) {
  return guard_c_api("copyDmaBufOutputToHost", ovrtx_result_t{OVRTX_API_ERROR}, [&]() {
    clear_err();
    auto* retained = static_cast<DmaBufOutputLease*>(lease);
    if (!retained || !retained->snapshot || !destination ||
        destinationBytes != retained->snapshot->size())
      throw std::invalid_argument("Invalid DMA-BUF host copy destination");
    retained->snapshot->gpu.copyToHost({destination, size_t(destinationBytes)});
    return ovrtx_result_t{OVRTX_API_SUCCESS};
  });
}
ovrtx_result_t waitDmaBufOutput(void* lease, ovrtx_timeout_t timeout) {
  return guard_c_api("waitDmaBufOutput", ovrtx_result_t{OVRTX_API_ERROR}, [&]() {
    clear_err();
    auto* retained = static_cast<DmaBufOutputLease*>(lease);
    if (!retained || !retained->snapshot)
      throw std::invalid_argument("Invalid DMA-BUF output lease");
    return ovrtx_result_t{retained->snapshot->gpu.wait(timeout.time_out_ns)
                              ? OVRTX_API_SUCCESS : OVRTX_API_TIMEOUT};
  });
}
ovrtx_result_t abandonDmaBufOutput(void* lease) {
  return guard_c_api("abandonDmaBufOutput", ovrtx_result_t{OVRTX_API_ERROR}, [&]() {
    clear_err();
    auto* retained = static_cast<DmaBufOutputLease*>(lease);
    if (!retained || !retained->snapshot)
      throw std::invalid_argument("Invalid DMA-BUF output lease");
    ovr::abandonDmaBuf(retained->snapshot->gpu);
    return ovrtx_result_t{OVRTX_API_SUCCESS};
  });
}
ovrtx_result_t setDmaBufOutput(ovrtx_renderer_t* instance, int enabled) {
  return guard_c_api("setDmaBufOutput", ovrtx_result_t{OVRTX_API_ERROR}, [&]() {
    clear_err();
    if (!instance || !instance->be || !be_get_ovgl_renderer(instance->be))
      throw std::invalid_argument("DMA-BUF output requires a renderer");
    ovr_set_dma_buf_output(be_get_ovgl_renderer(instance->be), enabled != 0);
    return ovrtx_result_t{OVRTX_API_SUCCESS};
  });
}
ovrtx_result_t acquireDmaBufOutputImpl(ovrtx_renderer_t* instance,
    ovrtx_render_var_output_handle_t handle, ovrtx_timeout_t timeout,
    ovr_dma_buf_output_v1* out, bool deferred) {
  if (out) { *out = {}; out->fd = -1; }
  return guard_c_api("acquireDmaBufOutput", ovrtx_result_t{OVRTX_API_ERROR}, [&]() {
    clear_err();
    if (!instance || !out)
      throw std::invalid_argument("Null DMA-BUF output argument");
    const auto found = instance->output_to_step.find(handle);
    if (found == instance->output_to_step.end())
      throw std::invalid_argument("Invalid DMA-BUF output handle");
    const auto& [stepHandle, productIndex, frameIndex, varIndex] = found->second;
    const auto step = instance->steps.find(stepHandle);
    if (step == instance->steps.end())
      throw std::invalid_argument("Released DMA-BUF output");
    const auto& frame = step->second->product_results.at(productIndex)
                            .frames.at(frameIndex).vars.at(varIndex).frame;
    if (!frame || !frame->backend_owner || frame->dtype.code != kDLUInt ||
        frame->dtype.bits != 8 || frame->dtype.lanes != 1 ||
        frame->shape[0] <= 0 || frame->shape[1] <= 0 || frame->shape[2] != 4)
      throw std::invalid_argument("DMA-BUF export requires RGBA8 color output");
    using Snapshot = ovrtx_ovgl_detail::FrameStorage::Snapshot;
    const auto& snapshot = *static_cast<const Snapshot*>(frame->backend_owner);
    if (!snapshot || !snapshot->gpu)
      throw std::invalid_argument("Output has no retained GPU allocation");
    // Refuse storage that can never export before waiting on it.
    if (!snapshot->gpu.interface<ovr::DmaBufColor>())
      throw std::invalid_argument("Color storage does not support DMA-BUF");
    if (!deferred && !snapshot->gpu.wait(timeout.time_out_ns))
      return ovrtx_result_t{OVRTX_API_TIMEOUT};
    auto lease = std::make_unique<DmaBufOutputLease>();
    lease->snapshot = snapshot;
    const auto exported = deferred ? ovr::exportDmaBufDeferred(snapshot->gpu)
                                   : ovr::exportDmaBuf(snapshot->gpu);
    if (exported.fd < 0)
      throw std::runtime_error("DMA-BUF export returned no descriptor");
    lease->fd = exported.fd;
    out->fd = exported.fd;
    out->width = exported.width;
    out->height = exported.height;
    out->row_pitch_bytes = exported.rowPitchBytes;
    out->drm_format = exported.drmFormat;
    out->modifier = exported.modifier;
    out->allocation_bytes = exported.allocationBytes;
    std::copy(exported.deviceUUID.begin(), exported.deviceUUID.end(), out->device_uuid);
    out->lease = lease.release();
    return ovrtx_result_t{OVRTX_API_SUCCESS};
  });
}
ovrtx_result_t acquireDmaBufOutput(ovrtx_renderer_t* instance,
    ovrtx_render_var_output_handle_t handle, ovrtx_timeout_t timeout,
    ovr_dma_buf_output_v1* out) {
  return acquireDmaBufOutputImpl(instance, handle, timeout, out, false);
}
ovrtx_result_t acquireDmaBufOutputDeferred(ovrtx_renderer_t* instance,
    ovrtx_render_var_output_handle_t handle, ovr_dma_buf_output_v1* out) {
  return acquireDmaBufOutputImpl(instance, handle, ovrtx_timeout_t{}, out, true);
}
void releaseVulkanOutput(void* lease) {
  delete static_cast<VulkanOutputLease*>(lease);
}
ovrtx_result_t acquireVulkanOutput(ovrtx_renderer_t* instance,
    ovrtx_render_var_output_handle_t handle, ovrtx_timeout_t timeout,
    ovr_vulkan_output_v1* out) {
  if (out) { *out = {}; out->fd = -1; }
  return guard_c_api("acquireVulkanOutput", ovrtx_result_t{OVRTX_API_ERROR}, [&]() {
    clear_err();
    if (!instance || !out)
      throw std::invalid_argument("Null Vulkan output argument");
    const auto found = instance->output_to_step.find(handle);
    if (found == instance->output_to_step.end())
      throw std::invalid_argument("Invalid Vulkan output handle");
    const auto& [stepHandle, productIndex, frameIndex, varIndex] = found->second;
    const auto step = instance->steps.find(stepHandle);
    if (step == instance->steps.end())
      throw std::invalid_argument("Released Vulkan output");
    const auto& frame = step->second->product_results.at(productIndex)
                            .frames.at(frameIndex).vars.at(varIndex).frame;
    if (!frame || !frame->backend_owner || frame->dtype.code != kDLUInt ||
        frame->dtype.bits != 8 || frame->dtype.lanes != 1 ||
        frame->shape[0] <= 0 || frame->shape[1] <= 0 || frame->shape[2] != 4)
      throw std::invalid_argument("Vulkan export requires RGBA8 color output");
    using Snapshot = ovrtx_ovgl_detail::FrameStorage::Snapshot;
    const auto& snapshot = *static_cast<const Snapshot*>(frame->backend_owner);
    if (!snapshot || !snapshot->gpu)
      throw std::invalid_argument("Output has no retained GPU allocation");
    if (!snapshot->gpu.wait(timeout.time_out_ns))
      return ovrtx_result_t{OVRTX_API_TIMEOUT};
    auto lease = std::make_unique<VulkanOutputLease>();
    lease->snapshot = snapshot;
    const auto exported = ovr::exportOpaqueFd(snapshot->gpu);
    lease->fd = exported.fd;
    out->fd = exported.fd;
    out->width = uint32_t(frame->shape[1]);
    out->height = uint32_t(frame->shape[0]);
    out->row_pitch_bytes = out->width * 4;
    out->memory_type_index = exported.memoryTypeIndex;
    out->allocation_bytes = exported.allocationBytes;
    out->pixel_bytes = exported.pixelBytes;
    std::copy(exported.deviceUUID.begin(), exported.deviceUUID.end(), out->device_uuid);
    out->lease = lease.release();
    return ovrtx_result_t{OVRTX_API_SUCCESS};
  });
}
} // namespace
#endif

namespace {
ovrtx_result_t fetchResultMetadata(ovrtx_renderer_t* instance,
    ovrtx_step_result_handle_t handle, ovrtx_timeout_t timeout,
    ovrtx_render_product_set_outputs_t* out) {
  if(out)std::memset(out,0,sizeof(*out));
  return guard_c_api("fetchResultMetadata",ovrtx_result_t{OVRTX_API_ERROR},[&]() {
    return provider_fetch_results(instance,handle,timeout,out);
  });
}
}

extern "C" ovrtx_result_t ovrtx_query_extension(const char *name,
                                                const void **table) {
  if (table)
    *table = nullptr;
  if (!name || !table) {
    set_err("ovrtx_query_extension: name and vtable are required");
    return {OVRTX_API_ERROR};
  }
  if (std::strcmp(name,OVR_EXTENSION_DEFERRED_RESULTS_V1)==0) {
    static const ovr_deferred_results_extension_v1 results{1,&fetchResultMetadata};
    clear_err();*table=&results;return {OVRTX_API_SUCCESS};
  }
  if (std::strcmp(name, OVR_EXTENSION_TRANSFORM_WINDOW_V1) == 0) {
    static const ovr_transform_window_v1 window{1, &declareTransforms};
    clear_err();
    *table = &window;
    return {OVRTX_API_SUCCESS};
  }
  if (std::strcmp(name, OVR_EXTENSION_STAGE_NOTIFICATIONS_V1) == 0) {
    static const ovr_stage_notifications_v1 notifications{1, &declareStageNotifications,
                                                          &getStageNotifications};
    clear_err();
    *table = &notifications;
    return {OVRTX_API_SUCCESS};
  }
  if (std::strcmp(name, OVR_EXTENSION_INPUT_WINDOW_V1) == 0) {
    static const ovr_input_window_v1 window{1, &declareInputWindow};
    clear_err();
    *table = &window;
    return {OVRTX_API_SUCCESS};
  }
  if (std::strcmp(name, OVR_EXTENSION_INPUT_WINDOW_V2) == 0) {
    static const ovr_input_window_v2 window{2, &declareInputWindowFlags};
    clear_err();
    *table = &window;
    return {OVRTX_API_SUCCESS};
  }
  const auto backend = ovr::defaultBackend();
#if defined(__linux__)
  if (backend == ovr::BackendKind::Vulkan &&
      std::strcmp(name, OVR_EXTENSION_VULKAN_OUTPUT_V1) == 0) {
    static const ovr_vulkan_output_extension_v1 api{1, &acquireVulkanOutput, &releaseVulkanOutput};
    clear_err(); *table = &api; return {OVRTX_API_SUCCESS};
  }
  // Any backend whose color storage exports DMA-BUF images; acquire fails,
  // without a lease, for storage that cannot.
  if (std::strcmp(name, OVR_EXTENSION_DMA_BUF_OUTPUT_V1) == 0) {
    static const ovr_dma_buf_output_extension_v1 api{
        1, &setDmaBufOutput, &acquireDmaBufOutput, &releaseDmaBufOutput};
    clear_err(); *table = &api; return {OVRTX_API_SUCCESS};
  }
  if (std::strcmp(name, OVR_EXTENSION_DMA_BUF_OUTPUT_V2) == 0) {
    static const ovr_dma_buf_output_extension_v2 api{
        2, &setDmaBufOutput, &acquireDmaBufOutput, &releaseDmaBufOutput,
        &copyDmaBufOutputToHost, &acquireDmaBufOutputDeferred,
        &waitDmaBufOutput, &abandonDmaBufOutput};
    clear_err(); *table = &api; return {OVRTX_API_SUCCESS};
  }
#endif
  if (std::strcmp(name, OVR_EXTENSION_PROVIDER_V1) == 0 ||
      (backend == ovr::BackendKind::Vulkan && std::strcmp(name, "ovrtx.vulkan.provider") == 0) ||
      (backend == ovr::BackendKind::Metal && std::strcmp(name, "ovrtx.metal.provider") == 0) ||
      (backend == ovr::BackendKind::WebGPU && std::strcmp(name, "ovrtx.webgpu.provider") == 0)) {
    static const ovr_provider_identity_v1 identity{1, ovr::backendName(backend)};
    clear_err();
    *table = &identity;
    return {OVRTX_API_SUCCESS};
  }
  if (backend == ovr::BackendKind::Vulkan && std::strcmp(name, OVR_EXTENSION_MESH_EDGES_V1) == 0) {
    static const ovr_mesh_edges_extension_v1 settings{1, &set_mesh_edges, &get_mesh_edges};
    clear_err(); *table=&settings; return {OVRTX_API_SUCCESS};
  }
  if (backend == ovr::BackendKind::Vulkan && std::strcmp(name, OVR_EXTENSION_WIREFRAME_V1) == 0) {
    static const ovr_wireframe_extension_v1 settings{1, &set_wireframe, &get_wireframe};
    clear_err(); *table=&settings; return {OVRTX_API_SUCCESS};
  }
  if (backend == ovr::BackendKind::Vulkan && std::strcmp(name, OVR_EXTENSION_DEBUG_LINES_V1) == 0) {
    static const ovr_debug_lines_extension_v1 lines{1, &set_debug_lines, &get_debug_line_count};
    clear_err();
    *table = &lines;
    return {OVRTX_API_SUCCESS};
  }
  if (std::strcmp(name, OVR_EXTENSION_RENDER_SETTINGS_V1) == 0) {
    static const ovr_render_settings_extension_v1 settings{1, &set_render_settings, &get_render_settings};
    clear_err();
    *table = &settings;
    return {OVRTX_API_SUCCESS};
  }
  if (std::strcmp(name, OVR_EXTENSION_RENDER_SETTINGS_V2) == 0) {
    static const ovr_render_settings_extension_v2 settings{2, &set_render_settings_v2, &get_render_settings_v2};
    clear_err();
    *table = &settings;
    return {OVRTX_API_SUCCESS};
  }
  if (std::strcmp(name, OVR_EXTENSION_DISPLAY_TRANSFER_V1) == 0) {
    static const ovr_display_transfer_extension_v1 settings{1, &set_display_transfer, &get_display_transfer};
    clear_err();
    *table = &settings;
    return {OVRTX_API_SUCCESS};
  }
  if (std::strcmp(name, OVR_EXTENSION_TRANSFORM_PRECISION_V1) == 0) {
    static const ovr_transform_precision_extension_v1 settings{1, &set_transform_precision, &get_transform_precision};
    clear_err();
    *table = &settings;
    return {OVRTX_API_SUCCESS};
  }
  if (std::strcmp(name, OVR_EXTENSION_SCREEN_REFLECTIONS_V1) == 0) {
    static const ovr_screen_reflections_extension_v1 settings{1, &set_screen_reflections, &get_screen_reflections};
    clear_err();
    *table = &settings;
    return {OVRTX_API_SUCCESS};
  }
  if (std::strcmp(name, OVR_EXTENSION_INDIRECT_LIGHTING_V1) == 0) {
    static const ovr_indirect_lighting_extension_v1 settings{1, &set_indirect_lighting, &get_indirect_lighting};
    clear_err();
    *table = &settings;
    return {OVRTX_API_SUCCESS};
  }
  if (std::strcmp(name, OVR_EXTENSION_AREA_SHADOWS_V1) == 0) {
    static const ovr_area_shadows_extension_v1 settings{1, &set_area_shadows, &get_area_shadows};
    clear_err();*table=&settings;return {OVRTX_API_SUCCESS};
  }
  if (std::strcmp(name, OVR_EXTENSION_AREA_SHADOWS_V2) == 0) {
    static const ovr_area_shadows_extension_v2 settings{2, &set_area_shadows_v2, &get_area_shadows_v2};
    clear_err();*table=&settings;return {OVRTX_API_SUCCESS};
  }
  if (std::strcmp(name, OVR_EXTENSION_FILTERABLE_AREA_SHADOWS_V1) == 0) {
    static const ovr_filterable_area_shadows_extension_v1 settings{1,&set_filterable_area_shadows,&get_filterable_area_shadows};
    clear_err();*table=&settings;return {OVRTX_API_SUCCESS};
  }
  if (std::strcmp(name, OVR_EXTENSION_GI_VISIBILITY_REUSE_V1) == 0) {
    static const ovr_gi_visibility_reuse_extension_v1 settings{1,&set_gi_visibility_reuse,&get_gi_visibility_reuse};
    clear_err();*table=&settings;return {OVRTX_API_SUCCESS};
  }
  if (std::strcmp(name, OVR_EXTENSION_AO_SETTINGS_V1) == 0 ||
      (backend == ovr::BackendKind::Vulkan &&
       std::strcmp(name, OVR_EXTENSION_VULKAN_AO_SETTINGS_V1) == 0)) {
    static const ovr_ao_settings_v1 settings{
        1, &ovrtx_ovgl_set_ao_settings, &ovrtx_ovgl_get_ao_settings};
    clear_err();
    *table = &settings;
    return {OVRTX_API_SUCCESS};
  }
  if (std::strcmp(name, "ovrtx.gl.provider") == 0) {
    set_err("This provider uses a raster backend");
    return {OVRTX_API_ERROR};
  }
  if (std::strcmp(name, OVRTX_EXTENSION_PYTHON_DLPACK_V1) == 0) {
    clear_err();
    *table = getPythonDLPackExtensionV1();
    return {OVRTX_API_SUCCESS};
  }
  // Tables the renderer itself offers, such as its own settings. The lookup
  // must not let an exception cross the C ABI.
  return guard_c_api("ovrtx_query_extension", ovrtx_result_t{OVRTX_API_ERROR},
      [&]() -> ovrtx_result_t {
        if (const void* renderer_table = ovr_renderer_extension(name)) {
          clear_err();
          *table = renderer_table;
          return {OVRTX_API_SUCCESS};
        }
        return provider_query_extension(name, table);
      });
}

