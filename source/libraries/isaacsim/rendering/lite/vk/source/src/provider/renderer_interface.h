// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once

// Internal scene/renderer boundary. These names are retained while callers
// migrate from the old GL adapter; none are part of the exported OVRTX ABI.
#include <ovstage/ovstage.h>
#include <ovx/types.h>
#include <cstddef>
#include <cstdint>

extern "C" {

struct ovgl_renderer;
using ovgl_renderer_t = ovgl_renderer;
struct ovr_backend_preparation;

// Caller-serialized scoped preparation. The job owns only backend options,
// never scene/stage data. Rendering consumes it; release joins unused work.
// The renderer must outlive the returned preparation.
ovr_backend_preparation* ovr_prepare_backend(ovgl_renderer_t*, int width, int height) noexcept;
bool ovr_needs_backend_preparation(const ovgl_renderer_t*) noexcept;
bool ovr_backend_preparation_matches(const ovr_backend_preparation*, int width, int height) noexcept;
void ovr_release_backend_preparation(ovr_backend_preparation*) noexcept;

struct ovgl_result_t { int32_t status; };
struct ovgl_renderer_desc_t {
    int gpu_device_id;
    int samples_per_pixel;
    int max_bounces;
    const char* name;
};
struct ovgl_camera_t {
    double eye[3];
    double target[3];
    double up[3];
    double fov_y_rad;
    int image_width;
    int image_height;
};
enum ovgl_projection_type_t {
    OVGL_PROJECTION_PERSPECTIVE = 0,
    OVGL_PROJECTION_ORTHOGRAPHIC = 1,
};
struct ovgl_projection_t {
    int32_t type;
    double vertical_scale;
    double clipping_near;
    double clipping_far;
    // Lens shift in NDC units (USD apertureOffset / aperture * 2): the view
    // window moves toward +x/+y, so the image content moves the other way.
    double offset_x;
    double offset_y;
};
struct ovgl_stats_t {
    size_t mesh_count;
    size_t triangle_count;
    ovstage_ordinal_t last_render_ordinal;
    uint64_t last_structure_gen;
    int32_t bounds_valid;
    int32_t up_axis;
    float bounds_min[3];
    float bounds_max[3];
};
struct ovgl_pick_result_t {
    int32_t hit;
    double world_pos[3];
    double distance;
    char path[1024];
};
struct ovgl_point_cloud_t {
    const void* data;
    uint32_t count;
    uint32_t stride;
    uint32_t position_offset;
    int32_t intensity_offset;
    double xform[16];
    float point_size;
    float intensity_min;
    float intensity_max;
};

ovx_string_t ovgl_get_last_error();
ovgl_result_t ovgl_create_renderer(const ovgl_renderer_desc_t*, ovgl_renderer_t**);
ovgl_result_t ovgl_destroy_renderer(ovgl_renderer_t*);
ovgl_result_t ovgl_attach_ovstage(ovgl_renderer_t*, ovstage_instance_t*);
ovgl_result_t ovgl_set_camera(ovgl_renderer_t*, const ovgl_camera_t*);
ovgl_result_t ovgl_set_projection(ovgl_renderer_t*, const ovgl_projection_t*);
ovgl_result_t ovgl_render_frame(ovgl_renderer_t*, ovstage_ordinal_t, void*, int, int);
ovgl_result_t ovgl_refresh_transforms(ovgl_renderer_t*, ovstage_ordinal_t);
ovgl_result_t ovgl_refresh_mesh_transforms(ovgl_renderer_t*, ovstage_ordinal_t);
ovgl_result_t ovgl_refresh_materials(ovgl_renderer_t*, ovstage_ordinal_t);
// True when path is a light or dome of the built scene. Their inputs:* edits are
// re-read by the targeted light refresh and need no material re-resolution.
bool ovgl_is_scene_light(ovgl_renderer_t*, const char* path);
int32_t ovgl_get_mesh_count(ovgl_renderer_t*);
ovgl_result_t ovgl_get_stats(ovgl_renderer_t*, ovgl_stats_t*);
ovgl_result_t ovgl_pick(ovgl_renderer_t*, double, double, ovgl_pick_result_t*);
ovgl_result_t ovgl_pick_rect_gpu(ovgl_renderer_t*, double, double, double, double,
                                 const ovgl_pick_result_t**, size_t*);
ovgl_result_t ovgl_set_ao_settings(ovgl_renderer_t*, int, float, float, float, float);
ovgl_result_t ovgl_get_ao_settings(ovgl_renderer_t*, int*, float*, float*, float*, float*);
ovgl_result_t ovgl_set_depth_capture(ovgl_renderer_t*, int);
ovgl_result_t ovgl_get_depth_view(ovgl_renderer_t*, const float**, int*, int*);
ovgl_result_t ovgl_set_point_cloud(ovgl_renderer_t*, int32_t, const ovgl_point_cloud_t*);
ovgl_result_t ovgl_set_point_cloud_visible(ovgl_renderer_t*, int32_t, int);
ovgl_result_t ovgl_clear_point_clouds(ovgl_renderer_t*);
// Called on the render thread; preparation stays pending through publication.
// Pending materials or a provisional pipeline in the last submitted frame.
bool ovr_materials_pending(const ovgl_renderer_t*);
// An OVRTX extension table this renderer offers beyond the provider's own,
// such as its settings, or null. Its functions receive the ovrtx_renderer_t.
// ovrtx_query_extension asks only for names the provider does not offer, so a
// renderer cannot replace a provider table. The table must stay valid until the
// library unloads. The default (renderer_extension.cpp) offers none; a renderer
// that replaces renderer_adapter.cpp in the provider's sources and offers
// tables replaces renderer_extension.cpp too.
const void* ovr_renderer_extension(const char* name);

} // extern "C"
