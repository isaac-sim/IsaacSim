// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
// Private C boundary between the OVRTX entry points and stage/render coordination.
#include <stddef.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
int be_register_schema_paths(const char* const* paths, size_t count);
typedef struct be_ctx be_ctx;
be_ctx* be_create(const char* name);
int     be_destroy(be_ctx* be);
struct ovgl_renderer;
struct ovgl_renderer* be_get_ovgl_renderer(be_ctx* be);
int be_reset_stage(be_ctx* be);
int be_reset_sensor_history(be_ctx* be);
void be_commit_sensor_history(be_ctx* be);
void be_discard_sensor_history(be_ctx* be);
int be_prim_has_attr(be_ctx* be, const char* path, const char* attr);
int be_prim_exists(be_ctx* be, const char* path);
int be_usd_open_file(be_ctx* be, const char* path, char* err, size_t errlen);
int be_usd_open_string(be_ctx* be, const char* usda, char* err, size_t errlen);
int be_usd_add_ref_file(be_ctx* be, const char* file, const char* prefix,
                        unsigned long long* out_handle, char* err, size_t errlen);
int be_usd_add_ref_string(be_ctx* be, const char* usda, const char* prefix,
                          unsigned long long* out_handle, char* err, size_t errlen);
int be_usd_remove_ref(be_ctx* be, unsigned long long handle, char* err, size_t errlen);
int be_usd_apply_time(be_ctx* be, double time_seconds, char* err, size_t errlen);
int be_clone(be_ctx* be, const char* src, const char* const* targets, size_t n,
             char* err, size_t errlen);
int be_set_prim_type(be_ctx* be, const char* path, const char* type);
int be_write_array(be_ctx* be, const char* path, const char* attr,
                   const uint8_t* bytes, size_t nbytes);
int be_write_typed(be_ctx* be, const char* path, const char* attr,
                   const uint8_t* bytes, size_t nbytes,
                   uint8_t dtype_code, uint8_t dtype_bits, uint16_t dtype_lanes,
                   int is_array, int be_semantic );
int be_set_local_xform(be_ctx* be, const char* path, const double m16[16]);
int be_write_bool(be_ctx* be, const char* path, const char* attr, int value);
int be_read_array(be_ctx* be, const char* path, const char* attr,
                  uint8_t* out, size_t* inout_nbytes);
int be_attr_type(be_ctx* be, const char* path, const char* attr,
                 uint8_t* out_dtype_code, uint8_t* out_dtype_bits,
                 uint16_t* out_dtype_lanes, int* out_is_array, int* out_semantic);
int be_set_camera(be_ctx* be, const double eye[3], const double target[3],
                  const double up[3], double fov_y_rad, int width, int height);
int be_set_ao_settings(be_ctx* be, int enabled, float radius, float bias,
                       float intensity, float strength);
int be_get_ao_settings(be_ctx* be, int* enabled, float* radius, float* bias,
                       float* intensity, float* strength);
int be_set_point_cloud(be_ctx* be, int32_t slot, const void* data,
                       uint32_t count, uint32_t stride, uint32_t position_offset,
                       int32_t intensity_offset, const double xform[16],
                       float point_size, float intensity_min, float intensity_max);
int be_set_point_cloud_visible(be_ctx* be, int32_t slot, int visible);
int be_clear_point_clouds(be_ctx* be);
// The instance must come from the released OVStage 0.4 library (its shared or
// static loader, including the ovstage Python wheel). One whose data-plane
// vtable is wrapped, interposed or owned by another module is refused with
// "does not come from the released OVStage 0.4 runtime" before any call
// through it.
int be_attach_external_stage(be_ctx* be, void* external_instance,
                             char* err, size_t errlen);
int be_detach_external_stage(be_ctx* be);
int be_has_external_stage(be_ctx* be);
// OVStage ordinals are signed: a stage starts sealed through INT64_MIN and
// accepts negative and zero ordinals, so floors compare as int64_t.
int be_external_write_floor(be_ctx* be, int64_t* out_floor);
// Whether the attached stage's write floor has committed `ordinal`.
static inline int be_ordinal_committed(int64_t ordinal, int64_t floor) { return ordinal <= floor; }
int be_update_external_stage(be_ctx* be, int64_t ordinal,
                             char* err, size_t errlen);
int be_step_attached(be_ctx* be, int64_t ordinal,
                     const char* const* render_product_paths, size_t num_products,
                     double step_start, double step_end,
                     char* err, size_t errlen);
int be_step_products(be_ctx* be, const char* const* render_product_paths,
                     size_t num_products, double step_start, double step_end,
                     char* err, size_t errlen);
int be_stage_has_render_product(be_ctx* be, const char* path);
#define BE_VAR_FMT_RGBA8 0
#define BE_VAR_FMT_F32_DEPTH 1
int be_attached_product_count(be_ctx* be, size_t* out_count);
int be_attached_product_path(be_ctx* be, size_t product_index, const char** out_path);
int be_materials_pending(be_ctx* be);
int be_attached_product_converged(be_ctx* be, size_t product_index, int* out_converged);
int be_attached_product_frame_time(be_ctx* be, size_t product_index,
                                   double* out_start_time,
                                   double* out_end_time);
int be_attached_product_var_count(be_ctx* be, size_t product_index, size_t* out_count);
int be_attached_product_var(be_ctx* be, size_t product_index, size_t var_index,
                            const char** out_name, const uint8_t** out_data,
                            size_t* out_nbytes, int* out_width, int* out_height);
int be_attached_product_var_format(be_ctx* be, size_t product_index,
                                   size_t var_index, int* out_format);
int be_acquire_attached_product_var(
    be_ctx* be, size_t product_index, size_t var_index, void** out_owner,
    const char** out_render_var_path, const char** out_source_name,
    const char** out_source_type, const uint8_t** out_data, size_t* out_nbytes,
    int* out_width, int* out_height, int* out_format);
#define BE_SEM_NONE 0
#define BE_SEM_TOKEN_ID 1
#define BE_SEM_PATH_ID 2
#define BE_SEM_CONNECTION_ID 3
#define BE_SEM_MATRIX 4
#define BE_SEM_STRING_BYTES 5
#define BE_SEM_ASSET 6
#define BE_SEM_PATH_EXPRESSION_ID 7
#define BE_SEM_POINT 8
#define BE_SEM_VECTOR 9
#define BE_SEM_NORMAL 10
#define BE_SEM_COLOR 11
#define BE_SEM_QUATERNION 12
#define BE_SEM_TEXTURE_COORDINATE 13
#define BE_SEM_TIME_CODE 14
#define BE_SEM_FRAME 15
int be_scene_snapshot(be_ctx* be, unsigned long long* out_snapshot,
                      char* err, size_t errlen);
int be_snapshot_prim_count(be_ctx* be, unsigned long long snapshot, size_t* out_count);
int be_snapshot_prim(be_ctx* be, unsigned long long snapshot, size_t prim_index,
                     const char** out_path, const char** out_type);
int be_snapshot_attr_count(be_ctx* be, unsigned long long snapshot, size_t prim_index,
                           size_t* out_count);
int be_snapshot_attr(be_ctx* be, unsigned long long snapshot, size_t prim_index,
                     size_t attr_index, const char** out_name,
                     uint8_t* out_dtype_code, uint8_t* out_dtype_bits,
                     uint16_t* out_dtype_lanes, int* out_is_array, int* out_semantic);
int be_snapshot_release(be_ctx* be, unsigned long long snapshot);
int be_get_path_dictionary(be_ctx* be, void** out_instance);
int be_set_selection_config(be_ctx* be, int outline_enabled, int outline_width,
                            int fill_mode);
int be_set_selection_groups(be_ctx* be, const char* const* paths,
                            const uint8_t* group_ids, size_t n);
int be_set_selection_style(be_ctx* be, uint8_t group_id,
                           const float outline_rgba[4], const float fill_rgba[4]);
int be_set_pickable(be_ctx* be, const char* const* paths, const int* pickable,
                    size_t n);
int be_enqueue_pick(be_ctx* be, const char* product_path,
                    float left, float top, float right, float bottom);
int be_pick_result(be_ctx* be, size_t product_index, int* out_has_pick,
                   size_t* out_hit_count);
int be_pick_hit(be_ctx* be, size_t product_index, size_t hit_index,
                const char** out_path, double out_world_pos[3]);
int be_pick_rect(be_ctx* be, float left, float top, float right, float bottom,
                 const char** out_paths, double* out_world_pos ,
                 size_t* inout_hits);
int be_step(be_ctx* be, char* err, size_t errlen);
// The pixels stay valid only until the next be_step() or stage reset, which
// may free or reuse them; be_acquire_output() keeps a frame alive.
int be_map_output(be_ctx* be, const uint8_t** out_rgba, int* width, int* height);
int be_acquire_output(be_ctx* be, void** out_owner,
                      const uint8_t** out_rgba, size_t* out_nbytes,
                      int* width, int* height);
void be_release_frame(void* owner);
int be_set_log_level(const char* level);
typedef void (*be_log_forward_fn)(void* user, int severity,
                                  const char* channel, const char* line);
int be_set_log_forwarder(be_log_forward_fn fn, void* user);
const char* be_last_error(void);
#ifdef __cplusplus
}
#endif
