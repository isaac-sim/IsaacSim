// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <ovrtx/ovrtx_types.h>

#define OVR_EXTENSION_PROVIDER_V1 "ovrtx.raster.provider"
#define OVR_EXTENSION_DEFERRED_RESULTS_V1 "ovrtx.raster.deferred_results.v1"
// Fetch borrowed frame metadata without waiting for GPU output production.
// SUCCESS means handles/metadata are available, not that pixels may be read.
// The owning step result and all strings/pointers follow the ordinary
// ovrtx_fetch_results / ovrtx_destroy_results lifetime. Normal output mapping
// still waits for production; a deferred native lease must explicitly wait
// before import/read and remain alive until consumer GPU use has finished.
// No output mode or standard fetch/map semantics change by querying this table.
typedef struct ovr_deferred_results_extension_v1 {
  uint32_t version;
  ovrtx_result_t (*fetch_metadata)(ovrtx_renderer_t*, ovrtx_step_result_handle_t,
      ovrtx_timeout_t, ovrtx_render_product_set_outputs_t*);
} ovr_deferred_results_extension_v1;

#define OVR_EXTENSION_VULKAN_OUTPUT_V1 "ovrtx.raster.vulkan_output.v1"
#define OVR_EXTENSION_DMA_BUF_OUTPUT_V1 "ovrtx.raster.dma_buf_output.v1"
#define OVR_EXTENSION_DMA_BUF_OUTPUT_V2 "ovrtx.raster.dma_buf_output.v2"
// Linux native-pixmap output for local presentation, offered for every
// backend. Enable before submitting the frame to request a DMA-BUF allocation;
// disabling clears the request for later submissions (on Vulkan, they return
// to OPAQUE_FD GPU output for CUDA/Vulkan consumers) and does not change
// outputs already retained. Whether acquire succeeds depends on the output's
// storage, not on the mode. A lease owns the allocation across result and
// renderer destruction. fd is BORROWED; duplicate it before transferring
// ownership to another process. The producer has completed its GPU writes
// before a synchronous acquire returns (Vulkan also releases queue ownership
// to EXTERNAL); a synchronous acquire that times out returns no lease. Acquire
// fails without a lease, fd = -1, for an output whose storage cannot export a
// DMA-BUF image or exports no descriptor. The consumer must finish all GPU
// reads before release. Pixels are top-down RGBA8, exposed as
// DRM_FORMAT_ABGR8888 on little-endian Linux. Import using the returned DRM
// modifier and row pitch (one plane, offset zero); tiled allocations cannot be
// read as linear bytes. copy_to_host supplies packed RGBA8 independently of
// the native image layout. The caller serializes set_enabled and acquire with
// the renderer's other calls; release, abandon, wait and copy_to_host may run
// on any thread (storage that exports DMA-BUF images supports this, see
// ovr/interop/dma_buf.h), but GPU reads of the exported image must finish
// before copy_to_host. Release each lease exactly once, after its other calls
// return; release accepts null.
typedef struct ovr_dma_buf_output_v1 {
  void* lease;
  int32_t fd;
  uint32_t width, height, row_pitch_bytes, drm_format;
  uint64_t modifier, allocation_bytes;
  uint8_t device_uuid[16];
} ovr_dma_buf_output_v1;

typedef struct ovr_dma_buf_output_extension_v1 {
  uint32_t version;
  ovrtx_result_t (*set_enabled)(ovrtx_renderer_t*, int enabled);
  ovrtx_result_t (*acquire)(ovrtx_renderer_t*, ovrtx_render_var_output_handle_t,
                            ovrtx_timeout_t, ovr_dma_buf_output_v1*);
  void (*release)(void* lease);
} ovr_dma_buf_output_extension_v1;

// V2 extends V1 with an on-demand host copy from the retained allocation.
// This permits native presentation without eager CPU mapping during OVRTX
// step; host consumers can still request pixels after result release.
typedef struct ovr_dma_buf_output_extension_v2 {
  uint32_t version;
  ovrtx_result_t (*set_enabled)(ovrtx_renderer_t*, int enabled);
  ovrtx_result_t (*acquire)(ovrtx_renderer_t*, ovrtx_render_var_output_handle_t,
                            ovrtx_timeout_t, ovr_dma_buf_output_v1*);
  void (*release)(void* lease);
  ovrtx_result_t (*copy_to_host)(void* lease, uint8_t* destination,
                                 uint64_t destination_bytes);
  // Acquire before production completes, then wait from the presentation
  // thread before importing or reading. A timeout retains the lease.
  ovrtx_result_t (*acquire_deferred)(ovrtx_renderer_t*,
      ovrtx_render_var_output_handle_t, ovr_dma_buf_output_v1*);
  ovrtx_result_t (*wait)(void* lease, ovrtx_timeout_t);
  // Mark this allocation non-recyclable if an importer disappears without a
  // GPU-completion acknowledgement. Call release afterward as usual.
  ovrtx_result_t (*abandon)(void* lease);
} ovr_dma_buf_output_extension_v2;

// Linux Vulkan OPAQUE_FD buffer export, packed top-down RGBA8 UNORM.
// The producer has completed and released queue ownership to EXTERNAL before
// export returns. Import on the matching device UUID, with a dedicated buffer
// allocation using allocation_bytes and memory_type_index, offset zero, and
// STORAGE_BUFFER | TRANSFER_SRC | TRANSFER_DST usage. Acquire from EXTERNAL before reading; release back to EXTERNAL and
// finish all consumer GPU work before releasing the lease. No CPU pixel copy.
// fd is BORROWED from lease: duplicate it before an API that consumes an FD.
// A lease survives result release, stage replacement and renderer destruction;
// the provider library must remain loaded until every lease is released.
// Do not concurrently access this allocation through other output mappings.
typedef struct ovr_vulkan_output_v1 {
  void* lease;
  int32_t fd;
  uint32_t width, height, row_pitch_bytes, memory_type_index;
  uint64_t allocation_bytes, pixel_bytes;
  uint8_t device_uuid[16];
} ovr_vulkan_output_v1;

typedef struct ovr_vulkan_output_extension_v1 {
  uint32_t version;
  // Caller-serialized with renderer APIs. Timeout/error returns no lease,
  // fd=-1. Unsupported formats or unavailable external memory return error.
  ovrtx_result_t (*acquire)(ovrtx_renderer_t*, ovrtx_render_var_output_handle_t,
                          ovrtx_timeout_t, ovr_vulkan_output_v1*);
  // Exactly once per acquired lease, after imports and GPU reads are finished.
  // May run on another thread. Null is accepted.
  void (*release)(void* lease);
} ovr_vulkan_output_extension_v1;
#define OVR_EXTENSION_AO_SETTINGS_V1 "ovrtx.raster.ao.v1"
// Compatibility name accepted by the Vulkan provider.
#define OVR_EXTENSION_VULKAN_AO_SETTINGS_V1 "ovrtx.vulkan.ao.v1"

typedef struct ovr_provider_identity_v1 {
  uint32_t version; // 1
  // The backend's name, such as "vulkan" or "metal"; a library that supplies
  // its own backend names it. Valid until library unload.
  const char* backend;
} ovr_provider_identity_v1;

// Query via ovrtx_query_extension. The immutable table lives until library unload.
// Calls follow the renderer's existing caller-serialization requirement and may
// be used in attached or legacy mode. Settings apply to the next rendered frame.
typedef struct ovr_ao_settings_v1 {
  uint32_t version; // 1
  // enabled < 0 preserves its value; nonnegative enables/disables by truthiness.
  // Negative or non-finite floats preserve the existing value. Other values
  // clamp: radius [1e-4,1e4], bias [0,1], intensity [0,8], strength [0,1].
  ovrtx_result_t (*set)(ovrtx_renderer_t *, int enabled, float radius, float bias,
                       float intensity, float strength);
  // Any output pointer may be null. A null renderer returns an API error.
  ovrtx_result_t (*get)(ovrtx_renderer_t *, int *enabled, float *radius, float *bias,
                       float *intensity, float *strength);
} ovr_ao_settings_v1;

#define OVR_EXTENSION_RENDER_SETTINGS_V1 "ovrtx.raster.render_settings.v1"
#define OVR_SHADING_LIT 0
#define OVR_SHADING_UNLIT 1
#define OVR_SHADING_DIFFUSE 2
#define OVR_SHADING_FLAT_DIFFUSE 3
typedef struct ovr_render_settings_v1 {
  uint32_t shading_mode; // OVR_SHADING_* above.
  uint32_t global_illumination; // 0/1: indirect diffuse and ambient.
  uint32_t shadows; // 0/1: direct and environment visibility.
  uint32_t reflections; // 0/1: environment specular, clearcoat, configured SSR.
} ovr_render_settings_v1;
// Caller-serialized, per renderer. Full, atomic replacement; invalid/null
// arguments return an API error without changing settings. Applies on the next
// frame, including one with no stage edits. Diffuse/unlit override effects but
// retain the configured switches, so switching back to Lit restores them.
typedef struct ovr_render_settings_extension_v1 {
  uint32_t version; // 1; immutable table lives until library unload.
  ovrtx_result_t (*set)(ovrtx_renderer_t *, const ovr_render_settings_v1 *);
  ovrtx_result_t (*get)(ovrtx_renderer_t *, ovr_render_settings_v1 *);
} ovr_render_settings_extension_v1;

#define OVR_EXTENSION_RENDER_SETTINGS_V2 "ovrtx.raster.render_settings.v2"
typedef struct ovr_render_settings_v2 {
  ovr_render_settings_v1 base;
  uint32_t screen_space_reflections; // 0/1; evaluation only, with resources selected before first render.
} ovr_render_settings_v2;
typedef struct ovr_render_settings_extension_v2 {
  uint32_t version; // 2; immutable table lives until library unload.
  ovrtx_result_t (*set)(ovrtx_renderer_t *, const ovr_render_settings_v2 *);
  ovrtx_result_t (*get)(ovrtx_renderer_t *, ovr_render_settings_v2 *);
} ovr_render_settings_extension_v2;

#define OVR_EXTENSION_DISPLAY_TRANSFER_V1 "ovrtx.raster.display_transfer.v1"
#define OVR_TONE_CURVE_ACES 0 // Fitted filmic curve (default).
#define OVR_TONE_CURVE_NONE 1 // Clamp to [0,1]: color output is linear in exposed radiance below 1.
typedef struct ovr_display_transfer_v1 {
  // OVR_TONE_CURVE_* above, applied to lit radiance after camera exposure and
  // before the sRGB (or configured exponent) encoding of LdrColor/LdrColorSD.
  // NONE makes the encoded color comparable with linear references such as
  // RTX HdrColor under the same exposure and a clamp-and-encode display.
  uint32_t tone_curve;
} ovr_display_transfer_v1;
// Caller-serialized, per renderer, independent of render_settings; applies on
// the next frame. Invalid/null arguments return an API error without changing
// the configured value.
typedef struct ovr_display_transfer_extension_v1 {
  uint32_t version; // 1; immutable table lives until library unload.
  ovrtx_result_t (*set)(ovrtx_renderer_t *, const ovr_display_transfer_v1 *);
  ovrtx_result_t (*get)(ovrtx_renderer_t *, ovr_display_transfer_v1 *);
} ovr_display_transfer_extension_v1;

#define OVR_EXTENSION_TRANSFORM_PRECISION_V1 "ovrtx.raster.transform_precision.v1"
typedef struct ovr_transform_precision_v1 {
  // 0/1; default 0. Enable the geometry-relative position-error limit for
  // GPU-composed Vulkan transforms. Structural, finite/range and winding
  // checks remain mandatory in both modes. CPU world queries are unchanged;
  // the current Metal transform path is unaffected.
  uint32_t strict;
} ovr_transform_precision_v1;
// Caller-serialized, per renderer; applies on the next submission even without
// stage edits. Independent of shading/effect settings. Invalid/null arguments
// return an API error without changing the configured value.
typedef struct ovr_transform_precision_extension_v1 {
  uint32_t version; // 1; immutable table lives until library unload.
  ovrtx_result_t (*set)(ovrtx_renderer_t *, const ovr_transform_precision_v1 *);
  ovrtx_result_t (*get)(ovrtx_renderer_t *, ovr_transform_precision_v1 *);
} ovr_transform_precision_extension_v1;

#define OVR_EXTENSION_INDIRECT_LIGHTING_V1 "ovrtx.raster.indirect_lighting.v1"
#define OVR_INDIRECT_ENVIRONMENT 0
#define OVR_INDIRECT_SCENE_PROBES 1
#define OVR_INDIRECT_SCENE_PROBES_FAST 2
typedef struct ovr_indirect_lighting_v1 {
  uint32_t mode; // OVR_INDIRECT_*; scene probes currently require Vulkan 1x.
  uint32_t probe_axis;    // 4..32, limits longest grid axis.
  uint32_t probe_updates; // 1..probe_axis^3 fresh updates per frame.
} ovr_indirect_lighting_v1;
// Caller-serialized, per renderer. Mode/axis must be selected before the first
// native render. Thereafter only probe_updates may change, preserving history.
// The render-settings GI switch still enables/disables work at runtime.
// Invalid or unsupported settings fail without altering the previous record.
typedef struct ovr_indirect_lighting_extension_v1 {
  uint32_t version; // 1
  ovrtx_result_t (*set)(ovrtx_renderer_t *, const ovr_indirect_lighting_v1 *);
  ovrtx_result_t (*get)(ovrtx_renderer_t *, ovr_indirect_lighting_v1 *);
} ovr_indirect_lighting_extension_v1;

#define OVR_EXTENSION_SCREEN_REFLECTIONS_V1 "ovrtx.raster.screen_reflections.v1"
typedef struct ovr_screen_reflections_v1 {
  uint32_t enabled; // 0/1; optional opaque screen reflections, Vulkan 1x.
} ovr_screen_reflections_v1;
// Select before the first native render, including depth-only. This chooses
// resources/pipelines; existing render-settings reflections control runtime
// work. Caller-serialized and per renderer. Invalid/unsupported/late changes
// fail without altering the record. Setting the unchanged value is allowed.
typedef struct ovr_screen_reflections_extension_v1 {
  uint32_t version; // 1
  ovrtx_result_t (*set)(ovrtx_renderer_t *, const ovr_screen_reflections_v1 *);
  ovrtx_result_t (*get)(ovrtx_renderer_t *, ovr_screen_reflections_v1 *);
} ovr_screen_reflections_extension_v1;

#define OVR_EXTENSION_AREA_SHADOWS_V1 "ovrtx.raster.area_shadows.v1"
#define OVR_AREA_SHADOW_RASTER 0
#define OVR_AREA_SHADOW_RETAINED_EXPERIMENTAL 1
typedef struct ovr_area_shadows_v1 {
  uint32_t mode; // OVR_AREA_SHADOW_*; retained candidate currently Vulkan 1x.
  uint32_t entries; // Power of two, 64..2^20; device storage limits also apply.
  uint32_t samples_per_patch; // 1..4096.
  uint32_t samples_per_update; // 1..64, at most samples_per_patch.
  uint32_t fresh_connections; // 1..entries*samples_per_patch, hard budget/frame.
  float patch_size; // Finite positive world units.
} ovr_area_shadows_v1;
// Select resources before first native render. Thereafter only fresh_connections
// may change, preserving retained history. Caller-serialized, with pending native
// steps completed before changing settings. Runtime render-settings shadows still
// enable/disable work. Invalid/unsupported/late resource edits preserve the record.
// Retained is experimental: application quality and iGPU cost are unqualified.
typedef struct ovr_area_shadows_extension_v1 {
  uint32_t version; // 1
  ovrtx_result_t (*set)(ovrtx_renderer_t *, const ovr_area_shadows_v1 *);
  ovrtx_result_t (*get)(ovrtx_renderer_t *, ovr_area_shadows_v1 *);
} ovr_area_shadows_extension_v1;

#define OVR_EXTENSION_AREA_SHADOWS_V2 "ovrtx.raster.area_shadows.v2"
typedef struct ovr_area_shadows_v2 {
  ovr_area_shadows_v1 resources;
  // 0..0.25, finite. Zero requires complete nodes. Bounds uncertainty in the
  // retained discrete diffuse estimate, not display/reference image error.
  float max_visibility_uncertainty;
} ovr_area_shadows_v2;
// Same resource and caller-serialization rules as v1. Fresh budget and
// uncertainty may change at runtime without resetting history. V1 set requests
// strict reconstruction; v1 get remains the unchanged 24-byte ABI.
typedef struct ovr_area_shadows_extension_v2 {
  uint32_t version; // 2
  ovrtx_result_t (*set)(ovrtx_renderer_t *, const ovr_area_shadows_v2 *);
  ovrtx_result_t (*get)(ovrtx_renderer_t *, ovr_area_shadows_v2 *);
} ovr_area_shadows_extension_v2;

#define OVR_EXTENSION_GI_VISIBILITY_REUSE_V1 "ovrtx.raster.gi_visibility_reuse.v1"
typedef struct ovr_gi_visibility_reuse_v1 {
  uint32_t enabled; // 0/1; select resources before first native render.
  float stationary_tolerance; // [0,.01] of shortest probe spacing; default .002.
  float camera_tolerance; // [0,.01]; default .0005, with four-neighbor validation.
} ovr_gi_visibility_reuse_v1;
// Vulkan 1x SceneProbes. Complete pending native steps before editing controls.
// Tolerances may change at runtime; zero requests fresh evaluation for that
// camera state. Edits refresh receiver history, retaining scene/probe lighting.
// Invalid/unsupported/late resource changes preserve the existing settings.
typedef struct ovr_gi_visibility_reuse_extension_v1 {
  uint32_t version; // 1
  ovrtx_result_t (*set)(ovrtx_renderer_t *, const ovr_gi_visibility_reuse_v1 *);
  ovrtx_result_t (*get)(ovrtx_renderer_t *, ovr_gi_visibility_reuse_v1 *);
} ovr_gi_visibility_reuse_extension_v1;

#define OVR_EXTENSION_FILTERABLE_AREA_SHADOWS_V1 "ovrtx.raster.filterable_area_shadows.v1"
typedef struct ovr_filterable_area_shadows_v1 {
  uint32_t enabled; // 0/1. Resource selection before the first native render.
  uint32_t capture_origins; // 1 or 4. Resource selection before first render.
  float exponent; // [1,5.5]. Resource selection before first render.
  uint32_t taps; // 1 or 5. May change after completing pending native steps.
  float bleed_reduction; // [0,.9]. Runtime evaluation control.
  float softness; // [0,8]. Runtime evaluation control.
} ovr_filterable_area_shadows_v1;
// Vulkan 1x, scalar EVSM visibility for rectangular lights; no RT features.
// Existing frame/render-settings shadows enable or disable work at runtime.
// Evaluation edits refresh visibility while retaining valid light-space maps.
// Invalid, unsupported or late resource changes preserve the existing record.
typedef struct ovr_filterable_area_shadows_extension_v1 {
  uint32_t version; // 1
  ovrtx_result_t (*set)(ovrtx_renderer_t *, const ovr_filterable_area_shadows_v1 *);
  ovrtx_result_t (*get)(ovrtx_renderer_t *, ovr_filterable_area_shadows_v1 *);
} ovr_filterable_area_shadows_extension_v1;
#define OVR_EXTENSION_TRANSFORM_WINDOW_V1 "ovrtx.raster.transform_window.v1"
// Exclusive application producer contract, for the complete (after, ordinal]
// window on this renderer's attached stage: ONLY omni:xform values on existing
// prims changed. No population, topology, schema, deletion or other writes.
// IDs belong to the attached stage dictionary. Caller must complete writes and
// seal the ordinal before declaring, then call normal update/step APIs. Calls
// obey renderer caller serialization. Arrays are copied; an empty set declares
// no changes. At most one pending declaration; replacement drops the old one.
// Missing baseline, gaps, stale windows and detach fall back to normal reads.
// The caller must not allow untracked writes between declaration and step.
typedef struct ovr_transform_window_v1 {
  uint32_t version;
  ovrtx_result_t (*declare)(ovrtx_renderer_t *, uint64_t after, uint64_t ordinal,
                            const uint64_t *paths, size_t count);
} ovr_transform_window_v1;

#define OVR_EXTENSION_INPUT_WINDOW_V1 "ovrtx.raster.input_window.v1"
// Orchestrated host contract for the next attached step at exactly `ordinal`:
// `input_start` is the inclusive first ordinal of input changes since this
// renderer's host participant last published output (Isaac Sim's
// NativeActivation::inputStartOrdinal). Ordinals after the previous attached
// step and below `input_start` hold only that participant's own outputs, never
// scene inputs. Every change in [input_start, ordinal] is still read. The
// declaration currently qualifies only the producer-journal fast path.
// The provider honors only input_start == previous attached step ordinal + 2
// (one own-output ordinal, as when outputs publish at input + 1); it then never
// reads that ordinal, even while history still covers it. Other declarations
// are accepted but ignored at the step. One pending declaration; a step at any
// other ordinal, or a rejected call, discards it. Calls obey caller
// serialization.
typedef struct ovr_input_window_v1 {
  uint32_t version; // 1
  ovrtx_result_t (*declare)(ovrtx_renderer_t *, uint64_t input_start, uint64_t ordinal);
} ovr_input_window_v1;

#define OVR_EXTENSION_INPUT_WINDOW_V2 "ovrtx.raster.input_window.v2"
// input_window.v1 with flags. OVR_INPUT_WINDOW_POSE_ONLY additionally
// certifies that every change in [input_start, ordinal] was written by
// producer-journal participants (isaacsim TransformJournal), each writing
// only its journal row, the stack-resetting local transform (omni:xform) of
// every body the row lists, holding the row's world pose, and the world
// matrices OVStage derives from them. The journal step then skips its
// residual range proofs. The provider still refuses, and reads the window
// normally, when a retained non-body world lies below a body or a body with
// a retained local does not reset its stack. A false certification renders
// stale content until the next complete read.
#define OVR_INPUT_WINDOW_POSE_ONLY 1u
typedef struct ovr_input_window_v2 {
  uint32_t version; // 2
  ovrtx_result_t (*declare)(ovrtx_renderer_t *, uint64_t input_start, uint64_t ordinal,
                            uint32_t flags);
} ovr_input_window_v2;

#define OVR_EXTENSION_STAGE_NOTIFICATIONS_V1 "ovrtx.raster.stage_notifications.v1"
// Application contract for this renderer's attached stages. COMPLETE declares
// that every structural edit (prim creation, deletion or clone; reference,
// payload, type or schema changes) and every population update, including a
// time-only ovstage update_from_usd_time, is followed by ovrtx_update_from_stage
// before the next step. Between notifications the provider then reads only
// the public range history: instancing and parents are taken as unchanged,
// and world matrices are refreshed only below changed transforms, at any
// scene size. A violation of the contract may render stale content until the
// next notification. INCOMPLETE keeps complete per-step validation even for
// large stages. AUTO, the initial state, trusts the contract only for stages
// with at least OVR_LARGE_SCENE_PRIMS (500,000) prims; the
// OVR_TRUST_STRUCTURE_NOTIFICATIONS environment setting overrides all three.
// The declaration persists across attachments and applies from the next step.
// Calls obey renderer caller serialization.
#define OVR_STAGE_NOTIFICATIONS_AUTO 0u
#define OVR_STAGE_NOTIFICATIONS_COMPLETE 1u
#define OVR_STAGE_NOTIFICATIONS_INCOMPLETE 2u
typedef struct ovr_stage_notifications_v1 {
  uint32_t version; // 1
  ovrtx_result_t (*declare)(ovrtx_renderer_t *, uint32_t contract);
  ovrtx_result_t (*get)(ovrtx_renderer_t *, uint32_t *contract);
} ovr_stage_notifications_v1;

// Optional provider-owned debug geometry, separate from the official OVRTX ABI.
#define OVR_EXTENSION_DEBUG_LINES_V1 "ovrtx.raster.debug_lines.v1"
#define OVR_DEBUG_LINES_MAX_COUNT_V1 1048576u
typedef struct ovr_debug_line_v1 {
  float start[3];
  float width; // Output pixels, finite and in (0,256].
  float end[3];
  float depth_bias; // Finite device-depth offset toward camera, in [0,1].
  float color[4]; // Finite display-referred straight-alpha RGBA; clamped to [0,1].
  uint32_t depth_test; // 0: overlay; 1: compare opaque/cutout scene depth.
  uint32_t reserved[3]; // Must be zero.
} ovr_debug_line_v1;
// Caller-serialized, per renderer. Endpoints use the attached scene's world
// coordinate units (not an implicit conversion to meters). Synchronous atomic
// replacement copies all inputs before returning; invalid data preserves the
// previous batch. Complete prior step operations before calling; output fetching
// may remain deferred. Applies to the next frame of every render product without
// update_from_stage. Pending/retained frames keep their submitted data.
// set(renderer,NULL,0) clears. Supported only by the Vulkan provider.
// Debug lines do not affect scene depth, GI, shadows, or selection queries.
typedef struct ovr_debug_lines_extension_v1 {
  uint32_t version; // 1; table lives until library unload.
  ovrtx_result_t (*set)(ovrtx_renderer_t *, const ovr_debug_line_v1 *, uint32_t count);
  ovrtx_result_t (*get_count)(ovrtx_renderer_t *, uint32_t *count);
} ovr_debug_lines_extension_v1;

#define OVR_EXTENSION_WIREFRAME_V1 "ovrtx.raster.wireframe.v1"
// Triangle-topology overlay, including tessellation diagonals and both sides.
// Ignores material opacity for topology; depth_test compares against scene depth.
// Shared edges can overlap: use alpha=1 for uniform intensity. Same caller
// serialization, coordinate and lifetime rules as debug_lines.v1 above.
typedef struct ovr_wireframe_v1 {
  uint32_t enabled, depth_test; // 0 or 1.
  float width, depth_bias; // Width (0,256]; device-depth bias [0,1].
  float color[4]; // Finite straight-alpha display RGBA, clamped to [0,1].
} ovr_wireframe_v1;
typedef struct ovr_wireframe_extension_v1 {
  uint32_t version;
  ovrtx_result_t (*set)(ovrtx_renderer_t *, const ovr_wireframe_v1 *);
  ovrtx_result_t (*get)(ovrtx_renderer_t *, ovr_wireframe_v1 *);
} ovr_wireframe_extension_v1;

#define OVR_EXTENSION_MESH_EDGES_V1 "ovrtx.raster.mesh_edges.v1"
// Independent from triangle wireframe. mode: 0 unique, 1 feature. Exact position
// welding is scoped to each submitted mesh/subset. Changes apply on the next
// native step; serialize setters with completed step operations, not output fetch.
typedef struct ovr_mesh_edges_v1 {
  ovr_wireframe_v1 style;
  uint32_t mode, weld_positions;
  float crease_degrees;
} ovr_mesh_edges_v1;
typedef struct ovr_mesh_edges_extension_v1 {
  uint32_t version;
  ovrtx_result_t (*set)(ovrtx_renderer_t *, const ovr_mesh_edges_v1 *);
  ovrtx_result_t (*get)(ovrtx_renderer_t *, ovr_mesh_edges_v1 *);
} ovr_mesh_edges_extension_v1;
