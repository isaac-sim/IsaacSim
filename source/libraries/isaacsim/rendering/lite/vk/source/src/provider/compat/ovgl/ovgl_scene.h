// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
/* ovgl_scene.h — build the GL renderer's in-memory Scene from an ovstage instance.
 *
 * This is the ovgl side of the seam: it REPLACES nanousd-opengl-renderer's
 * scene.c::scene_load() (which read a nanousd USD stage). It reads the same prim
 * set + attributes vibertx reads (Mesh/Cube/Sphere geometry + worldMatrix +
 * displayColor) via the ovstage api_v2 read path, and fills the unchanged
 * gl_core `Scene`/`SceneMesh` struct the GL draw consumes. See ARCHITECTURE.md.
 */
#ifndef OVGL_SCENE_H
#define OVGL_SCENE_H

#include <stddef.h>            /* size_t (path-list counts) */

#include <ovstage/ovstage.h>  /* ovstage_instance_t, ovstage_ordinal_t */
#include "gl_core/scene.h"     /* Scene (the GL draw input) */
#include "gl_core/gpu.h"       /* GpuMaterialParams */

#ifdef __cplusplus
extern "C" {
#endif

/* Build `out`'s geometry + initial transforms from the live Mesh/Cube/Sphere prims
 * on `stage` at `ordinal` (topology pass). Frees any prior contents first. Returns
 * 1 on success, 0 on failure (ovgl_scene_last_error() set). Call once / on topology
 * change; use ovgl_scene_refresh_xforms() for the cheap per-frame update. */
int  ovgl_scene_build(ovstage_instance_t* stage, ovstage_ordinal_t ordinal, Scene* out);
/* Serialized build scratch: account the caller's still-live old texture snapshot. */
void ovgl_scene_set_prior_texture_bytes(size_t bytes);

/* Per-frame fast path: re-read only worldMatrix for the meshes already in `s`
 * (keyed by SceneMesh.path) and update their world_xform. No geometry re-read,
 * no reallocation. Returns 1 on success. Topology is assumed unchanged since the
 * last ovgl_scene_build (re-attach the stage / rebuild on add/remove). */
int  ovgl_scene_refresh_xforms(ovstage_instance_t* stage, ovstage_ordinal_t ordinal, Scene* s);

/* Subset variant of ovgl_scene_refresh_xforms for callers that KNOW which
 * prims changed: refresh worldMatrix + the 8-corner world AABB only for
 * cached meshes at or under the listed paths (each path is a subtree ROOT --
 * a changed Xform ancestor covers every cached mesh below it, matching how a
 * worldMatrix recompose propagates), then redo the scene-bounds aggregation
 * over the whole cached set. Meshes outside every listed subtree keep their
 * cached xform/bounds untouched. Deliberately does NOT touch lights or the
 * dome -- the renderer decides that separately (see
 * ovgl_refresh_transforms_partial in ovgl.cpp). npaths == 0 refreshes
 * nothing and succeeds. Returns 1 on success, 0 on failure
 * (ovgl_scene_last_error() set; the caller must NOT publish the ordinal).
 * Serialize like the full refresh. */
int ovgl_scene_refresh_xforms_partial(ovstage_instance_t* stage,
                                      ovstage_ordinal_t ordinal, Scene* s,
                                      const char* const* paths, size_t npaths);

/* True when `ancestor` is the same prim path as `path` or a proper prim-path
 * ancestor of it ("/" covers everything; "/a/b" covers "/a/b/c" but not
 * "/a/bc"). The subtree test both partial-refresh sides share. */
int ovgl_scene_path_covers(const char* ancestor, const char* path);

/* Reread the two reserved native light roots into ovgl_scene_lights scratch.
 * Returns 0 on an invalid/incomplete pair; serialize with ovgl_scene_build. */
int ovgl_scene_refresh_lights(ovstage_instance_t* stage, ovstage_ordinal_t ordinal);

/* Clear obsolete dome state without reading any scene light/environment data.
 * Kept as an internal companion to existing scene refresh callers. */
int ovgl_scene_refresh_dome(ovstage_instance_t* stage, ovstage_ordinal_t ordinal,
                            Scene* s);

/* Free heap-owned mesh payloads + the meshes array allocated by ovgl_scene_build. */
void ovgl_scene_free(Scene* s);

/* After ovgl_scene_build: PBR materials indexed by SceneMesh.material_index.
 * Resolved shader identities and identical literal fallback values share slots.
 * Reads bound UsdPreviewSurface,
 * supported MDL, and direct-constant USD MaterialX Standard Surface/OpenPBR terminals, or
 * falls back to displayColor when the prim has no material. Valid until the next
 * ovgl_scene_build/free. Returns the count. */
int ovgl_scene_materials(const GpuMaterialParams** out_materials);

/* After ovgl_scene_build: the decoded RGBA8 textures the materials reference, indexed by
 * GpuMaterialParams::tex_indices. Pixels are owned by the scene and valid until the next
 * build/free. Returns the count (0 when nothing is textured). */
int ovgl_scene_textures(const GpuTextureData** out_textures);

/* The two engine-owned native OVStage DistantLights, in Key/Fill order.
 * Normals remain camera-local until each render product supplies its camera.
 * Missing/invalid native descriptors yield an empty pair, never fallback light. */
int ovgl_scene_lights(const GpuLight** out_lights);

/* ── Pipelined texture upload ────────────────────────────────────────────────
 * ovgl_scene_build's mesh loop is CPU work on the caller's (render) thread
 * while the texture decode pool finishes pixels on workers; the GL upload of
 * a finished texture needs only those pixels + the caller's current context.
 * The renderer may install a pump before the build: the build invokes it at
 * safe drain points ON THE BUILD THREAD (between mesh-loop iterations, before
 * PointInstancer expansion, and once more before returning), and the pump
 * drains ovgl_scene_take_ready_textures into gpu_upload_texture_slot so the
 * upload overlaps the rest of the build. The final gpu_upload_materials batch
 * stays the correctness barrier: it uploads every slot the pump did not reach
 * and re-uploads any whose colour space was demoted after its early upload.
 * The pump pointer is global build scratch — install/clear it inside the same
 * critical section that serializes ovgl_scene_build. NULL clears. */
typedef void (*ovgl_scene_upload_pump_fn)(void* user);
void ovgl_scene_set_upload_pump(ovgl_scene_upload_pump_fn fn, void* user);

/* From inside the pump only: hand out registered textures whose decode job
 * has COMPLETED and which were not handed out before. Fills up to `max_count`
 * (registry index, by-value descriptor) pairs and returns the count filled
 * (0 = nothing new is ready right now — never blocks). The descriptors'
 * pixel/mip pointers are the build's preallocated, never-reallocated buffers,
 * valid until the next build/free; is_srgb is the value AT TAKE TIME and a
 * later linear rebinding of the same content may demote the registry entry —
 * gpu_upload_materials detects and re-uploads exactly that slot. This does
 * NOT weaken the decode join: an entry whose decode has not signalled
 * completion is never returned, and ovgl_scene_textures still barriers on
 * every outstanding decode. */
int ovgl_scene_take_ready_textures(int* out_indices, GpuTextureData* out_textures,
                                   int max_count);

const char* ovgl_scene_last_error(void);

#ifdef __cplusplus
}

#include "ovgl_texture_budget.h"
#include <memory>
#include <string>
#include <unordered_set>
#include <vector>

/* Private C++ ownership seam. Writers finish before publication; completed
 * decoded storage is immutable and may outlive the next global scene build. */
using OvglTextureBytes = std::shared_ptr<const std::vector<unsigned char>>;
// Waits for the image's decode, queueing it first if the build registered the image without its
// pixels (see ovgl_scene_set_resident_textures and ovgl_scene_set_texture_decode_window).
bool ovgl_scene_texture_storage(size_t index, OvglTextureBytes& pixels,
                                OvglTextureBytes& mips);
// Equal identities decode to equal pixels. Empty when the image's source was not hashed.
std::string ovgl_scene_texture_identity(size_t index);
// Images by identity whose pixels the caller holds on the GPU and released. The next build
// registers them without decoding: their registry entries have no pixels until
// ovgl_scene_texture_storage asks for them. Releasing the build's scratch clears the set.
void ovgl_scene_set_resident_textures(std::unordered_set<std::string> identities);
// Decoded bytes the next build may hold; it registers further images without decoding them (0, the
// default: no limit). A consumer then streams them: ovgl_scene_prefetch_texture queues an image's
// decode, and ovgl_scene_release_texture_storage drops the registry's references once it no longer
// needs the pixels. Releasing the build's scratch clears the window.
void ovgl_scene_set_texture_decode_window(size_t bytes);
bool ovgl_scene_prefetch_texture(size_t index);
void ovgl_scene_release_texture_storage(size_t index);
// After taking immutable owners, release the collector's temporary references.
// Invalidates raw registry views, joins pending decodes even on failure, and
// preserves reuse only while a consumer owns the decoded pixels. Call under
// the collection lock; legacy readers can retain scratch until their handoff.
void ovgl_scene_release_texture_scratch() noexcept;
/* Retain the caller's old owners during the serialized build so aliases with
 * its replacement and the decode memo are charged once. The C bytes setter
 * clears these owners; its existing scalar accounting contract is retained. */
bool ovgl_scene_set_prior_texture_storage(const std::vector<OvglTextureBytes>& pixels,
                                          const std::vector<OvglTextureBytes>& mips,
                                          size_t budget = ovgl::detail::kDefaultTextureSceneBytes,
                                          size_t set_budget = ovgl::detail::kDefaultUdimSetBytes);

/* Normalize prototype-space deltas to drawable instance paths before renderer
 * refresh gates. Call under the same scene-build lock as the other readers. */
bool ovgl_scene_expand_instance_paths(ovstage_instance_t* stage,
                                      const char* const* paths, size_t count,
                                      std::vector<std::string>& expanded);

/* Combine expansion and geometry refresh using one fresh census. The caller
 * holds the scene-build lock through this call and its later refresh gates;
 * expanded is retained for light/gaussian decisions. No census survives as a
 * freshness assumption for the next call. This is a private C++ scene seam. */
bool ovgl_scene_expand_and_refresh_xforms_partial(
    ovstage_instance_t* stage, ovstage_ordinal_t ordinal, Scene* scene,
    const char* const* paths, size_t count, std::vector<std::string>& expanded);

/* The two reserved native roots, copied from build scratch. Partial refresh
 * compares changed paths against this list; no scene light census is needed. */
std::vector<std::string> ovgl_scene_light_prim_paths();
#endif

#endif /* OVGL_SCENE_H */
