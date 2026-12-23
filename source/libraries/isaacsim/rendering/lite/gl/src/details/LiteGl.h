// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
// http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

/* Internal OpenGL renderer interface for OVStage scenes.
 * liteGlRenderFrame writes framebuffer output into a host RGBA8 buffer. */
#pragma once

#include <ovstage/ovstage.h> /* ovstage_instance_t, ovstage_ordinal_t, ovx_string_t */

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

    typedef struct LiteGlRenderer LiteGlRenderer;

    typedef struct
    {
        int32_t status; /* 0 == success */
    } LiteGlResult;

    typedef struct
    {
        int gpuDeviceId; /* GL/EGL device index (0 = default) */
        int samplesPerPixel; /* MSAA samples (1 = off); GL rasterizer, not path tracing */
        int maxBounces; /* accepted for ABI parity; ignored by the rasterizer */
        const char* name;
    } LiteGlRendererDesc;

    typedef struct
    {
        double eye[3];
        double target[3];
        double up[3];
        double fovYRad;
        int imageWidth;
        int imageHeight;
    } LiteGlCamera;

    typedef struct
    {
        size_t meshCount;
        size_t triangleCount;
        ovstage_ordinal_t lastRenderOrdinal;
        uint64_t lastStructureGen;
        int32_t boundsValid;
        int32_t upAxis; /* 1 = Y, 2 = Z */
        float boundsMin[3];
        float boundsMax[3];
    } LiteGlStats;

    void liteGlGetVersion(uint32_t* outMajor, uint32_t* outMinor, uint32_t* outPatch);

    /* Lifecycle */
    LiteGlResult liteGlCreateRenderer(const LiteGlRendererDesc* desc, LiteGlRenderer** outRenderer);
    /* An adopted renderer must be destroyed while its pinned GL context is
     * current; otherwise this fails without releasing or invalidating `renderer`,
     * so the caller can make the owner current and retry. Qt embedders should
     * destroy from QOpenGLContext::aboutToBeDestroyed after makeCurrent(). */
    LiteGlResult liteGlDestroyRenderer(LiteGlRenderer* renderer);

    /* Bind to an OVStage instance, clear cached geometry, and force a full
     * topology synchronization on the next frame. */
    LiteGlResult liteGlAttachOvstage(LiteGlRenderer* renderer, ovstage_instance_t* stage);

    /* Re-read the environment switches no renderer API sets (ISAACSIM_LITE_GL_RETAINED_SCENE,
     * ISAACSIM_LITE_GL_RETAINED_BATCHES, ISAACSIM_LITE_GL_SPATIAL_CULLING, ISAACSIM_LITE_GL_BACKFACE_CULL, and
     * ISAACSIM_LITE_GL_FLOOR_CHECKER), as a newly created renderer does, and force a full rebuild on the next frame.
     * Call it when a renderer that outlived its previous owner attaches to a new stage. `renderer` must not be null. */
    void liteGlReloadEnvironmentSwitches(LiteGlRenderer* renderer);

    LiteGlResult liteGlSetCamera(LiteGlRenderer* renderer, const LiteGlCamera* camera);

    /* Pause/resume the per-frame ovstage worldMatrix pulls (freezes scene state, camera stays live). */
    LiteGlResult liteGlSetPullPaused(LiteGlRenderer* renderer, int paused);

    /* Load an equirectangular HDR as the IBL environment: image-based lighting for the
     * PBR material pipeline (real metallic/glossy reflections) plus a visible background.
     * Disables the synthetic fallback rig while loaded. `intensity` scales the env
     * (1.0 = as authored). Pass NULL/"" to clear. Applied on the next liteGlRenderFrame (it
     * needs the GL context); a load failure silently falls back to the synthetic rig. */
    LiteGlResult liteGlSetEnvironment(LiteGlRenderer* renderer, const char* hdrPath, float intensity);

    /* Render one frame against `ordinal`. `outputRgba8Host` is a HOST buffer of
     * width*height*4 bytes, or NULL to omit color readback. Headless path: lite.gl owns its own
     * offscreen EGL context. */
    LiteGlResult liteGlRenderFrame(
        LiteGlRenderer* renderer, ovstage_ordinal_t ordinal, void* outputRgba8Host, int outputWidth, int outputHeight);

    /* GUI / zero-readback path: render against `ordinal` in the CALLER's already-current GL
     * context (e.g. a Qt QOpenGLWidget's paintGL) and return the GL_TEXTURE_2D (RGBA8) the frame
     * was resolved into, for the caller to draw with a fullscreen quad. NO host readback, NO EGL
     * context switch. The texture is owned by lite.gl and valid until the next render/resize. The
     * GL state the render touches is saved + restored. The first successful adopted render pins
     * this renderer to the exact current context; every later adopted render and destruction must
     * run with that same context current. Fails closed on no/different context. */
    LiteGlResult liteGlRenderToTexture(LiteGlRenderer* renderer,
                                       ovstage_ordinal_t ordinal,
                                       int outputWidth,
                                       int outputHeight,
                                       unsigned* outGlTexture,
                                       int* outTexWidth,
                                       int* outTexHeight);

    /* GUI present: render against `ordinal` in the caller's current GL context and blit the
     * frame straight into `dstFbo`. The source rectangle uses top-down output coordinates. The
     * destination is cleared and the source is aspect-fitted into destinationWidth x
     * destinationHeight. Optional overlay text is composed after the blit and is not part of any
     * host capture. dstFbo must be single-sample. The first successful adopted render pins the
     * renderer to the exact current context; later adopted renders and destruction require that
     * same context and fail closed otherwise. */
    LiteGlResult liteGlRenderToFbo(LiteGlRenderer* renderer,
                                   ovstage_ordinal_t ordinal,
                                   unsigned dstFbo,
                                   int outputWidth,
                                   int outputHeight,
                                   int sourceX0,
                                   int sourceY0,
                                   int sourceX1,
                                   int sourceY1,
                                   int destinationWidth,
                                   int destinationHeight,
                                   const char* overlayText);

    /* Transform-only update: re-read worldMatrix (and re-derive world bounds) for the
     * already-cached meshes at `ordinal`, WITHOUT re-reading geometry or re-uploading GL buffers,
     * and mark the renderer current at that ordinal so the next liteGlRenderFrame draws the cached
     * buffers instead of rebuilding the scene.
     *
     * liteGlRenderFrame rebuilds the whole scene whenever the ordinal moves. A caller that knows
     * only transforms changed calls this first to keep geometry and GL buffers.
     *
     * Requires a prior successful liteGlRenderFrame (topology built); fails otherwise so a caller
     * cannot skip the initial build. Does nothing while pull is paused. */
    LiteGlResult liteGlRefreshTransforms(LiteGlRenderer* renderer, ovstage_ordinal_t ordinal);

    /* Replace selected resident mesh transforms from an indexed batch. This is the attached backend's transform-only
     * fast path: it avoids publishing and rereading the private mirror when the retained pulled snapshot can compose
     * the exact worlds itself. The update is atomic and also refreshes mesh/scene bounds. Curves and point instances
     * are currently unsupported; failure leaves the resident scene and published ordinal unchanged so the caller can
     * use its mirror path. `lightIndices` and `lightWorldMatrices` optionally re-pose `lightCount` resident lights
     * (indices in [0, liteGlGetLightCount)) in the same update, as a scene build would derive them from those world
     * matrices. */
    LiteGlResult liteGlRefreshTransformBatch(LiteGlRenderer* renderer,
                                             ovstage_ordinal_t ordinal,
                                             const int32_t* meshIndices,
                                             const double* worldMatrices,
                                             size_t meshCount,
                                             const int32_t* lightIndices,
                                             const double* lightWorldMatrices,
                                             size_t lightCount);

    /* Whether liteGlRefreshTransformBatch can update the resident scene: topology is built, pulls are not paused, and
     * the scene holds no curves, point instances or expanded instances. */
    int liteGlCanApplyTransformBatch(LiteGlRenderer* renderer);

    /* Number of authored lights in the resident scene (DistantLight, RectLight and SphereLight; the DomeLight is the
     * environment, not a light here), or -1 if topology is not built yet. */
    int32_t liteGlGetLightCount(LiteGlRenderer* renderer);

    /* Prim path of resident light `index` in [0, liteGlGetLightCount). The string is owned by the renderer and valid
     * until its next scene build or light refresh. */
    LiteGlResult liteGlGetLightPath(LiteGlRenderer* renderer, int32_t index, const char** outPath);

    /* Force the next render to rebuild its resident scene from the attached
     * OVStage, even if the numeric ordinal happens to match the last direct
     * transform batch. CPU/GPU resources remain owned until that rebuild. */
    LiteGlResult liteGlInvalidateScene(LiteGlRenderer* renderer);

    /* Targeted material refresh (companion to liteGlRefreshTransforms, for change
     * windows carrying only shader-input value edits): re-resolve each cached
     * mesh's bound material at `ordinal` and replace ONLY the GPU material state
     * on the next liteGlRenderFrame — no geometry re-read, no vertex/index buffer
     * re-upload, no scene rebuild. Mesh->material bindings stay valid (materials
     * are one-per-mesh in mesh order). Does NOT mark the renderer current: call
     * liteGlRefreshTransforms AFTER this succeeds — it re-reads transforms and
     * lights and is the single publish point, so a failure of either refresh
     * leaves the ordinal unpublished and the next liteGlRenderFrame takes the
     * full-rebuild correctness baseline (never a cheap frame with one stale
     * aspect). A no-op while pulls are paused or the scene needs a
     * PointInstancer rebuild; fails when topology is not built or a material
     * re-read fails. */
    LiteGlResult liteGlRefreshMaterials(LiteGlRenderer* renderer, ovstage_ordinal_t ordinal);

    /* liteGlRefreshMaterials restricted to the meshes at `paths` (`pathCount` entries, which must not be null), such as
     * meshes whose displayColor changed. Same contract otherwise: call liteGlRefreshTransforms after it succeeds. */
    LiteGlResult liteGlRefreshMeshMaterials(LiteGlRenderer* renderer,
                                            ovstage_ordinal_t ordinal,
                                            const char* const* paths,
                                            size_t pathCount);

    typedef struct
    {
        int32_t hit; /* 1 = a mesh was hit, 0 = miss (empty space) */
        double worldPos[3]; /* nearest hit point, world space */
        double distance; /* along the normalized world ray from the eye */
        char path[1024]; /* composed USD prim path of the hit mesh */
    } LiteGlPickResult;

    /* Exact CPU object pick: cast the camera ray through NDC (x right, y up, both
     * in [-1,1]) against the resident scene cache (AABB broadphase + ray/triangle
     * narrowphase; both triangle sides count, hidden meshes and prototype-only
     * instancer sources are skipped). Uses the camera set by liteGlSetCamera and
     * the geometry from the last liteGlRenderFrame's topology pass. Same-thread as
     * liteGlRenderFrame (the renderer is single-threaded by contract); needs no GL
     * context. A miss inside an attached-but-empty scene is a success with
     * out->hit == 0, as is a hit whose path does not fit `path` with its
     * terminating byte; an invalid camera or no attached stage fails. */
    LiteGlResult liteGlPick(LiteGlRenderer* renderer, double ndcX, double ndcY, LiteGlPickResult* out);

    /* Read-only view of one resident mesh, for SIBLING consumers of the same scene
     * (a ray-cast sensor backend, a collision probe, an exporter) that must see
     * exactly the geometry lite.gl draws rather than re-extracting it from the stage.
     *
     * Geometry is in OBJECT space with a separate world transform.
     *
     * LIFETIME: every pointer here belongs to the renderer's scene cache. A
     * moved-ordinal liteGlRenderFrame REBUILDS that cache and frees the previous
     * contents, so views must be re-fetched after any render at a new ordinal.
     * liteGlRefreshTransforms mutates in place instead, so after a refresh the
     * pointers stay valid and only `worldXform` changes. */
    typedef struct
    {
        const float* positions; /* [vertexCount * 3], object space, packed xyz */
        uint32_t vertexCount;
        const uint32_t* indices; /* [indexCount], triangle list */
        uint32_t indexCount;
        double worldXform[16]; /* row-major, USD row-vector: p_world = p_obj * W */
        const char* path; /* composed USD prim path */
        int32_t visible;
        int32_t isProtoOnly; /* instancer prototype source; not drawn */
    } LiteGlMeshView;

    /* Number of meshes in the resident scene, or -1 if topology is not built yet
     * (call liteGlRenderFrame once first). Includes hidden and prototype-only meshes;
     * consumers filter on the view's flags. */
    int32_t liteGlGetMeshCount(LiteGlRenderer* renderer);

    /* Fill `out` with mesh `index` in [0, liteGlGetMeshCount). */
    LiteGlResult liteGlGetMeshView(LiteGlRenderer* renderer, int32_t index, LiteGlMeshView* out);

    /* Grid and axes overlay.
     *
     * Opt-in per renderer, default OFF. While enabled, every render path
     * (liteGlRenderFrame / liteGlRenderToTexture / liteGlRenderToFbo) draws a world-space
     * reference grid on the stage's ground plane after the opaque scene pass:
     *
     *   * up-axis aware: the grid lies in the XY plane for Z-up stages and the
     *     XZ plane for Y-up stages (Scene.upAxis, mirrored from the portable
     *     `usd-stage-up-axis` column; an EMPTY scene falls back to the reserved
     *     population stage-info prim's `upAxis` token, else Z);
     *   * fixed extent ±100 stage units around the origin, 1-unit minor lines
     *     (muted gray, auto-fading when subpixel-dense) and 10-unit major lines
     *     (brighter gray), all fading out with camera distance;
     *   * the two IN-PLANE origin axes are drawn slightly brighter and colored
     *     by world axis (X red, Y green, Z blue): Z-up shows red X + green Y,
     *     Y-up shows red X + blue Z;
     *   * depth semantics: the grid is depth-TESTED against the scene (opaque
     *     geometry occludes it, matching stock) but never depth-WRITTEN — it is
     *     alpha-blended over the frame before the transparent pass, cannot
     *     occlude scene content, and leaves the Depth AOV pure scene depth.
     *
     * The overlay never affects captures while disabled: with enabled == 0 the
     * render output is unchanged. Interactive front-ends may enable it for
     * editor sessions; offscreen captures normally keep the default OFF.
     * Env override for ad-hoc debugging: ISAACSIM_LITE_GL_GRID_OVERLAY=1 makes newly
     * created renderers start with the overlay enabled. */
    LiteGlResult liteGlSetGridOverlay(LiteGlRenderer* renderer, int enabled);

    /* Screen-space ambient occlusion.
     *
     * lite.gl computes geometric AO from a depth+normal prepass and applies it to the
     * AMBIENT (environment/IBL) term only — never to direct light, which already
     * has shadow maps. It darkens crevices on surfaces that have no occlusion
     * texture.
     *
     *   enabled    0 skips the prepass and the SSAO pass entirely.
     *   radius     STAGE UNITS. The distance within which geometry counts as
     *              occluding, and the one knob that must suit the scene: 0.6 suits
     *              a metres-per-unit robotics scene, a centimetres one wants ~60.
     *   bias       COSINE threshold, not a depth offset: an occluder whose
     *              direction from the shaded point lies within acos(bias) of the
     *              tangent plane is ignored. Discards grazing taps that depth
     *              quantization makes meaningless.
     *   intensity  scales the occlusion before it is subtracted from 1. Raising it
     *              deepens crevices but also darkens unoccluded surfaces.
     *   strength   blends the whole effect in, 0..1. 0 renders the frame without
     *              screen-space ambient occlusion.
     *
     * Applies from the NEXT rendered frame; safe to call between frames on a live
     * renderer. Defaults come from ISAACSIM_LITE_GL_AO / ISAACSIM_LITE_GL_AO_RADIUS / _BIAS / _INTENSITY /
     * _STRENGTH at renderer creation. Pass a negative float to leave that field
     * unchanged; pass enabled < 0 to leave the switch unchanged. */
    LiteGlResult liteGlSetAoSettings(
        LiteGlRenderer* renderer, int enabled, float radius, float bias, float intensity, float strength);

    /* Read back what liteGlSetAoSettings would apply. Any out pointer may be
     * NULL. Lets a front-end populate its controls from the renderer rather than
     * duplicating the defaults. */
    LiteGlResult liteGlGetAoSettings(
        LiteGlRenderer* renderer, int* enabled, float* radius, float* bias, float* intensity, float* strength);

    /* Depth AOV (linear image-plane depth readback).
     *
     * Opt-in per renderer. While enabled, every successful HEADLESS
     * liteGlRenderFrame additionally reads the frame's depth buffer back into a
     * float32 host plane holding, per pixel, the PERPENDICULAR distance from the
     * camera (image plane) to the nearest depth-writing surface, in STAGE UNITS
     * — the rasterizer analog of the official ovrtx "DistanceToImagePlaneSD"
     * render var (which publishes meters; the caller owns the stage-unit →
     * meter conversion, lite.gl does not know metersPerUnit). Pixels the frame did
     * not draw (the cleared far plane) read +INFINITY.
     *
     * Semantics and limits, all documented behavior:
     *   * hit depths lie inside the frame's view frustum, whose near and far
     *     planes are fitted to the camera eye and the scene bounds on every
     *     frame (far can exceed 10000 and near can drop below 0.02 stage
     *     units); empty or degenerate bounds fall back to the fixed span
     *     [0.02, 10000]. Geometry outside the frustum is not rasterized and
     *     reads +INFINITY like any other no-hit pixel;
     *   * precision is z-buffer-shaped: DEPTH_COMPONENT24 is read back through a
     *     lossless 24-bit fixed-point pack, so the linearized error grows
     *     quadratically with distance (~d^2 * (far-near)/(near*far) / 2^24,
     *     with that frame's fitted near and far planes);
     *   * transparent (alpha-blend) surfaces do not write depth: the plane
     *     reports the nearest OPAQUE or alpha-cutout surface behind them, which
     *     is exactly what the color pass depth-tested against;
     *   * depth keeps one multisample sample per pixel while color averages
     *     them, so silhouette pixels may disagree;
     *   * the CPU selection-outline composite touches only color — depth stays
     *     scene depth;
     *   * rows are top-down, matching the color buffer orientation;
     *   * the adopted-context GUI paths (liteGlRenderToTexture / liteGlRenderToFbo) do
     *     not capture depth; they invalidate any previously captured plane so a
     *     stale depth can never pair with a newer color frame.
     */
    LiteGlResult liteGlSetDepthCapture(LiteGlRenderer* renderer, int enabled);

    /* The depth plane captured by the LAST successful liteGlRenderFrame, and the
     * resolution it was rendered at. Fails closed unless capture was enabled for
     * that exact render (no frame yet, capture off, or a later adopted-path
     * render all fail). The pointer stays valid until the next render/destroy.
     * Same-frame guarantee: a success here always describes the same frame as
     * the RGBA8 buffer that liteGlRenderFrame call produced. */
    LiteGlResult liteGlGetDepthView(LiteGlRenderer* renderer, const float** outDepth, int* outWidth, int* outHeight);

    LiteGlResult liteGlGetStats(LiteGlRenderer* renderer, LiteGlStats* outStats);
    ovx_string_t liteGlGetLastError(void);

#ifdef __cplusplus
} /* extern "C" */
#endif
