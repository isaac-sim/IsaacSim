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

#pragma once

/*
 * scene.h — USD scene data read from an OVStage stage by liteGlSceneBuild() (see ../Scene.h).
 *
 * Mesh payloads are heap-allocated and freed by liteGlSceneFree().
 */

#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

    typedef struct
    {
        /* Vertex data — flat arrays, 3 floats per vertex */
        float* positions; /* float[nvertices * 3] */
        float* normals; /* float[nvertices * 3], may be NULL */
        float* colors; /* float[nvertices * 3], per-vertex displayColor, may be NULL */
        float* texcoords; /* float[nvertices * 2], UV coordinates, may be NULL */

        /* Index data — triangulated */
        uint32_t* indices; /* uint32_t[nindices] */

        /* Authored Ptex surface color sampled once per triangulated corner.
         * Packed as RGBA8 in final draw index order: three colors per output
         * triangle. Nothing fills or draws these yet; ptexColorOffset stays
         * 0xFFFFFFFF. */
        uint32_t* ptexTriColors;
        int ptexTriColorCount;
        uint32_t ptexColorOffset;

        int nvertices;
        int nindices;

        /* Debug identity: composed USD prim path, also the key for
         * liteGlSceneRefreshXforms(). Heap-owned; freed by liteGlSceneFree(). */
        char* path;

        /* World-space transform (row-major 4x4) */
        double worldXform[16];

        /* Per-mesh world-space bounds (computed during load) */
        float boundsMin[3];
        float boundsMax[3];

        /* Object-space bounds. Used to bound expanded instances without
         * re-transforming every shared prototype vertex per instance. */
        float localBoundsMin[3];
        float localBoundsMax[3];

        /* Fallback displayColor (used if colors == NULL) */
        float displayColor[3];
        int hasDisplayColor;

        /* Material assignment (-1 = no material) */
        int materialIndex;

        /* Offsets into merged buffers (set by viewer) */
        uint32_t vertexOffset;
        uint32_t indexOffset;
        uint32_t bufferIndex;
        uint64_t indexByteOffset;
        uint8_t indexTypeBits; /* 16 or 32 for chunked raster IBs */

        /* Instancing: index of prototype mesh in meshes[] array.
         * Equal to own index if this IS the prototype or non-instanced.
         * When prototypeIdx != own index, positions/normals/indices
         * are shared pointers (not separately allocated). */
        int prototypeIdx;

        /* Meshes under a PointInstancer prototype subtree are kept only as
         * shared geometry sources for expanded instances. They must not draw
         * standalone. */
        int isProtoOnly;

        /* Runtime visibility for OVRTX/nu_set_visibility mutation. Meshes hidden
         * by authored USD visibility are not loaded; this flag handles live edits. */
        int visible;

        /* USD Gprim sidedness + authored winding (orientation == "leftHanded").
         *
         * Both sides of every mesh are drawn by default. doubleSided matters only
         * when back-face culling is enabled with ISAACSIM_LITE_GL_BACKFACE_CULL=1, where a
         * nonzero value disables culling for that mesh (see applyMeshSidedness in
         * LiteGl.cpp). */
        int doubleSided;
        int frontFaceCw;

        /* Preprocessed meshlet range — populated only by the geometry cache
         * (geo_cache.c) on a cache hit; meshletCount 0 = none. Instances share
         * their prototype's range. The meshlets index Scene.meshletVertices /
         * meshletTriangles. */
        uint32_t meshletOffset;
        uint32_t meshletCount;
    } SceneMesh;

    /* A meshoptimizer meshlet: a small triangle cluster with cull bounds, in the
     * mesh-shader-native compact layout — a per-meshlet table of unique vertex
     * indices plus 8-bit micro-indices into that table. Populated only by the
     * geometry cache (geo_cache.c) on a cache hit, which compacts the cache's
     * expanded index stream at load time; the USD parse path leaves
     * Scene.meshlets NULL. */
    typedef struct
    {
        float center[3];
        float radius;
        float coneAxis[3];
        float coneCutoff;
        uint32_t vertexOffset; /* into Scene.meshletVertices */
        uint32_t vertexCount; /* unique vertices used by this meshlet (<= 64) */
        uint32_t triangleOffset; /* byte offset into Scene.meshletTriangles */
        uint32_t triangleCount; /* triangles; 3*triangleCount micro-indices */
    } SceneMeshlet;

    /* BasisCurves topology. Mirrors USD's `basis`/`type`/`wrap` token
     * tuple. The renderer in phase 2 only consumes `type=cubic`,
     * `basis=bezier`, `wrap=nonperiodic`; the others are loaded (so
     * bounds + the prim count are right) but skipped at patch-emission
     * time with a single dedup'd warning. */
    typedef enum
    {
        ISAACSIM_LITE_GL_CURVE_BASIS_BEZIER = 0,
        ISAACSIM_LITE_GL_CURVE_BASIS_BSPLINE = 1,
        ISAACSIM_LITE_GL_CURVE_BASIS_CATMULLROM = 2,
        ISAACSIM_LITE_GL_CURVE_BASIS_LINEAR = 3 /* type=linear, basis ignored */
    } SceneCurveBasis;

    typedef enum
    {
        ISAACSIM_LITE_GL_CURVE_WRAP_NONPERIODIC = 0,
        ISAACSIM_LITE_GL_CURVE_WRAP_PERIODIC = 1,
        ISAACSIM_LITE_GL_CURVE_WRAP_PINNED = 2
    } SceneCurveWrap;

    typedef struct
    {
        /* Per-CV data in object space. The curve shader applies worldXform
         * through the per-curve model UBO so transformed tangents/normals stay
         * consistent with transformed positions. */
        float* cvs; /* float[nv * 3] */
        float* widths; /* float[nv] — per-CV after fan-out */
        float* colors; /* float[nv * 3] or NULL */
        int nv;
        int ncurvesInPrim; /* len(curveVertexCounts) — number of distinct curves */
        int* curveVertexCounts; /* int[ncurvesInPrim] for periodic/pinned wrap math */

        /* 4-CV-per-patch index buffer (uint32, pre-offset to absolute vertex
         * space at viewer-merge time). Built per Storm's _BuildCubicIndexArray. */
        uint32_t* patchIndices;
        int npatches;

        /* World-space transform (row-major 4x4), applied by the renderer as a
         * per-curve model matrix. */
        double worldXform[16];

        /* Per-curve world-space bounds. */
        float boundsMin[3];
        float boundsMax[3];

        /* Fallback displayColor (used if colors == NULL). */
        float displayColor[3];
        int hasDisplayColor;

        /* Topology metadata (from USD attributes). */
        SceneCurveBasis basis;
        SceneCurveWrap wrap;
        int typeIsCubic; /* 1 = cubic, 0 = linear */

        /* Offsets into merged buffers (set by viewer at upload time). */
        uint32_t vertexOffset;
        uint32_t indexOffset;
    } SceneCurve;

/* Light kinds. Keep numeric values aligned with the Vulkan renderer so
 * debug captures and shader-side code can use the same conventions. */
#define SCENE_LIGHT_RECT 0
#define SCENE_LIGHT_DISTANT 1
#define SCENE_LIGHT_SPHERE 2

    typedef struct
    {
        int kind; /* SCENE_LIGHT_* */

        /* World-space frame.
         *   RectLight/DiskLight: position is the emitter center; normal is the
         *     emit direction; uAxis/vAxis are world-space half-extents. Disks
         *     are approximated as equal-area rects.
         *   DistantLight: normal is the emit direction, light travels along
         *     -normal. uAxis/vAxis are unused.
         *   SphereLight: position is the center; uAxis[0] stores radius. */
        float position[3];
        float normal[3];
        float uAxis[3];
        float vAxis[3];

        /* UsdLuxLight-style authored properties. */
        float color[3];
        float intensity; /* intensity * 2^exposure */
        int normalize;
        float angleDeg;
    } SceneLight;

    /* Per-instance transform for the compact PointInstancer / native-instance
     * model (ported from the Vulkan renderer). 12 floats = column-major affine
     * matching the composed inst_world (cols 0..2 = R*S basis vectors, col 3 =
     * translation; the always-(0,0,0,1) bottom row is dropped). PI/native-instance
     * placements live ONLY here — never as per-instance SceneMesh clones. */
    typedef struct
    {
        float m[12];
    } SceneInstanceTransform;

    /* Expand a SceneInstanceTransform (packed by scene_pack_affine12 from the USD
     * row-major world matrix: m[0..2]=row0, m[3..5]=row1, m[6..8]=row2,
     * m[9..11]=translation) back to the 16-float USD row-major matrix. A GLES
     * instanced vertex shader reads four consecutive vec4s as mat4 COLUMNS
     * (column-major), so this row-major layout reconstructs to the correct
     * column-vector world matrix (mat4(attribs) == transpose(usd) == the world
     * matrix used as MeshBlock.model in the non-instanced path). */
    static inline void sceneInstanceTransformToModel16(const SceneInstanceTransform* t, float dst[16])
    {
        dst[0] = t->m[0];
        dst[1] = t->m[1];
        dst[2] = t->m[2];
        dst[3] = 0.0f;
        dst[4] = t->m[3];
        dst[5] = t->m[4];
        dst[6] = t->m[5];
        dst[7] = 0.0f;
        dst[8] = t->m[6];
        dst[9] = t->m[7];
        dst[10] = t->m[8];
        dst[11] = 0.0f;
        dst[12] = t->m[9];
        dst[13] = t->m[10];
        dst[14] = t->m[11];
        dst[15] = 1.0f;
    }

    typedef enum
    {
        ISAACSIM_LITE_GL_SCENE_INSTANCE_SOURCE_POINT_INSTANCER = 0,
        ISAACSIM_LITE_GL_SCENE_INSTANCE_SOURCE_NATIVE_INSTANCE = 1,
    } SceneInstanceSourceKind;

    /* Compact instance batch: one prototype mesh (meshes[prototypeMeshIdx],
     * isProtoOnly) instanced by a slice of Scene.piTransforms. */
    typedef struct
    {
        int prototypeMeshIdx; /* index into Scene.meshes (a proto sub-mesh) */
        uint32_t transformOffset; /* slice base into Scene.piTransforms */
        uint32_t transformCount;
        int sourcePrimIdx; /* flat-prim index of the authoring PI (-1 = n/a) */
        int materialOrBindingId; /* -1 = inherit from prototype */
        int sourceKind; /* SceneInstanceSourceKind */
    } SceneInstanceBatch;

    typedef struct
    {
        SceneMesh* meshes;
        int nmeshes;
        SceneCurve* curves;
        int ncurves;

        /* Compact instance batches. Not populated by liteGlSceneBuild(), which
         * leaves this NULL and npiBatches 0. */
        SceneInstanceBatch* piBatches;
        int npiBatches;
        SceneInstanceTransform* piTransforms;
        uint64_t npiTransforms;

        /* Scene bounds (world space) */
        float boundsMin[3];
        float boundsMax[3];

        /* Authored up axis: 0 = X, 1 = Y (USD default), 2 = Z (Omniverse /
         * Isaac Sim convention). Detected from `upAxis` stage metadata when
         * present, otherwise inferred from bounds shape. The viewer reads
         * this to set the Camera's frame of reference; the scene itself is
         * left in its authored coordinates (no Y-up rotation). */
        int upAxis;
        int hasAuthoredLight; /* any active USD light prim, including DomeLight */
        SceneLight* lights; /* RectLight/DistantLight/SphereLight */
        int nlights;

        /* USD UsdLuxDomeLight metadata (first active DomeLight wins, matching
         * Hydra). domeHdrPath[0] == '\0' means no authored HDR texture.
         *
         * These fields existed from the beginning and NOTHING ever wrote them:
         * Scene.cpp hardcoded domeIntensity = 1.0f and no code path ever
         * looked at a DomeLight prim, so an authored dome contributed exactly
         * zero. Measured on assets/robot_ground_scene.usda (DomeLight 900 +
         * DistantLight 1200) at matched framing: deactivating the dome, doubling
         * its intensity, 10x-ing it and recolouring it pure red all produced a
         * BIT-IDENTICAL lite.gl frame (MAE 0.000, max 0, 0.00% px) in both the
         * attach and file lanes, while official ovrtx 0.4 moved 100% of pixels on
         * every one of the four. The sky was (0,0,0) exactly over all 252,166
         * background pixels against official's (222,223,225).
         *
         * Scene.cpp::read_scene_dome now fills them and LiteGl.cpp turns them
         * into the renderer's environment. `hasDome` is the authored-ness flag:
         * intensity 0 is a legal authoring that means "black dome", which is NOT
         * the same as no dome at all (the latter keeps the synthetic headlight
         * rig). */
        int hasDome;
        /* Active, visible UsdLux lights whose schema this renderer cannot
         * evaluate (DiskLight, CylinderLight -- there is no GpuLight::kind for
         * either). LiteGl.cpp refuses to let a DomeLight replace the synthetic
         * fill rig while this is non-zero: a scene whose key light is invisible
         * to the renderer is not a scene the dome can light on its own. */
        int nlightsUnsupported;
        char domeHdrPath[512];
        float domeIntensity; /* inputs:intensity * 2^inputs:exposure */
        float domeColor[3]; /* inputs:color, default (1,1,1) */
        float domeRotationY; /* degrees, future xform plumbing */

        int meshesHeap;

        /* Preprocessed meshlets — populated only by the geometry cache on a
         * cache hit; the USD parse path leaves these NULL/0. Compact layout: each
         * SceneMeshlet indexes a slice of meshletVertices (its unique global
         * vertex indices) and meshletTriangles (its 8-bit micro-indices). */
        SceneMeshlet* meshlets;
        int nmeshlets;
        uint32_t* meshletVertices; /* per-meshlet vertex tables, concatenated */
        int nmeshletVertices;
        unsigned char* meshletTriangles; /* per-meshlet micro-indices, concatenated */
        int nmeshletTriangles;
    } Scene;

#ifdef __cplusplus
}
#endif
