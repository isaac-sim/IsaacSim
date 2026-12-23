// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#ifndef OVR_PROVIDER_COLLECTION_SCENE_H
#define OVR_PROVIDER_COLLECTION_SCENE_H

/* Private OVStage collection records. Geometry payloads may be shared by
 * prototype references; paths and ownership are managed by scene collection.
 * These records are not part of the public OVRTX ABI. */

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    /* Vertex data — flat arrays, 3 floats per vertex */
    float*    positions;     /* float[nvertices * 3] */
    float*    normals;       /* float[nvertices * 3], may be NULL */
    float*    colors;        /* float[nvertices * 3], per-vertex displayColor, may be NULL */
    float*    texcoords;     /* float[nvertices * 2], UV coordinates, may be NULL */

    /* Provenance/validation of the source streams before renderer fallbacks
     * generate normals or substitute (0,0) UVs. Bit layout is private to OVGL
     * and copied unchanged by PointInstancer expansion. */
    uint32_t  validation_flags;

    /* Source-mesh ownership before material partitions are split. Known with
     * a NULL mask means no shared positions; unknown retains strict borders.
     * The optional byte per vertex locks positions used by another partition.
     * Instances share this payload with their prototype. Never uploaded. */
    int       geometry_boundaries_known;
    uint8_t*  vertex_boundary_locks;

    /* Index data — triangulated */
    uint32_t* indices;       /* uint32_t[nindices] */

    /* Authored Ptex surface color sampled once per triangulated corner.
     * Packed as RGBA8 in final draw index order: three colors per output
     * triangle. Renderer conversion owns GPU buffer offsets. */
    uint32_t* ptex_tri_colors;
    int       ptex_tri_color_count;

    int       nvertices;
    int       nindices;

    /* Debug identity: composed USD prim path. Heap-owned independently of
     * geometry payloads so it survives their release after upload. */
    char*     path;

    /* World-space transform (row-major 4x4) */
    double    world_xform[16];

    /* Per-mesh world-space bounds (computed during load) */
    float     bounds_min[3];
    float     bounds_max[3];

    /* Object-space bounds. Used to bound expanded instances without
     * re-transforming every shared prototype vertex per instance. */
    float     local_bounds_min[3];
    float     local_bounds_max[3];

    /* Fallback displayColor (used if colors == NULL) */
    float     display_color[3];
    int       has_display_color;

    /* Material assignment (-1 = no material) */
    int       material_index;

    /* Instancing: index of prototype mesh in meshes[] array.
     * Equal to own index if this IS the prototype or non-instanced.
     * When prototype_idx != own index, positions/normals/indices
     * are shared pointers (not separately allocated). */
    int       prototype_idx;

    /* Meshes under a PointInstancer prototype subtree are kept only as
     * shared geometry sources for expanded instances. They must not draw
     * standalone. */
    int       is_proto_only;

    /* Beauty/picking visibility, including dynamic point-instance masks. */
    int       visible;

    /* USD Gprim sidedness + authored winding (orientation == "leftHanded").
     *
     * This used to say "Hydra/Storm culls backfaces when doubleSided=false;
     * ovgl mirrors that". It does not, and ovgl did not mirror it: measured
     * with `usdrecord --renderer GL` on the same wrap USDA and camera, Storm
     * DRAWS the away-facing single-sided face, as does official ovrtx 0.4.
     * UsdGeomGprim only permits the cull as an optimization. So ovgl no
     * longer culls by default either -- double_sided now feeds nothing but
     * the opt-in OVGL_BACKFACE_CULL path (ovgl.cpp::apply_mesh_sidedness),
     * where it still suppresses the cull per its USD meaning. */
    int       double_sided;
    int       front_face_cw;

} SceneMesh;

/* One authored 3D Gaussian splat.  The values follow the
 * ParticleField3DGaussianSplat USD contract: position/scale are local to the
 * field prim, orientation is a real-first quaternion (w,x,y,z), opacity is
 * linear, and radiance_dc is the degree-zero RGB spherical-harmonic
 * coefficient. Higher SH bands are stored on SceneGaussianField in the USD
 * coefficient-major RGB layout and evaluated against the active camera. */
typedef struct {
    float position[3];
    float scale[3];
    float orientation_wxyz[4];
    float opacity;
    float radiance_dc[3];
} SceneGaussianSplat;

typedef struct {
    SceneGaussianSplat* splats;
    /* Optional packed RGB SH coefficients for degree > 0: splat-major,
     * then coefficient-major, then RGB. Degree-zero stays in radiance_dc. */
    float*              radiance_sh;
    uint32_t            count;
    int                 sh_degree;
    int                 visible;
    double              world_xform[16];
    float               bounds_min[3];
    float               bounds_max[3];
    char*               path;
} SceneGaussianField;

/* BasisCurves topology. Mirrors USD's `basis`/`type`/`wrap` token
 * tuple. The renderer in phase 2 only consumes `type=cubic`,
 * `basis=bezier`, `wrap=nonperiodic`; the others are loaded (so
 * bounds + the prim count are right) but skipped at patch-emission
 * time with a single dedup'd warning. */
typedef enum {
    CURVE_BASIS_BEZIER     = 0,
    CURVE_BASIS_BSPLINE    = 1,
    CURVE_BASIS_CATMULLROM = 2,
    CURVE_BASIS_LINEAR     = 3   /* type=linear, basis ignored */
} SceneCurveBasis;

typedef enum {
    CURVE_WRAP_NONPERIODIC = 0,
    CURVE_WRAP_PERIODIC    = 1,
    CURVE_WRAP_PINNED      = 2
} SceneCurveWrap;

typedef struct {
    /* Per-CV data in object space. The curve shader applies world_xform
     * through the per-curve model UBO so transformed tangents/normals stay
     * consistent with transformed positions. */
    float*    cvs;             /* float[nv * 3] */
    float*    widths;          /* float[nv] — per-CV after fan-out */
    float*    colors;          /* float[nv * 3] or NULL */
    int       nv;
    int       ncurves_in_prim; /* len(curveVertexCounts) — number of distinct curves */
    int*      curve_vertex_counts; /* int[ncurves_in_prim] for periodic/pinned wrap math */

    /* 4-CV-per-patch index buffer (uint32, pre-offset to absolute vertex
     * space at viewer-merge time). Built per Storm's _BuildCubicIndexArray. */
    uint32_t* patch_indices;
    int       npatches;

    /* World-space transform (row-major 4x4), applied by the renderer as a
     * per-curve model matrix. */
    double    world_xform[16];

    /* Per-curve world-space bounds. */
    float     bounds_min[3];
    float     bounds_max[3];

    /* Fallback displayColor (used if colors == NULL). */
    float     display_color[3];
    int       has_display_color;

    /* Topology metadata (from USD attributes). */
    SceneCurveBasis basis;
    SceneCurveWrap  wrap;
    int             type_is_cubic;  /* 1 = cubic, 0 = linear */

} SceneCurve;

/* Light kinds. Keep numeric values aligned with the Vulkan renderer so
 * debug captures and shader-side code can use the same conventions. */
#define SCENE_LIGHT_RECT     0
#define SCENE_LIGHT_DISTANT  1
#define SCENE_LIGHT_SPHERE   2

typedef struct {
    int       kind;             /* SCENE_LIGHT_* */

    /* World-space frame.
     *   RectLight/DiskLight: position is the emitter center; normal is the
     *     emit direction; u_axis/v_axis are world-space half-extents. Disks
     *     are approximated as equal-area rects.
     *   DistantLight: normal is the emit direction, light travels along
     *     -normal. u_axis/v_axis are unused.
     *   SphereLight: position is the center; u_axis[0] stores radius. */
    float     position[3];
    float     normal[3];
    float     u_axis[3];
    float     v_axis[3];

    /* UsdLuxLight-style authored properties. */
    float     color[3];
    float     intensity;        /* intensity * 2^exposure */
    int       normalize;
    float     angle_deg;
} SceneLight;

/* Point placements own only their pose and visibility. Geometry, materials,
 * UVs and paths remain on the prototype mesh. Selection identities are stored
 * separately, indexed after the ordinary mesh identities. */
typedef struct {
    double world_xform[16];
    uint32_t prototype_mesh;
    uint32_t visible;
} ScenePointInstance;

typedef struct {
    SceneMesh* meshes;
    int        nmeshes;
    SceneGaussianField* gaussian_fields;
    int                 ngaussian_fields;
    SceneCurve* curves;
    int         ncurves;

    ScenePointInstance* point_instances;
    uint32_t npoint_instances;
    /* CPU query envelopes. Resolve dirty bounds before reading; transform
     * publication may defer them when rendering has no CPU bounds consumer. */
    float point_bounds_min[3];
    float point_bounds_max[3];
    int point_bounds_dirty;

    /* Scene bounds (world space) */
    float      bounds_min[3];
    float      bounds_max[3];
    int        bounds_dirty;

    /* Authored up axis: 0 = X, 1 = Y (USD default), 2 = Z (Omniverse /
     * Isaac Sim convention). Detected from `upAxis` stage metadata when
     * present, otherwise inferred from bounds shape. The viewer reads
     * this to set the Camera's frame of reference; the scene itself is
     * left in its authored coordinates (no Y-up rotation). */
    int        up_axis;
    int        has_authored_light;  /* any active USD light prim, including DomeLight */
    SceneLight* lights;             /* RectLight/DistantLight/SphereLight */
    int        nlights;

    /* USD UsdLuxDomeLight metadata (first active DomeLight wins, matching
     * Hydra). dome_hdr_path[0] == '\0' means no authored HDR texture.
     *
     * These fields existed from the beginning and NOTHING ever wrote them:
     * ovgl_scene.cpp hardcoded dome_intensity = 1.0f and no code path ever
     * looked at a DomeLight prim, so an authored dome contributed exactly
     * zero. Measured on assets/robot_ground_scene.usda (DomeLight 900 +
     * DistantLight 1200) at matched framing: deactivating the dome, doubling
     * its intensity, 10x-ing it and recolouring it pure red all produced a
     * BIT-IDENTICAL ovgl frame (MAE 0.000, max 0, 0.00% px) in both the
     * attach and file lanes, while official ovrtx 0.4 moved 100% of pixels on
     * every one of the four. The sky was (0,0,0) exactly over all 252,166
     * background pixels against official's (222,223,225).
     *
     * ovgl_scene.cpp::read_scene_dome now fills them and ovgl.cpp turns them
     * into the renderer's environment. `has_dome` is the authored-ness flag:
     * intensity 0 is a legal authoring that means "black dome", which is NOT
     * the same as no dome at all (the latter keeps the synthetic headlight
     * rig). */
    int        has_dome;
    /* Active, visible UsdLux lights whose schema this renderer cannot
     * evaluate (DiskLight, CylinderLight -- there is no GpuLight::kind for
     * either). ovgl.cpp refuses to let a DomeLight replace the synthetic
     * fill rig while this is non-zero: a scene whose key light is invisible
     * to the renderer is not a scene the dome can light on its own. */
    int        nlights_unsupported;
    char       dome_hdr_path[512];
    float      dome_intensity;      /* inputs:intensity * 2^inputs:exposure */
    float      dome_color[3];       /* inputs:color, default (1,1,1) */
    float      dome_rotation_y;     /* degrees, future xform plumbing */

    /* Arena memory (opaque, freed by scene_free) */
    void*      _arena;

    /* Keep stage handle alive for zero-copy pointers */
    void*      _stage;

    int        _meshes_heap;

    /* Opaque holder of shared renderer-owned PointInstancer factors and version
     * stamps for the lazy double-world cache in point_instances. No duplicate
     * world array is retained. Kept independently of
     * source-query acceleration so a failed/reset refresh cannot discard the
     * last published scene. Managed only through point_instance_transforms.h
     * and released by ovgl_scene_free; shallow Scene views do not own it. */
    void* point_instance_factors;
} Scene;

#ifdef __cplusplus
}
#endif

#endif /* OVR_PROVIDER_COLLECTION_SCENE_H */
