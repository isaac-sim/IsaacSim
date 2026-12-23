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

/* Build the GL renderer's in-memory Scene from an OVStage instance.
 * The loader reads supported geometry, transforms, and display attributes through
 * the public OVStage API and fills the internal GL Scene representation. */
#pragma once

#include "gl/Gpu.h" /* GpuMaterialParams */
#include "gl/Scene.h" /* Scene (the GL draw input) */

#include <ovstage/ovstage.h> /* ovstage_instance_t, ovstage_ordinal_t */

#ifdef __cplusplus
extern "C"
{
#endif

    /** @brief Build a scene's geometry and initial transforms from the stage at an ordinal.
     * @details Reads live Mesh, Cube, Sphere, Cylinder, Cone, Capsule and Plane prims, expands point instancers, and
     * reads materials, textures, lights and the dome light. Frees any prior contents of the scene first. Call once and
     * on topology changes; use liteGlSceneRefreshXforms() for per-frame transform updates.
     * @param[in] stage Stage to read.
     * @param[in] ordinal Sealed ordinal to read.
     * @param[in,out] out Scene to replace.
     * @return 1 on success; 0 on failure with liteGlSceneLastError() set.
     */
    int liteGlSceneBuild(ovstage_instance_t* stage, ovstage_ordinal_t ordinal, Scene* out);

    /** @brief Re-read the world matrices of the meshes already in a scene and update their transforms and bounds.
     * @details Keys meshes by SceneMesh::path. Reads no geometry and allocates no meshes. Assumes the topology is
     * unchanged since the last liteGlSceneBuild(); rebuild when prims are added or removed.
     * @param[in] stage Stage to read.
     * @param[in] ordinal Sealed ordinal to read.
     * @param[in,out] s Scene to update.
     * @return 1 on success; 0 on failure with liteGlSceneLastError() set.
     */
    int liteGlSceneRefreshXforms(ovstage_instance_t* stage, ovstage_ordinal_t ordinal, Scene* s);

    /** @brief Apply dense or indexed resident mesh worlds and update affected bounds.
     * @details The caller supplies already-composed matrices and validates hierarchy and instance dependencies.
     * @param[in,out] s Scene to update.
     * @param[in] meshIndices Resident mesh indices, or null for dense mesh order.
     * @param[in] worldMatrices Row-major 4x4 world matrices, 16 values per supplied row.
     * @param[in] meshCount Number of rows. A nonempty dense update must include every resident mesh.
     * @return 1 on success; 0 with liteGlSceneLastError() set and the scene unchanged when an index, count or matrix
     * value is invalid.
     */
    int liteGlSceneApplyXforms(Scene* s, const int32_t* meshIndices, const double* worldMatrices, size_t meshCount);

    /** @brief Re-read the authored USD lights at an ordinal into the list returned by liteGlSceneLights().
     * @details Lights store their composed world pose, so a transform edit that moves a light or one of its ancestors
     * requires this refresh alongside liteGlSceneRefreshXforms(). Serialize with liteGlSceneBuild(); both write the
     * same global light state.
     * @param[in] stage Stage to read.
     * @param[in] ordinal Sealed ordinal to read.
     * @return 1 on success; 0 on failure with liteGlSceneLastError() set, in which case the caller should rebuild.
     */
    int liteGlSceneRefreshLights(ovstage_instance_t* stage, ovstage_ordinal_t ordinal);

    /** @brief Re-read the dome light and the unsupported-light count of a scene at an ordinal.
     * @details Updates the scene's dome fields (hasDome, domeHdrPath, domeIntensity, domeColor, domeRotationY) and
     * nlightsUnsupported as a full rebuild would; both feed the environment lighting. The dome fields are reset to the
     * UsdLux defaults first, so a dome that was deleted or made invisible turns the environment off. Leaves the rest of
     * the scene unchanged. Serialize with liteGlSceneBuild().
     * @param[in] stage Stage to read.
     * @param[in] ordinal Sealed ordinal to read.
     * @param[in,out] s Scene to update.
     * @return 1 on success; 0 on failure with liteGlSceneLastError() set, in which case the caller should rebuild.
     */
    int liteGlSceneRefreshDome(ovstage_instance_t* stage, ovstage_ordinal_t ordinal, Scene* s);

    /** @brief Return whether the scene holds point-instancer state that only a full rebuild can update.
     * @param[in] s Scene to inspect; may be null.
     * @return 1 when a mesh is prototype-only or a point-instancer clone; 0 otherwise or for a null or empty scene.
     */
    int liteGlSceneRequiresPointInstancerRebuild(const Scene* s);

    /** @brief Re-read the shader constants of each mesh's bound material into a caller-owned material array.
     * @details Writes each mesh's re-resolved material into the slot that SceneMesh::materialIndex selects, so the
     * caller can re-upload materials without touching geometry. Does not modify the material list returned by
     * liteGlSceneMaterials(). Meshes without a bound material keep their displayColor-derived entry. Re-reading a
     * material can add textures to the list returned by liteGlSceneTextures() or clear an existing texture's isSrgb
     * flag. Serialize with liteGlSceneBuild().
     * @param[in] stage Stage to read.
     * @param[in] ordinal Sealed ordinal to read.
     * @param[in] s Scene whose meshes select the material slots.
     * @param[in,out] materials Material array to update, indexed by SceneMesh::materialIndex.
     * @param[in] nmaterials Number of entries in materials.
     * @param[in] paths Mesh paths to refresh, or null for every mesh.
     * @param[in] pathCount Number of paths.
     * @return 1 on success; 0 with liteGlSceneLastError() set when an argument is null or nmaterials is not positive, a
     * material cannot be re-read, or a re-read material's texture indices differ from the existing slot's. The caller
     * must then rebuild.
     */
    int liteGlSceneRefreshMaterials(ovstage_instance_t* stage,
                                    ovstage_ordinal_t ordinal,
                                    const Scene* s,
                                    GpuMaterialParams* materials,
                                    int nmaterials,
                                    const char* const* paths,
                                    size_t pathCount);

    /** @brief Free the mesh payloads and mesh array allocated by liteGlSceneBuild() and zero the scene.
     * @param[in,out] s Scene to free; may be null.
     */
    void liteGlSceneFree(Scene* s);

    /** @brief Return the PBR materials of the last liteGlSceneBuild(), one per SceneMesh in mesh order.
     * @details Reads bound UsdPreviewSurface, supported MDL, and direct-constant USD MaterialX Standard Surface or
     * OpenPBR terminals, and falls back to displayColor when a prim has no material. SceneMesh::materialIndex indexes
     * this list. Valid until the next liteGlSceneBuild().
     * @param[out] outMaterials Receives the first material; may be null.
     * @return Number of materials.
     */
    int liteGlSceneMaterials(const GpuMaterialParams** outMaterials);

    /** @brief Return the decoded RGBA8 textures of the last liteGlSceneBuild(), indexed by
     * GpuMaterialParams::texIndices.
     * @details The pixels are owned by the scene loader and valid until the next liteGlSceneBuild() or
     * liteGlSceneRefreshMaterials().
     * @param[out] outTextures Receives the first texture; may be null.
     * @return Number of textures; 0 when nothing is textured.
     */
    int liteGlSceneTextures(const GpuTextureData** outTextures);

    /** @brief Return the authored DistantLight, RectLight and SphereLight lights of the last build or light refresh.
     * @details Empty when the scene has no supported lights; the renderer then keeps its image-based or fallback
     * lighting.
     * @param[out] outLights Receives the first light; may be null.
     * @return Number of lights.
     */
    int liteGlSceneLights(const GpuLight** outLights);

    /** @brief RectLight half extents that scale a light's world pose. */
    typedef struct LiteGlSceneLightFrame
    {
        /** @brief Half width in stage units. */
        float halfWidth;
        /** @brief Half height in stage units. */
        float halfHeight;
    } LiteGlSceneLightFrame;

    /** @brief Return one frame per liteGlSceneLights() entry, in the same order.
     * @param[out] count Receives the number of frames; must not be null.
     * @return First frame, valid until the next build or light refresh.
     */
    const LiteGlSceneLightFrame* liteGlSceneLightFrames(size_t* count);

    /** @brief Return the prim path of a liteGlSceneLights() entry.
     * @param[in] index Light index.
     * @return Path owned by the scene loader and valid until the next build or light refresh, or NULL out of range.
     */
    const char* liteGlSceneLightPath(int index);

    /** @brief Store a row-major world pose in a light as the build does.
     * @details Sets the position and emission normal and, for a RectLight, the scaled edge axes. Other fields are left
     * unchanged.
     * @param[in,out] light Light to update.
     * @param[in] frame RectLight half extents.
     * @param[in] world Row-major 4x4 world matrix.
     */
    void liteGlSceneSetLightWorld(GpuLight* light, const LiteGlSceneLightFrame* frame, const double world[16]);

    /** @brief Return the message of the last failed scene call; owned by the scene loader. */
    const char* liteGlSceneLastError(void);

#ifdef __cplusplus
}
#endif
