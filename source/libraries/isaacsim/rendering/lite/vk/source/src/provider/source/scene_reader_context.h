// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "scene_read_context.h"
#include "provider/scene/selection_identity.h"
#include "provider/scene/transform_changes.h"
#include <memory>
#ifdef OVR_BUILD_MDL
#include "provider/materials/background_materials.h"
#endif
namespace ovr::materials { class MaterialSystem; struct MaterialSlot; }
namespace ovr::source { class PointInstanceTransforms; }
namespace ovr::provider::collection { struct SceneAssemblyPlan; }

// Synchronous: the caller retains the source stage, dictionary and optional
// owned snapshot throughout construction. The resulting Scene owns payloads.
// Optional prepared acquisition decisions are consumed once after validating
// their stage, ordinal and profile; a failed build attempt also consumes them.
int ovr_scene_build_selection(const ovr::source::SceneReadContext& source, Scene*,
    std::vector<ovr::scene::SelectionIdentity>&, bool minimalMaterials = false,
    const ovr::source::SceneReadContext* viewportLights = nullptr,
    std::shared_ptr<ovr::materials::MaterialSystem>* materialSession = nullptr,
    std::vector<ovr::materials::MaterialSlot>* materialSlots = nullptr
#ifdef OVR_BUILD_MDL
    , ovr::materials::BackgroundMaterialScene* backgroundBake = nullptr
    , bool specializedMaterials = true
#endif
    , ovr::provider::collection::SceneAssemblyPlan* prepared = nullptr);

#include "provider/renderer_interface.h"
namespace ovr::provider {
struct SceneInputs {
    const ovr::source::SceneReadContext* context = nullptr;
    collection::SceneAssemblyPlan* prepared = nullptr;
};
}
// Borrowed only around synchronous rendering; returns the prior binding.
// Refreshes use the context; the first rebuild consumes the prepared plan.
extern "C" ovr::provider::SceneInputs ovr_set_scene_inputs(
    ovgl_renderer_t*, ovr::provider::SceneInputs);

int ovr_scene_refresh_xforms(const ovr::source::SceneReadContext&, Scene*,
    const std::vector<ovr::scene::SelectionIdentity>* identities = nullptr,
    ovr::source::PointInstanceTransforms* retained = nullptr,
    bool* transformsChanged = nullptr,
    ovr::scene::TransformChanges* changes = nullptr, bool deferBounds = false,
    bool deferWorlds = false, bool preferPacked = false, bool rawPoseInputs = false,
    const char* const* boundedRoots = nullptr, size_t boundedRootCount = 0);
// boundedRoots (non-null, possibly zero roots) certifies that mesh worlds can
// have changed only at or below those subtree roots. Only those meshes are
// re-read; a selection above a quarter of the scene reads every mesh.
// Must precede CPU aggregate-bound reads after deferred transform publication.
// No source reads; resolves from the current owned scene.
void ovr_scene_resolve_bounds(Scene*,
    ovr::source::PointInstanceTransforms* retained = nullptr);
int ovr_scene_refresh_lights(const ovr::source::SceneReadContext&,
    const ovr::source::SceneReadContext* viewportLights);
int ovr_scene_refresh_dome(const ovr::source::SceneReadContext&, Scene*);

// After renderer-owned geometry publication, discard collection-only streams.
// Metadata remains valid for transform/material updates; rebuilds recollect data.
// Returns requested allocation bytes released (not process RSS).
size_t ovr_scene_release_geometry(Scene*);

// Last published ordinal of the private stage, independent of retained-scene revisions.
extern "C" void ovr_set_viewport_read_ordinal(ovgl_renderer_t*, ovstage_ordinal_t);
