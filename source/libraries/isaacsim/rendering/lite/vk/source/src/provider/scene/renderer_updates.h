// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include "provider/renderer_interface.h"
#include <ovstage/ovstage.h>
#include <cstddef>
#include <cstdint>
#include <ovr/host_byte_storage.h>

namespace ovr::scene {
class TransformState;
class VisibilityState;
}

// A standalone allocator, not a renderer borrow. Source workers may hold it
// while copying a sealed public read; initial collection need not wait for GPU
// initialization, and unsupported/closed allocators retain the vector path.
std::shared_ptr<ovr::ImmutableByteAllocator> ovr_scene_byte_allocator(ovgl_renderer_t*);

// Private stage-to-renderer retained-record seam. These are not OVRTX extensions.
extern "C" {
int ovr_visit_scene_transforms(ovgl_renderer_t*,
    void (*)(void*, const char*, const double*, const float*, const float*, const float*, const float*, bool),
    void*);
bool ovr_visit_world_consumers(ovgl_renderer_t*, void (*)(void*, const char*), void*);
uint64_t ovr_world_consumer_revision(ovgl_renderer_t*);
// Dependency discovery only; these do not grant direct-publication readiness.
// Revision 0 means unavailable. Nonzero revisions describe retained membership
// for this renderer, not freshness of upstream hierarchy/attribute values.
// Callers serialize discovery with scene updates and retain no callback string.
// Prototype revision is also zero when there are no point instances; ordinary
// scenes already use their own direct world-publication path.
// Prototype local paths include missing namespace intermediates and the entire
// mesh-to-root chain, regardless of the current reset-stack value.
uint64_t ovr_prototype_local_consumer_revision(ovgl_renderer_t*);
bool ovr_visit_prototype_local_consumers(ovgl_renderer_t*, void (*)(void*, const char*), void*);
// Includes ordinary/prototype mesh sources, lights/domes and retained point
// instancers. Product cameras must be added by the caller. Unsupported Gaussian
// fields or unavailable point membership refuse discovery. Paths are unique.
uint64_t ovr_retained_world_consumer_revision(ovgl_renderer_t*);
bool ovr_visit_retained_world_consumers(ovgl_renderer_t*, void (*)(void*, const char*), void*);
void ovr_set_direct_scene(ovgl_renderer_t*, const ovr::scene::TransformState*,
    const ovr::scene::VisibilityState*, const uint32_t*, size_t, bool);
bool ovr_direct_scene_ready(ovgl_renderer_t*, uint64_t);
int ovr_publish_direct_scene(ovgl_renderer_t*, ovstage_ordinal_t, bool);
bool ovr_direct_lights_ready(ovgl_renderer_t*, const ovr::scene::TransformState*);
}
