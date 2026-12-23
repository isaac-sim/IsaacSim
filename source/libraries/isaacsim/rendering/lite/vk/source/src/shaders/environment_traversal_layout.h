// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#ifndef OVR_ENVIRONMENT_TRAVERSAL_LAYOUT_H
#define OVR_ENVIRONMENT_TRAVERSAL_LAYOUT_H
// Two diagnostic stages (coarse fragment and queued compute), 64-bit counters.
// Appended after the existing per-pixel flags; never present without profiling.
#define OVR_ENVIRONMENT_TRAVERSAL_COUNTERS 25u
#define OVR_ENVIRONMENT_TRAVERSAL_STAGES 2u
#define OVR_ENVIRONMENT_TRAVERSAL_WORDS (2u * OVR_ENVIRONMENT_TRAVERSAL_COUNTERS * OVR_ENVIRONMENT_TRAVERSAL_STAGES)
#ifdef __cplusplus
#include <array>
namespace ovr::detail {
inline constexpr std::array<const char *, OVR_ENVIRONMENT_TRAVERSAL_COUNTERS>
    environmentTraversalNames{
        "evaluations", "diffuse", "specular", "coat", "map_calls", "rays",
        "horizon_rejects", "parallel_fallbacks", "outside", "plane_probes",
        "plane_hits", "walk_steps", "leaves", "depth_queries", "bounds_queries",
        "exhausted", "walk_hits", "walk_misses", "empty_samples", "self_planes",
        "walk_0_7", "walk_8_31", "walk_32_127", "walk_128_plus", "max_walk"};
}
#endif
#endif
