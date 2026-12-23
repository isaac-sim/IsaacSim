// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "scene_read_context.h"
#include "ovgl_scene.h"
#include "provider/scene/selection_identity.h"
#include <array>
#include <vector>

// One caller-owned read authority for the entire synchronous expansion.
int ovr_expand_point_instancers(const ovr::source::SceneReadContext& source,
    Scene* scene, std::vector<ovr::scene::SelectionIdentity>* identities);

void ovr_refresh_point_instance_bounds(Scene& scene);

// Only for an admitted pose/transform window with unchanged instance topology.
// Produces one world per compact placement.
// All payloads and placements are validated before the caller publishes them.
bool ovr_point_instance_worlds(const ovr::source::SceneReadContext& source,
    const Scene& scene, const std::vector<ovr::scene::SelectionIdentity>& identities,
    std::vector<std::array<double,16>>& worlds);
