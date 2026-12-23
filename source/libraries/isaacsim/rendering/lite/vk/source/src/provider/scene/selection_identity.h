// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "ovgl_scene.h"
#include <cstdint>
#include <string>
#include <vector>

namespace ovr::scene {
// Owned by the renderer, indexed by ordinary mesh followed by compact placement.
// Geometry paths remain
// untouched: they identify prototype material and transform sources.
struct SelectionIdentity {
  std::string ownerPath;
  int64_t authoredInstanceId{};
  uint32_t instanceIndex{};
  bool pointInstance{};
};
}
int ovr_scene_build_selection(ovstage_instance_t*, ovstage_ordinal_t, Scene*,
                             std::vector<ovr::scene::SelectionIdentity>&, bool minimalMaterials = false);
int ovr_expand_point_instancers(ovstage_instance_t*, ovstage_ordinal_t, Scene*,
                               std::vector<ovr::scene::SelectionIdentity>*);
