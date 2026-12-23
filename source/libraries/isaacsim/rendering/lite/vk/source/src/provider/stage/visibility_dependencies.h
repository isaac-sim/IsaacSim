// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "provider/source/scene_attributes.h"
#include <map>
#include <string>
#include <string_view>
#include <vector>

namespace ovr::provider::stage {
// Keep the dependency names shared with prepare_direct_visibility. It reads
// these exact columns (there are no visibility/purpose aliases) and namespace
// ancestry. Deleted, empty and newly authored values are dependencies too;
// the complete effective window records their names independently of payload.
using ovr::source::visibilityAttribute;
using ovr::source::purposeAttribute;

inline bool visibilityInputsUnchanged(
        const std::map<std::string, std::vector<std::string>>& changes) {
    for (const auto& [path, attributes] : changes)
        for (const auto& attribute : attributes) {
            const std::string_view name = attribute;
            if (name == visibilityAttribute || name == purposeAttribute ||
                name == "usd-parent" || name == "usd-path" ||
                name == "usd-prim-type" || name == "usd-schemas") return false;
        }
    // This checks value dependencies only. The caller must independently prove
    // complete history, unchanged membership/parents and the same generation.
    return true;
}
} // namespace ovr::provider::stage
