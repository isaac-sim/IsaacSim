// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES.
// All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "provider/source/scene_read_context.h"
#include <unordered_map>
#include "provider/source/scene_acquisition.h"

namespace ovr::provider::collection {

std::vector<ovr::source::SceneReadRequest> plan_display_properties(
    const std::vector<std::string>&, const ovr::source::NativeInstances&);
// Match production display reads: local color/sidedness/orientation and
// inherited opacity (including interpolation/index metadata). Ancestor paths
// are deduplicated; both logical opinions and native prototype storage are read.
std::optional<ovr::source::AcquiredSceneBatch> acquire_display_properties(
    ovstage_instance_t*, ovstage_ordinal_t, const std::vector<std::string>&,
    const ovr::source::NativeInstances&);

// One immutable collection owns this reader. Complete snapshot column owners
// identify logical ancestors without duplicating their long path strings.
// Live reads retain ordinary traversal; no memo survives a collection/ordinal.
class DisplayOpacityReader {
    ovr::source::SceneReadContext source_;
    std::unordered_map<const void*, float> inherited_;
public:
    explicit DisplayOpacityReader(ovr::source::SceneReadContext source) : source_(std::move(source)) {}
    // Fallback-only opacity; topology-dependent variation needs a vertex stream.
    float read(const std::string& prim);
    size_t cachedAncestors() const { return inherited_.size(); }
};

} // namespace ovr::provider::collection
