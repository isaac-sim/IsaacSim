// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "direct_scene.h"

struct PrototypeWorldFallback : std::runtime_error {
    using std::runtime_error::runtime_error;
};

// These value edits cannot change the retained renderer's consumer membership.
bool prototype_world_value_changes(const ovr::source::SceneReadContext& source,
    const std::map<std::string, std::vector<std::string>>& changes);

// The caller first refreshes current native worlds and proves a complete public
// value window with unchanged snapshot membership. No source parent graph is
// retained: only prototype locals that require backsolve read current parents.
PreparedDirectTransforms prepare_prototype_worlds(be_ctx* be,
    ovstage_ordinal_t ordinal, PulledScene& scene, PulledScene& delta,
    std::map<std::string, std::vector<std::string>>& changes, bool& inputs_changed,
    const ovr::source::NativeInstances& instances,
    const char* const* products, size_t product_count);

// Same interpretation and public reads, publishing only selected prototype
// inputs into the numeric owner. No named scene mirror is constructed.
PreparedDirectTransforms prepare_prototype_worlds(be_ctx* be,
    ovstage_ordinal_t ordinal, ovr::source::NumericSnapshotRead& scene, PulledScene& delta,
    std::map<std::string, std::vector<std::string>>& changes, bool& inputs_changed,
    const ovr::source::NativeInstances& instances,
    const char* const* products, size_t product_count);
