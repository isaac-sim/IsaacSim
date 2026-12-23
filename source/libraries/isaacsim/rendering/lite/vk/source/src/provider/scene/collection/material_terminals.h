// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES.
// All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <string>
#include <unordered_map>
#include <vector>

namespace ovr::source { class SceneReadContext; }
namespace ovr::provider::collection {

class MaterialBindingMemo;
std::string bound_material_path(const ovr::source::SceneReadContext&, const std::string& prim,
    const std::unordered_map<std::string, std::string>& subset_fallback, MaterialBindingMemo&);

std::vector<std::string> material_shader_candidates(
    const ovr::source::SceneReadContext& context, const std::string& material);

// Select a populated terminal, or an actual child from this collection's
// schema census. Return empty for unresolved materials; never invent a path.
std::string material_shader_path(
    const ovr::source::SceneReadContext& context, const std::string& material,
    const std::unordered_map<std::string, std::string>& child_shaders);

} // namespace ovr::provider::collection
