// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "provider/source/scene_acquisition.h"
#include "scene_assembly_plan.h"
namespace ovr::source { class NativeInstances; }
namespace ovr::provider::collection {
// Compose source acquisition at one synchronized ordinal. The returned partial
// snapshot records exact coverage; unsupported/missing dependencies must fail
// ordinary collection rather than silently become default values. Optional
// prepared decisions publish only on success; assembly consumes them once.
std::optional<ovr::source::AcquiredSceneBatch> acquire_scene_inputs(
    ovstage_instance_t*, ovstage_ordinal_t, const ovr::source::NativeInstances&,
    bool minimal, ovr::source::SourcePathIds* = nullptr, SceneAssemblyPlan* = nullptr);
}
