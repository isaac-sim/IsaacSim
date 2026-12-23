// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "provider/source/scene_acquisition.h"
#include "provider/source/scene_read_context.h"
namespace ovr::provider::collection {
std::optional<ovr::source::AcquiredSceneBatch> acquire_deformation_inputs(
    const ovr::source::SceneReadContext&, const std::vector<std::string>& meshes);
}
