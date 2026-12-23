// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include <utility>
#include <vector>
namespace ovr::source { class SceneReadContext; }
namespace ovr::materials { struct CapturedMaterialStage; }
namespace ovr::provider::collection {
std::shared_ptr<const ovr::materials::CapturedMaterialStage>
capture_mdl_inputs(const ovr::source::SceneReadContext&,
                   const std::vector<std::pair<std::string,uint32_t>>& slots);
}
