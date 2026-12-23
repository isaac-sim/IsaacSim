// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "gl_core/gpu.h"
#include <ovr/mdl/material.h>
#include <cstdint>
#include <string>
#include <vector>
#include <memory>
#include <optional>

namespace ovr::materials { struct CapturedMaterialStage; }

namespace ovr::materials {
// Owned output of one OVStage collection. The worker needs no stage, scene-reader
// scratch, or renderer objects after this handoff.
struct BackgroundMaterialJob {
  std::string shader;
  std::optional<mdl::MaterialSource> source;
  std::vector<uint32_t> materialSlots;
  float opacityThreshold{};
};
struct BackgroundMaterialTexture {
  uint32_t sceneIndex{};
  std::string path;
  bool srgb{};
  int maxDimension{};
};
struct BackgroundMaterialScene {
  size_t textureRetainedBudget{size_t{2048}*1024*1024};
  float sceneUnits{.01f};
  GpuMaterialParams bakeDefaults{};
  std::vector<BackgroundMaterialJob> jobs;
  std::shared_ptr<const CapturedMaterialStage> captured;
  // Authored maps are metadata during provisional collection. Only fallback
  // materials rejected by the translator need these images decoded later.
  std::vector<BackgroundMaterialTexture> textures;
};
} // namespace ovr::materials
