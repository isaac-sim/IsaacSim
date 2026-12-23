// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include "gl_core/gpu.h"
#include <functional>
#include <memory>
#include <ovr/mdl/material.h>
#include <vector>
namespace ovr::materials {
struct PreparedTexture {
  std::string key;
  unsigned width{}, height{};
  std::shared_ptr<const std::vector<uint8_t>> pixels;
};
struct PreparedMaterial {
  GpuMaterialParams params{};
  // params.tex_indices refer to this table until scene registration remaps
  // them.
  std::vector<std::shared_ptr<const PreparedTexture>> textures;
};
enum class TextureEncoding { Linear, TangentNormal, GgxAlpha };
using TextureSink = std::function<int(const mdl::BakedValue &,
                                      const std::string &, TextureEncoding)>;
// Translate owned linear PBR results to the scene reader's legacy handoff.
// The renderer and its shaders never include MDL SDK types. Nonuniform specular
// and coating channels must share an extent. Invalid RGBA storage or incompatible
// packed extents throw before any sink calls; uniform channels need no image.
void uploadMaterial(const mdl::MaterialArtifact &, GpuMaterialParams &,
                    const TextureSink &);
} // namespace ovr::materials
