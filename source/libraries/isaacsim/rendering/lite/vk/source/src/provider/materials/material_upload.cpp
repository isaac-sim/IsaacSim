// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "material_upload.h"
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
namespace ovr::materials {
void uploadMaterial(const mdl::MaterialArtifact &material,
                    GpuMaterialParams &out, const TextureSink &sink) {
  using namespace mdl;
  // Validate before calling the sink: packed channels are read here, before
  // the sink's image conversion can validate their storage. Uniform channels
  // have no pixel dependency and do not contribute to the packed extent.
  for (const auto &value : material.values) {
    if (value.pixels().empty())
      continue;
    if (!value.width || !value.height ||
        size_t(value.width) >
            std::numeric_limits<size_t>::max() / value.height / 4 ||
        value.pixels().size() != size_t(value.width) * value.height * 4)
      throw std::invalid_argument("MDL bake has an invalid RGBA extent");
  }
  unsigned packedWidth = 0, packedHeight = 0;
  for (const auto channel :
       {Channel::Specular, Channel::Coat, Channel::CoatRoughness}) {
    const auto &value = material[channel];
    if (value.pixels().empty())
      continue;
    if (packedWidth &&
        (value.width != packedWidth || value.height != packedHeight))
      throw std::invalid_argument(
          "MDL packed channels have incompatible image extents");
    packedWidth = value.width;
    packedHeight = value.height;
  }
  auto apply = [&](Channel channel, int slot, float *constant,
                   unsigned components) {
    const auto &value = material[channel];
    if (!value.pixels().empty()) {
      out.tex_indices[slot] =
          sink(value,
               std::to_string(value.imageId) + ":" +
                   std::to_string(unsigned(channel)),
               channel == Channel::Normal      ? TextureEncoding::TangentNormal
               : channel == Channel::Roughness ? TextureEncoding::GgxAlpha
                                               : TextureEncoding::Linear);
      if (constant)
        std::copy_n(value.scale.begin(), components, constant);
    } else if (constant)
      std::copy_n(value.constant.begin(), components, constant);
  };
  apply(Channel::BaseColor, 0, out.base_color, 3);
  apply(Channel::Roughness, 2, &out.roughness, 1);
  out.roughness = std::sqrt(std::clamp(out.roughness, 0.f, 1.f));
  apply(Channel::Metallic, 3, &out.metallic, 1);
  apply(Channel::Emission, 4, out.emissive_color, 3);
  apply(Channel::Opacity, 6, &out.opacity, 1);
  const auto &normal = material[Channel::Normal];
  if (!normal.pixels().empty() || std::abs(normal.constant[0]) > 1e-6f ||
      std::abs(normal.constant[1]) > 1e-6f ||
      std::abs(normal.constant[2] - 1) > 1e-6f)
    out.tex_indices[1] =
        sink(normal, std::to_string(normal.imageId) + ":normal",
             TextureEncoding::TangentNormal);
  out.specular_color[0] = material[Channel::Specular].constant[0];
  out.clearcoat = material[Channel::Coat].constant[0];
  out.clearcoat_roughness = std::sqrt(
      std::clamp(material[Channel::CoatRoughness].constant[0], 0.f, 1.f));
  const auto &specular = material[Channel::Specular];
  const auto &coat = material[Channel::Coat];
  const auto &coatRoughness = material[Channel::CoatRoughness];
  if (packedWidth) {
    BakedValue packed;
    packed.width = packedWidth;
    packed.height = packedHeight;
    const size_t texels = size_t(packedWidth) * packedHeight;
    std::vector<float> packedPixels(texels * 4);
    for (size_t i = 0; i < texels; ++i) {
      packedPixels[i * 4] = specular.pixels().empty()
                                ? specular.constant[0]
                                : specular.pixels()[i * 4];
      packedPixels[i * 4 + 1] =
          coat.pixels().empty() ? coat.constant[0] : coat.pixels()[i * 4];
      packedPixels[i * 4 + 2] = std::sqrt(std::clamp(
          coatRoughness.pixels().empty() ? coatRoughness.constant[0]
                                         : coatRoughness.pixels()[i * 4],
          0.f, 1.f));
      packedPixels[i * 4 + 3] = 1;
    }
    packed.storage =
        std::make_shared<const std::vector<float>>(std::move(packedPixels));
    out.tex_indices[7] = sink(
        packed,
        std::to_string(specular.imageId) + ":" + std::to_string(coat.imageId) +
            ":" + std::to_string(coatRoughness.imageId) + ":pbr",
        TextureEncoding::Linear);
  }
  // Conversion publishes top-down images, matching authored texture maps.
  // Material publication must not change the geometry's texture coordinates.
  out.v_flip = 0;
  out.roughness_texture_channel = out.metallic_texture_channel = 0;
  out.roughness_tex_scale = 1;
  out.emissive_color[3] = 1;
}
} // namespace ovr::materials
