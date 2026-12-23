// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "provider/gl_core/gpu.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <optional>

namespace ovr::materials {
// Material choices currently applied during geometry conversion. Keep their
// interpretation shared with late publication: different parameter spellings
// can produce the same vertex inputs (zero/zero denotes identity, for example).
class MaterialVertexInputs {
public:
  explicit MaterialVertexInputs(const GpuMaterialParams& material)
      : divisors_{material.udim_scale_u > 0 ? material.udim_scale_u : 1.f,
                  material.udim_scale_v > 0 ? material.udim_scale_v : 1.f},
        scale_{material.mdl_uv_transform[0], material.mdl_uv_transform[1]},
        offset_{material.mdl_uv_transform[2], material.mdl_uv_transform[3]},
        flipV_(material.v_flip != 0),
        vertexColor_(material.use_vertex_color && material.tex_indices[0] < 0),
        projected_(material.uv_projection > 0) {
    if (scale_[0] == 0 && scale_[1] == 0) scale_ = {1, 1};
    if (material.uv_affine_set) affine_ = std::to_array(material.uv_affine);
  }

  bool usesVertexColor() const noexcept { return vertexColor_; }

  // Preserve the original operation order, including the convention for
  // meshes without UVs. Such meshes start at resident (0,0), not authored (0,0).
  std::array<float, 2> residentUv(const float* authored) const noexcept {
    std::array<float, 2> uv{};
    if (authored) {
      float s = authored[0], t = authored[1];
      if (affine_) {
        const auto &a = *affine_;
        s = a[0] * authored[0] + a[1] * authored[1] + a[2];
        t = a[3] * authored[0] + a[4] * authored[1] + a[5];
      }
      uv = {s / divisors_[0], (1 - t) / divisors_[1]};
    }
    for (size_t c = 0; c < 2; ++c) uv[c] = uv[c] * scale_[c] + offset_[c];
    if (flipV_) uv[1] = 1 - uv[1];
    return uv;
  }

  bool projected() const noexcept { return projected_; }

  // project_uvw materials: UV set zero from the position, by the normal's
  // dominant axis (MDL base::projection_cubic): x -> (y, z), y -> (x, z),
  // z -> (x, y), each signed so a face reads its texture unmirrored. The
  // material's own texture transform then applies as to authored UVs.
  std::array<float, 2> residentUv(const float* authored, const float* position,
                                  const float* normal) const noexcept {
    if (!projected_ || !position) return residentUv(authored);
    const float n[3]{normal ? normal[0] : 0.f, normal ? normal[1] : 0.f, normal ? normal[2] : 1.f};
    const float ax = std::abs(n[0]), ay = std::abs(n[1]), az = std::abs(n[2]);
    float st[2];
    if (ax >= ay && ax >= az) { st[0] = n[0] >= 0 ? position[1] : -position[1]; st[1] = position[2]; }
    else if (ay >= az) { st[0] = n[1] >= 0 ? -position[0] : position[0]; st[1] = position[2]; }
    else { st[0] = n[2] >= 0 ? position[0] : -position[0]; st[1] = position[1]; }
    return residentUv(st);
  }

  // Common/generated evaluators consume authored coordinates. No inverse can
  // recover a collapsed UV axis. A resident vertex-color multiplier also needs
  // separate handling before an evaluator can own the material's base color.
  std::optional<std::array<float, 4>> authoredUvFromResident() const noexcept {
    if (vertexColor_ || projected_ || affine_) return std::nullopt;
    const float sx = scale_[0] / divisors_[0];
    float sy = -scale_[1] / divisors_[1];
    const float ox = offset_[0];
    float oy = -sy + offset_[1];
    if (flipV_) { sy = -sy; oy = 1 - oy; }
    if (sx == 0 || sy == 0 || !std::isfinite(sx) || !std::isfinite(sy))
      return std::nullopt;
    const std::array<float, 4> result{1 / sx, 1 / sy, -ox / sx, -oy / sy};
    if (!std::all_of(result.begin(), result.end(), [](float v) { return std::isfinite(v); }))
      return std::nullopt;
    return result;
  }

  // Compare normalized operations, not a collapsed affine transform: changing
  // division/multiplication order can change filtered coverage at boundaries.
  bool operator==(const MaterialVertexInputs&) const = default;

private:
  std::array<float, 2> divisors_, scale_, offset_;
  bool flipV_, vertexColor_, projected_;
  std::optional<std::array<float, 6>> affine_;
};

inline bool compatibleMaterialGeometry(const GpuMaterialParams& prior,
                                       const GpuMaterialParams& next) {
  return MaterialVertexInputs(prior) == MaterialVertexInputs(next);
}
} // namespace ovr::materials
