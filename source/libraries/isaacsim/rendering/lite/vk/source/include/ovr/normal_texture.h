// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <array>
#include <ovr/scene.h>
#include <vector>

namespace ovr {
struct NormalTextureConversion {
  std::array<float,3> scale{2,2,2}, bias{-1,-1,-1};
  // Decode prepared RGB as 2*sample+encodedZero. A normal lookup using a
  // transparent-black border sets this to its normalized source-zero normal.
  std::array<float,3> encodedZero{-1,-1,-1};
  bool operator==(const NormalTextureConversion&) const = default;
};
// Owned linear RGBA16F normal pyramid. Default RGB encoding is .5*N+.5 for
// the mean unit normal (mips are deliberately NOT renormalized). Alpha stores the trace
// of the within-texel normal covariance. Ordinary texture alpha is not used.
struct NormalTexture {
  uint32_t width{}, height{};
  std::vector<uint8_t> rgba, mips;
  Texture view() const {
    return {width, height, rgba, false, mips, TextureFormat::Rgba16Float};
  }
};
// Interpret base RGB as tangent normals in [0,1], normalize each source normal,
// and area-average all source texels, including odd-sized edges. Ignore source
// alpha and supplied mips: variance cannot be recovered from ordinary mips.
// Zero-length normals become +Z; non-finite data and invalid extents throw.
// Set Instance::normalMipVariance to 1 when binding the resulting texture.
NormalTexture prepareNormalTexture(const Texture &source);
// Apply an authored texture reader's numeric scale/bias before normalization.
// Custom conversion stores RGB as .5*(mean-encodedZero); the consumer must use
// that decode offset. Conversion is part of the image identity, not a shader.
NormalTexture prepareNormalTexture(const Texture &source, const NormalTextureConversion&);
} // namespace ovr
