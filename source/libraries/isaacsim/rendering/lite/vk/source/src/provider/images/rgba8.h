// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "gl_core/image_layout.h"
#include <cstdint>
#include <memory>
#include <span>
#include <stdexcept>
#include <vector>

namespace ovr::images {
struct Rgba8Image {
  uint32_t width{},height{};
  std::vector<uint8_t> pixels;
};
// One step of the collector's ceil-halving box filter, including odd edges, from a width x height
// RGBA8 image.
inline std::vector<uint8_t> boxHalve(const uint8_t *pixels, int &width, int &height) {
  const int nw = (width + 1) / 2, nh = (height + 1) / 2;
  std::vector<uint8_t> next(size_t(nw) * nh * 4);
  for (int y = 0; y < nh; ++y)
    for (int x = 0; x < nw; ++x) {
      const int x0=2*x,x1=x0+1<width?x0+1:x0;
      const int y0=2*y,y1=y0+1<height?y0+1:y0;
      for(int c=0;c<4;++c)
        next[(size_t(y)*nw+x)*4+c]=uint8_t((
            unsigned(pixels[(size_t(y0)*width+x0)*4+c])+
            pixels[(size_t(y0)*width+x1)*4+c]+
            pixels[(size_t(y1)*width+x0)*4+c]+
            pixels[(size_t(y1)*width+x1)*4+c]+2)/4);
    }
  width = nw;
  height = nh;
  return next;
}
// Halve until both extents are at most cap.
inline bool boxDownsample(std::vector<uint8_t> &pixels, int &width, int &height, int cap) {
  if (cap <= 0 || (width <= cap && height <= cap) || width <= 0 || height <= 0) return false;
  while (width > cap || height > cap) pixels = boxHalve(pixels.data(), width, height);
  return true;
}
// Owned top-down pixels; color-space interpretation belongs to the binding.
// No scene registry, SDK state, graphics API, or persistent cache is involved.
Rgba8Image decode(std::span<const uint8_t> bytes,int cap);
// decode() through the persistent reduced-texture cache (decode_cache.cpp).
// Only reduced images are cached; OVR_TEXTURE_CACHE=0 disables it.
Rgba8Image decodeCached(std::span<const uint8_t> bytes,int cap);
} // namespace ovr::images
