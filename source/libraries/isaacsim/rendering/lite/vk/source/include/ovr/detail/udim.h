// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#ifndef OVR_DETAIL_UDIM_H
#define OVR_DETAIL_UDIM_H

// A sparse material reference fits exactly in pbr.w as well as the integer
// texture slots. Low 17 bits name the lookup image. The next six bound the
// number of adjacent physical tiles, independently of the image contents.
#define OVR_UDIM_TAG 8388608
#define OVR_UDIM_TABLE_MASK 131071
#define OVR_UDIM_COUNT_SHIFT 17
#define OVR_UDIM_COLUMNS 10
#define OVR_UDIM_ROWS 32

#if defined(__cplusplus) && !defined(__METAL_VERSION__)
#include <cmath>
#include <cstdint>
#include <stdexcept>
namespace ovr::detail {
inline int32_t udimReference(uint32_t table, uint32_t tiles) {
  if (table > OVR_UDIM_TABLE_MASK || !tiles || tiles > 64)
    throw std::invalid_argument("Sparse UDIM table outside material index range");
  return int32_t(OVR_UDIM_TAG | ((tiles - 1) << OVR_UDIM_COUNT_SHIFT) | table);
}
inline bool validMaterialTexture(int32_t index, uint32_t textures) {
  if (index < OVR_UDIM_TAG) return index == -1 || (index >= 0 && uint32_t(index) < textures);
  if (index >= 2 * OVR_UDIM_TAG) return false;
  const uint32_t count = 1 + ((index >> OVR_UDIM_COUNT_SHIFT) & 63);
  return uint32_t(index & OVR_UDIM_TABLE_MASK) + count < textures;
}
inline bool validPackedTexture(float index, uint32_t textures) {
  return index >= -1 && index < 2 * OVR_UDIM_TAG && index == std::floor(index) &&
         validMaterialTexture(int32_t(index), textures);
}
} // namespace ovr::detail
#endif
#endif
