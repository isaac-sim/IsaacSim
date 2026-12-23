// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <ovr/scene.h>

namespace ovr::detail {
// A cutoff cannot reject constant opacity one unless it exceeds one. Unknown
// material coverage still requires evaluation, including depth-writing cutouts.
inline bool needsMaterialCoverage(const Instance &instance,
                                  bool materialCoverage) {
  return materialCoverage || instance.opacity != 1 ||
         instance.opacityThreshold > 1 || instance.tint[3] != 1 ||
         instance.opacityTexture >= 0;
}
} // namespace ovr::detail
