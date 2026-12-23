// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <ovr/gi_visibility_reuse.h>
#include <cmath>
#include <initializer_list>
#include <stdexcept>

namespace ovr::detail {
inline void validateGiVisibilityReuse(const GiVisibilityReuseEvaluation& e) {
  for(float value:{e.stationaryTolerance,e.cameraTolerance})
    if(!std::isfinite(value) || value<0 || value>.01f)
      throw std::invalid_argument("GI visibility anchor tolerances must be finite in [0,0.01]");
}
} // namespace ovr::detail
