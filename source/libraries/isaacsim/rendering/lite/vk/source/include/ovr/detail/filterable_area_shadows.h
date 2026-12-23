// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <cmath>
#include <ovr/filterable_area_shadows.h>
#include <stdexcept>

namespace ovr::detail {
inline void validateFilterableAreaShadows(const FilterableAreaShadowOptions& o) {
  if((o.captureOrigins!=1 && o.captureOrigins!=4) || !std::isfinite(o.exponent) ||
     o.exponent<1 || o.exponent>5.5f)
    throw std::invalid_argument("Invalid filterable area shadow resources");
}
inline void validateFilterableAreaShadowEvaluation(const FilterableAreaShadowEvaluation& o) {
  if((o.taps!=1 && o.taps!=5) || !std::isfinite(o.bleedReduction) ||
     o.bleedReduction<0 || o.bleedReduction>.9f || !std::isfinite(o.softness) ||
     o.softness<0 || o.softness>8)
    throw std::invalid_argument("Invalid filterable area shadow evaluation");
}
}
