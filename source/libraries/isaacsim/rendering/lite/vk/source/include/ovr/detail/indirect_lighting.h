// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <ovr/indirect_lighting.h>
#include <stdexcept>

namespace ovr::detail {
inline void validateIndirectLighting(const IndirectLightingOptions &options) {
  if (options.mode != IndirectLightingMode::Environment &&
      !usesSceneProbes(options.mode))
    throw std::invalid_argument("Unknown indirect lighting mode");
  if (options.probeAxis < 4 || options.probeAxis > 32 || !options.probeUpdates ||
      options.probeUpdates > options.probeAxis * options.probeAxis * options.probeAxis)
    throw std::invalid_argument("Indirect lighting requires axis 4..32 and updates 1..axis^3");
}
} // namespace ovr::detail
