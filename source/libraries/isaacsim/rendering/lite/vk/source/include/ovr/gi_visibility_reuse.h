// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once

namespace ovr {
// Retain material-independent receiver/probe connectivity and compact fresh
// evaluations on the GPU. Vulkan 1x SceneProbes; no RT/CUDA requirement.
// Select resources before the renderer's first submission.
struct GiVisibilityReuseOptions {
  bool enabled{};
  bool operator==(const GiVisibilityReuseOptions&) const = default;
};
// Fractions of the shortest probe spacing. A changed projection additionally
// requires compatible visibility/identity in four neighboring history pixels.
// Retained anchors are not moved during reuse, preventing accumulated drift.
// Zero requests fresh evaluation; changing either value refreshes history.
struct GiVisibilityReuseEvaluation {
  float stationaryTolerance{.002f};
  // Eight-corner gathering exposes weak connections near visibility edges.
  // Keep moving anchors tighter than stationary ones to bound reuse error.
  float cameraTolerance{.0005f};
  bool operator==(const GiVisibilityReuseEvaluation&) const = default;
};
struct GiVisibilityReuseSettings {
  GiVisibilityReuseOptions resources{};
  GiVisibilityReuseEvaluation evaluation{};
};
} // namespace ovr
