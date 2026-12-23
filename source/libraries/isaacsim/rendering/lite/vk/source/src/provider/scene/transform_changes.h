// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <ovr/instance_factors.h>
#include <cstdint>
#include <memory>
#include <vector>

namespace ovr::scene {
// One successful fixed-membership transform refresh. These are collected-scene
// mesh/placement indices, not source-stage change hints or GPU instance slots.
// Reused storage belongs to the renderer; incomplete reads are never publishable.
struct TransformChanges {
  std::vector<uint32_t> meshes, points;
  // Complete collected-point coverage through committed parent/local factors.
  // When populated, points is empty: consumers bind/synchronize this source
  // instead of expanding parent motion into a list of placement identities.
  std::shared_ptr<ovr::InstanceFactors> pointFactors;
  ovr::InstanceFactors::Version pointFactorVersion{};
  bool complete{};
  void reset() {
    complete = false;
    meshes.clear();
    points.clear();
    pointFactors.reset();
    pointFactorVersion = {};
  }
};
} // namespace ovr::scene
