// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <ovr/immutable_bytes.h>
#include <ovr/instance_pose_input.h>
#include <memory>

namespace ovr {
// Reusable facts about one immutable property allocation, computed by the core
// at the source-read boundary. The owner must obey the same immutable-storage
// contract as InstanceFactors::PoseBytes. No producer-supplied validity flags
// or mutable payload are exposed. Default construction supplies no analysis.
class PosePropertyAnalysis {
public:
  using Bytes = ImmutableBytes;
  PosePropertyAnalysis() noexcept = default;

  // Preserve the source decoder's ordered float isfinite checks. The maximum
  // stays in its original float bits; consuming it does not move a float->double
  // conversion (or its exception flags) ahead of packed publication.
  static PosePropertyAnalysis analyzeFloats(Bytes);
  // Inspect native half/float xyzw storage without converting components.
  // Nonfinite values and float subnormals request the existing source-time
  // Double conversion; they do not reject unreferenced quaternion rows.
  static PosePropertyAnalysis inspectOrientations(Bytes, PoseOrientationView::Storage);

  bool canRetainNativeOrientation() const noexcept { return nativeOrientation_; }
  // These queries require owner, byte-range and encoding identity, not equal bytes.
  // A descriptor with absent/mismatched analysis must use ordinary validation.
  bool floatMaximum(const Bytes&, uint32_t& magnitudeBits) const noexcept;
  bool certifiesOrientations(const Bytes&, PoseOrientationView::Storage) const noexcept;

private:
  enum class Kind : uint8_t { None, Floats, HalfOrientations, FloatOrientations };
  Bytes owner_;
  uint32_t maximum_{};
  Kind kind_{Kind::None};
  bool nativeOrientation_{}, gpuOrientations_{};
};
} // namespace ovr
