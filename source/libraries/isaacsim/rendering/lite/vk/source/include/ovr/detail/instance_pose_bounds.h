// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <ovr/detail/factor_admission.h>
#include <ovr/detail/instance_pose.h>

namespace ovr::detail {
// Cached proof of the immutable prototype. The matrix itself remains in the
// ordinary prototype table. This analysis does not depend on pose count.
struct InstancePosePrototypeBounds {
  FactorBounds linear{};
  FactorTranslationBounds translation{};
};
InstancePosePrototypeBounds analyzeInstancePosePrototype(std::span<const double,16>);

struct InstancePoseBounds {
  // All reusable GPU pair components are zero or within [2^-40,2^40]. False
  // selects ordinary matrix construction and its existing numerical analysis.
  bool constructionSafe{};
  // These bound the generated high+low local against the original ordered
  // binary64 P*S*R*T construction: 3x3 infinity norm and translation max norm.
  double linearConstructionError{}, translationConstructionError{};
  // Bounds describe that ordinary CPU local. Encoding errors additionally
  // include GPU construction loss, allowing the existing world-product proof
  // to consume generated local pairs without assuming a CPU-encoded payload.
  FactorBounds local{};
};
// Auxiliary recurrence state paired with a bounded group's retained linear
// FactorBounds. No per-pose proof allocation is needed. linearSafe and signs
// remain meaningful when only the current translation fails construction.
struct InstancePoseTranslationState {
  bool linearSafe{};
  double linearConstructionError{};
  FactorEncodingBounds rotationEncoding{};
  double rotationMagnitude{},rotationNorm{},scaleMax{},cpuRotationError{};
};
InstancePoseBounds analyzeInstancePose(const InstancePose&,const InstancePosePrototypeBounds&);
// One protected arithmetic scope per batch. Shape/index errors return false
// before writing output; numerical exclusions produce constructionSafe=false.
// Source construction is qualified only for an ordinary RTE/gradual caller.
bool analyzeInstancePoseBatch(std::span<const InstancePose>,
                              std::span<const InstancePosePrototypeBounds>,
                              std::span<InstancePoseBounds> output) noexcept;
// One envelope recurrence for a selected group (normally one 64-row leaf).
// Every selected source is validated; no local matrices are constructed.
// Signs are in selected order and usable only when output.constructionSafe.
// Mixed orientation yields local.orientation==0 while retaining each sign.
// Invalid shapes/indices leave both outputs unchanged and return false. A
// numerical exclusion returns true with constructionSafe=false; sign contents
// then have no meaning. Inputs and outputs must not overlap.
bool analyzeInstancePoseGroup(std::span<const InstancePose>,std::span<const uint32_t> selected,
                              std::span<const InstancePosePrototypeBounds>,
                              InstancePoseBounds& output,std::span<int8_t> orientations) noexcept;
// Produce independent linear evidence and the complete current bounds. A bad
// position/prototype translation does not discard valid linear evidence or its
// signs. Shape/index errors leave every output unchanged and return false.
bool analyzeInstancePoseGroupSplit(std::span<const InstancePose>,std::span<const uint32_t> selected,
                                   std::span<const InstancePosePrototypeBounds>,
                                   FactorBounds& linear,InstancePoseTranslationState& retained,
                                   InstancePoseBounds& output,std::span<int8_t> orientations) noexcept;
// Reuse only when the selected membership/order, pose flags/quaternion/scale/
// prototype IDs and prototype linear matrices match the paired retained proof.
// TransformClassState establishes this with ordinary factor change history;
// arbitrary callers use the full split analyzer. Current positions and every
// prototype translation are checked again, including intermediate GPU bounds.
// Numerical failure leaves retained linear evidence/signs intact. Shape/index
// errors, including a different selected count, leave output unchanged.
bool analyzeInstancePoseTranslationGroup(std::span<const InstancePose>,std::span<const uint32_t> selected,
                                         std::span<const InstancePosePrototypeBounds>,
                                         const FactorBounds& linear,const InstancePoseTranslationState& retained,
                                         InstancePoseBounds& output) noexcept;
} // namespace ovr::detail
