// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <ovr/detail/instance_pose.h>
#include <span>

namespace ovr::detail {
// Inspect source construction provenance without modifying FP controls/flags.
bool instancePoseSourceSupported() noexcept;
// Original source normalization (sqrt(sum q^2), divide only above 1e-15), in
// the caller's environment. Missing orientation does not inspect its payload.
bool normalizeInstancePose(InstancePose&) noexcept;
// Same ordered normalization, additionally checking abs(output q)<=2 while
// checking output finiteness. Authored construction can consume this result
// directly as the universal local-finiteness envelope's quaternion domain.
// Missing orientation does not inspect its payload.
bool normalizeBoundedInstancePose(InstancePose&) noexcept;
// Lazy authored-row normalization under the source's sealed arithmetic, with
// caller controls/flags restored. Publishes the normalized pose only on success.
bool normalizeSealedInstancePose(InstancePose&) noexcept;
// Already-normalized quaternion; original ordered full P*S*R*T products in
// caller arithmetic. Nonfinite results return false without changing output.
bool composeInstancePose(std::span<const double,16>,const InstancePose&,
                         std::span<double,16>) noexcept;
// Reconstruct a local published under ordinary RTE/gradual source semantics.
// Restores all caller controls/flags; subsequent world multiplication is not
// part of this scope. Unsupported hosts return false.
bool composeSealedInstancePose(std::span<const double,16>,const InstancePose&,
                               std::span<double,16>) noexcept;
// IEEE biased exponent envelope, compatible with the source's existing
// maximum-matrix-exponent finite-product certificate. The local bound avoids
// matrix construction; false requests exact composition, not source rejection.
unsigned instancePosePrototypeExponent(std::span<const double,16>) noexcept;
bool instancePoseLocalExponent(unsigned prototypeExponent,const InstancePose&,
                               unsigned& localExponent) noexcept;
// Universal version for finite binary32 position/scale and active quaternion
// components with abs(q)<=2 (including exactly 2); missing orientation is also
// covered. Uses the same ordered binary64 construction envelope above and does
// not inspect/change caller FP state. Publication still requires supported
// RTE/gradual source arithmetic and independently validated finite input fields.
// This proves finiteness only, never precision, invertibility or GPU admission.
// False leaves the output unchanged and requests tighter/exact validation.
bool instancePoseFloatEnvelopeExponent(unsigned prototypeExponent,
                                       unsigned& localExponent) noexcept;
} // namespace ovr::detail
