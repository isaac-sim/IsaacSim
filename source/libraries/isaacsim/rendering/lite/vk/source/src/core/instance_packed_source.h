// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <ovr/instance_factors.h>

namespace ovr::detail {
// Private retained storage. Views borrow their adjacent immutable source owners;
// moving/copying a descriptor never moves the underlying property allocation.
struct PackedSourceInfo {
  PoseFloatView positions,scales;
  PoseOrientationView orientations;
  size_t count{};
};
struct PackedPrototypeProperties {
  unsigned exponent{},floatEnvelope{2047};
  bool projective{};
};
struct PackedSourceDependencies {
  std::vector<uint32_t> locals,rows,prototypes;
  std::vector<InstanceFactors::Range> ranges;
};
struct PackedPoseLocals {
  bool raw{};
  mutable uint64_t validatedRevision{};
  std::shared_ptr<const void> layoutIdentity;
  std::vector<InstanceFactors::Transform> prototypes;
  std::vector<PackedPrototypeProperties> properties;
  std::vector<uint64_t> prototypeRevisions;
  std::vector<std::vector<uint32_t>> prototypeIndices;
  std::vector<InstanceFactors::PackedPoseSource> sources;
  std::vector<PackedSourceInfo> info;
  std::vector<InstanceFactors::PackedSourceVersion> sourceRevisions;
  std::vector<InstanceFactors::PackedSourceFacts> facts;
  std::vector<PackedSourceDependencies> dependencies;
  std::vector<InstanceFactors::PackedLocalBinding> bindings;
};

PackedSourceInfo describePackedSource(InstanceFactors::PackedPoseSource&);
uint8_t changedPackedFields(const InstanceFactors::PackedPoseSource&,
                            const InstanceFactors::PackedPoseSource&,bool identityOnly=false);
void validatePackedFields(const InstanceFactors::PackedPoseSource&,const PackedSourceInfo&,
                          std::span<const uint32_t> usedRows,uint8_t fields,
                          InstanceFactors::PackedSourceFacts&);
PackedPrototypeProperties packedPrototypeProperties(const InstanceFactors::Transform&);
InstanceFactors::Pose resolvePackedPose(const PackedSourceInfo&,const InstanceFactors::PackedLocalBinding&);
InstanceFactors::Transform resolvePackedLocal(const InstanceFactors::Transform&,const PackedSourceInfo&,
                                             const InstanceFactors::PackedLocalBinding&);
void validatePackedLocal(const InstanceFactors::Transform&,const PackedPrototypeProperties&,
                         const PackedSourceInfo&,const InstanceFactors::PackedLocalBinding&);
PackedPoseLocals makePackedPoseLocals(std::span<const InstanceFactors::Transform>,
                                     std::span<const InstanceFactors::PackedPoseSource>,
                                     std::span<const InstanceFactors::PackedLocalBinding>,uint64_t revision,
                                     bool raw=false);
} // namespace ovr::detail
