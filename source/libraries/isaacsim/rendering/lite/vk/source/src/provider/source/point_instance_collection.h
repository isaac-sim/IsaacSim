// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "point_instancer_data.h"
#include "point_instancer_update.h"
#include "ovgl_scene.h"
#include <ovr/instance_factors.h>
#include <ovr/detail/instance_pose_source.h>
#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <memory>

namespace ovr::source {
// Owned results of the ordinary synchronous collector. This is a pending
// acceleration seed, not a published transform source. No read handles or
// borrowed payloads survive collection; freshness still comes from evidence.
struct PointInstanceCollection {
  struct Row { uint32_t input{}, placement{}; };
  struct Group {
    size_t instancer{}, target{};
    uint32_t localFirst{};
    std::string mesh;
    std::array<double,16> relative{};
    unsigned localExponent{};
    float maximumScale{1}, maximumPosition{};
    std::vector<Row> rows;
  };
  ovstage_instance_t* source{}; // identity only
  std::vector<PointInstancerData> inputs;
  std::vector<PointInstancerEvidence> evidence;
  std::vector<Group> groups;
  InstanceFactors::LocalStorage storage{InstanceFactors::LocalStorage::Matrices};
  std::vector<InstanceFactors::Transform> locals;
  std::vector<InstanceFactors::Pose> poses;
  std::vector<InstanceFactors::Binding> bindings;
  size_t localCount() const {
    return storage==InstanceFactors::LocalStorage::Poses?poses.size():locals.size();
  }
};

inline unsigned pointInstanceFactorExponent(std::span<const double,16> matrix) {
  unsigned result=0;
  for (double value:matrix)
    result=std::max(result,unsigned((std::bit_cast<uint64_t>(value)>>52)&0x7ffu));
  return result;
}

inline void includePointInstancePose(PointInstanceCollection::Group& group,
                                     const InstanceFactors::Pose& pose) {
  for (size_t axis=0;axis<3;++axis) {
    group.maximumScale=std::max(group.maximumScale,std::abs(pose.scale[axis]));
    group.maximumPosition=std::max(group.maximumPosition,std::abs(pose.position[axis]));
  }
}
// Only a finite-product bound, never GPU numerical admission. The source
// normalization produces quaternion components within [-2,2]; using that
// fixed envelope lets prototype motion update the bound without reading poses.
inline unsigned pointInstanceGroupExponent(const PointInstanceCollection::Group& group,
                                           std::span<const double,16> prototype) {
  InstanceFactors::Pose envelope;
  envelope.scale.fill(group.maximumScale);envelope.position.fill(group.maximumPosition);
  envelope.normalizedQuaternion.fill(2);
  unsigned exponent{};
  return detail::instancePoseLocalExponent(detail::instancePosePrototypeExponent(prototype),envelope,exponent)
      ?exponent:2047;
}

// Called after successful placement collection. An existing owner is rejected
// without modification. Scene destruction/clear releases an unconsumed seed.
void retainPointInstanceCollection(Scene&, std::unique_ptr<PointInstanceCollection>);
} // namespace ovr::source
