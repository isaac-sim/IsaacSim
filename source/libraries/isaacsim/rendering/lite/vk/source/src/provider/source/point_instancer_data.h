// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "point_instancer_pose_fields.h"
#include <ovr/detail/instance_pose.h>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <unordered_set>
#include <vector>

namespace ovr::source {
class SceneReadContext;
struct PointInstancerEvidence;
// RawGpu retains structurally valid immutable native payloads. Numerical
// validation belongs to GPU consumers or an explicit CPU validation barrier.
enum class PointPoseReadPolicy { Validated, RawGpu };
using PointOrientation = ovr::AuthoredOrientation;
struct PointInstancerData {
  std::string path;
  std::vector<std::string> prototypes;
  std::vector<int32_t> prototype_indices;
  std::unordered_set<int32_t> valid_prototype_indices;
  std::vector<int32_t> proto_indices;
  PointFloatProperty positions, scales;
  PointOrientationProperty orientations;
  std::vector<int64_t> ids;
  std::unordered_set<int64_t> masked_ids;
  double world[16]{};
  bool included{true};
};
// A synchronous overlay over retained and newly read properties. The owners
// must outlive every use; no public OVStage group storage appears in this view.
struct PointInstancerPoseView {
  PoseFloatView positions, scales;
  PoseOrientationView orientations;
};
inline PointInstancerPoseView pointInstancerPoseView(const PointInstancerData& data) {
  return {data.positions.view(),data.scales.view(),data.orientations.view()};
}
// Shared authoritative decoding/composition for collection and retained
// refresh.
bool pointInstanceLimit(size_t &);
bool readPointInstancer(const SceneReadContext &, const std::string &,
                        PointInstancerData &, size_t &remaining,
                        PointInstancerEvidence* evidence = nullptr,
                        PointPoseReadPolicy policy = PointPoseReadPolicy::Validated);
bool pointInstancerWorld(const SceneReadContext &, const std::string &, double output[16]);
bool pointPrototypeTransform(const SceneReadContext &, const std::string &root,
                             const std::string &mesh, double output[16]);
bool pointInstanceTransform(const PointInstancerData &,
                            const double relative[16], size_t index,
                            double output[16]);
// Factor placement-local data from the current instancer world. Parent motion
// must not re-evaluate an unchanged pose/prototype transform. Both functions
// retain the full composition's multiplication order and double precision.
bool pointInstanceLocalTransform(const PointInstancerData &,
                                 const double relative[16], size_t index,
                                 double output[16]);
bool pointInstanceLocalTransform(const PointInstancerPoseView&,
                                 const double relative[16], size_t index,
                                 double output[16]);
// Retain the source's actual normalized quaternion, with explicit absence.
// Does not construct a matrix or change caller floating-point controls.
bool pointInstancePose(const PointInstancerData &, uint32_t prototype, size_t index,
                       detail::InstancePose& output);
bool pointInstancePose(const PointInstancerPoseView&, uint32_t prototype, size_t index,
                       detail::InstancePose& output);
// Field-aware construction for the retained source tracker. The retained pose
// must belong to the same source row under ordinary RTE/gradual arithmetic;
// external local edits or storage replacement must take the ordinary helper.
// Numeric no-op source updates can change authored zero signs without changing
// the retained pose. Reused orientations repair those signs from current input.
bool pointInstancePoseUpdate(const PointInstancerPoseView& current,
                             const PointInstancerPoseView& previous,
                             uint32_t prototype, size_t index,
                             const detail::InstancePose& retained,
                             detail::InstancePose& output);
bool pointInstanceWorldTransform(const double local[16], const double world[16],
                                 double output[16]);
} // namespace ovr::source
