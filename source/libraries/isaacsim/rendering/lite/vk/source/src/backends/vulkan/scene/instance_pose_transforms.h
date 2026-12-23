// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../compute/program.h"
#include <ovr/detail/instance_pose.h>
#include <array>
#include <span>

namespace ovr::detail {
// Prepare changed local factors once, independently of parent/world motion.
// Numerical admission and source/history ownership belong to the caller. This
// pass checks transport/domain validity, not an application's error tolerance.
class InstancePoseTransforms {
public:
  struct Range { uint32_t first{},count{}; };
  enum Binding { Prototypes,Poses,Locals,Status,BindingCount };
  enum Failure : uint32_t { InvalidPoseIndex=1,InvalidPrototypeIndex=2,InvalidFactor=4 };
  static bool supported(VkPhysicalDevice);
  InstancePoseTransforms(VkPhysicalDevice,VkDevice,VkPipelineCache = VK_NULL_HANDLE);
  // Prototypes: ordinary AoS arrays of 16 binary64 words, 128 bytes each,
  // row-major affine source matrices (low uint32 word first). Poses: 64-byte
  // InstancePose records. Locals: N*96 linear bytes, then N*32 translation
  // bytes, each record's high floats followed by its low floats. N=poseCount.
  // Big-endian hosts must explicitly pack each binary64 low/high word pair;
  // native InstancePose/double memcpy is valid only on little-endian hosts.
  // These three descriptors cover exactly their used bytes; status needs 4.
  // Caller owns allocations and prepares only a retired one of three slots.
  void prepare(unsigned slot,const std::array<VkDescriptorBufferInfo,BindingCount>&,
               uint32_t poseCount,uint32_t prototypeCount);
  // Sorted disjoint pose ranges. Empty work records nothing and retains status.
  // Nonempty work clears status once, then ORs Failure bits. An invalid lane
  // leaves its entire local record untouched; other valid lanes may publish.
  // The owner must handle failure before consuming outputs, and must not erase
  // preparation status when recording a subsequent world-composition pass.
  bool record(VkCommandBuffer,unsigned slot,std::span<const Range>) const;
private:
  VkDevice device_{};
  ComputeProgram program_;
  struct Slot {
    VkDescriptorBufferInfo status{};
    uint32_t poses{},prototypes{};
    bool ready{};
  };
  std::array<Slot,3> slots_{};
};
} // namespace ovr::detail
