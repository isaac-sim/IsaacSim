// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "incident_diffuse_field.h"
#include <cstdint>

namespace ovr::detail {
struct IncidentDiffuseGridOptions {
  uint32_t axis{16}, samplesPerReceiver{1024};
};
// Private direct-light field placement and selective GPU work generation.
// Uses GPU SoftwareScene bounds/instance records; no CPU geometry/extents.
// Same-queue recording is serialized. Retire the slot before prepare(), and
// every slot before destruction. Returned GPU buffers survive their slot.
class IncidentDiffuseGrid {
public:
  struct Snapshot {
    std::array<uint32_t, 32> header{};
    std::array<uint32_t, 4> dispatch{};
    std::vector<uint32_t> queue;
    std::vector<IncidentDiffuseField::Receiver> receivers;
    std::vector<IncidentDiffuseField::Record> records;
  };
  IncidentDiffuseGrid(VkPhysicalDevice, VkDevice,
                      VkDescriptorSetLayout textures,
                      VkDescriptorSetLayout softwareScene, uint32_t frames,
                      IncidentDiffuseGridOptions = {},
                      bool diagnostics = false);
  ~IncidentDiffuseGrid();
  IncidentDiffuseGrid(const IncidentDiffuseGrid &) = delete;
  IncidentDiffuseGrid &operator=(const IncidentDiffuseGrid &) = delete;
  void prepare(uint32_t slot, VkBuffer lights, uint32_t lightCount,
               uint32_t objects, uint64_t membershipGeneration,
               bool shadows = true, uint32_t nodesPerFrame = 0);
  // Ordinary geometry/texture-content edits require retirement of potentially
  // affected visibility. Transform/coverage/light edits are compared on GPU.
  void invalidate(bool placement = false);
  void record(VkCommandBuffer, uint32_t slot, VkDescriptorSet textures,
              VkDescriptorSet softwareScene);
  void submitted(uint32_t slot);
  VkDescriptorBufferInfo records(uint32_t slot) const;
  VkDescriptorBufferInfo receivers(uint32_t slot) const;
  VkDescriptorBufferInfo metadata(uint32_t slot) const;
  void capture(VkCommandBuffer, uint32_t slot); // diagnostic-only
  Snapshot snapshot(uint32_t slot) const;       // after caller's fence
private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
} // namespace ovr::detail
