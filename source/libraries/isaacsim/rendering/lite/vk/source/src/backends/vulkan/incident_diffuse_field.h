// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <array>
#include <memory>
#include <vector>
#include <vulkan/vulkan.h>

namespace ovr::detail {
// Private direct incident-light preparation. Caller-owned inputs are ordinary
// GPU LightRecord/SoftwareScene data. No CPU geometry reads, RT or CUDA.
// Fixed positions are the first integration step; retained placement and change
// dependencies must precede production use. All slots require fence retirement
// before prepare/reset/destruction. record() does not wait or read back.
class IncidentDiffuseField {
public:
  using Vector = std::array<float, 4>;
  struct Receiver {
    Vector position, normal;
  }; // normal is diagnostic-only
  struct Record {
    Vector terms[19], rounding;
    std::array<uint32_t, 4> state;
  };
  struct Evaluation {
    Vector second, fourth, lower, upper, raw;
  };
  struct Snapshot {
    std::vector<Record> records;
    std::vector<Evaluation> evaluations;
  };
  IncidentDiffuseField(VkPhysicalDevice, VkDevice,
                       VkDescriptorSetLayout textures,
                       VkDescriptorSetLayout softwareScene, uint32_t frames,
                       bool diagnostics = false, bool compactWork = false);
  ~IncidentDiffuseField();
  IncidentDiffuseField(const IncidentDiffuseField &) = delete;
  IncidentDiffuseField &operator=(const IncidentDiffuseField &) = delete;
  void prepare(uint32_t slot, VkBuffer receivers, uint32_t receiverCount,
               VkBuffer lights, uint32_t lightCount,
               uint32_t samplesPerReceiver, uint32_t seed = 0,
               bool shadows = true, VkDescriptorBufferInfo output = {},
               VkDescriptorBufferInfo work = {});
  // compactWork uses caller-owned output and a GPU queue: uvec4 dispatch
  // (x,y,z,exact count), followed by uint receiver indices. Work buffer needs
  // STORAGE and INDIRECT usage. Output/work/input lifetime follows the slot.
  void record(VkCommandBuffer, uint32_t slot, VkDescriptorSet textures,
              VkDescriptorSet softwareScene);
  VkDescriptorBufferInfo buffer(uint32_t slot) const;
  void capture(VkCommandBuffer,
               uint32_t slot);            // opt-in GPU evaluation/readback
  Snapshot snapshot(uint32_t slot) const; // after the caller's fence
private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
static_assert(sizeof(IncidentDiffuseField::Receiver) == 32);
static_assert(sizeof(IncidentDiffuseField::Record) == 336);
static_assert(sizeof(IncidentDiffuseField::Evaluation) == 80);
} // namespace ovr::detail
