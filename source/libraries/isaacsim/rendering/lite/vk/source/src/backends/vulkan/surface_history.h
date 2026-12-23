// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <array>
#include <cstring>
#include <ovr/scene.h>
#include <vulkan/vulkan.h>

namespace ovr::detail {
// Reuse existing per-slot visibility/material/identity resources. Only lobe
// ages and small parameters are additional. All accesses use the renderer's
// single ordered queue; no host wait or history readback is introduced.
class SurfaceHistory {
public:
  SurfaceHistory(VkPhysicalDevice physical, VkDevice device,
                 bool exactReuse = false);
  ~SurfaceHistory();
  SurfaceHistory(const SurfaceHistory &) = delete;
  SurfaceHistory &operator=(const SurfaceHistory &) = delete;
  VkDescriptorSetLayout layout() const { return layout_; }
  VkDescriptorSet set(unsigned slot) const { return slots_[slot].set; }
  int previous() const { return previous_; }
  bool compatible(const Lighting &lighting) const;
  bool stationary(const Lighting &lighting,
                  const std::array<float, 16> &camera) const {
    const auto same = [](const auto &a, const auto &b) {
      return std::memcmp(&a, &b, sizeof(a)) == 0;
    };
    return previous_ >= 0 && same(lighting.eye, lighting_.eye) &&
           same(camera, camera_) &&
           same(lighting.environmentControl, lighting_.environmentControl) &&
           same(lighting.environmentTint, lighting_.environmentTint) &&
           same(lighting.environmentRotation, lighting_.environmentRotation) &&
           same(lighting.environmentSH, lighting_.environmentSH) &&
           same(lighting.environmentLobes, lighting_.environmentLobes) &&
           same(lighting.environmentDiffuseControl,
                lighting_.environmentDiffuseControl) &&
           same(lighting.environmentDiffuseRadiance,
                lighting_.environmentDiffuseRadiance);
  }
  void invalidate() { previous_ = -1; }
  void submitted(unsigned slot, const Lighting &lighting,
                 const std::array<float, 16> &camera = {}) {
    previous_ = int(slot);
    lighting_ = lighting;
    camera_ = camera;
  }
  void prepare(unsigned slot, unsigned previous, uint32_t width,
               uint32_t height, VkBuffer previousVisibility,
               VkBuffer previousMaterials, VkImageView previousIds,
               VkImageView currentDepth, VkImageView previousDepth, bool valid,
               uint32_t phase, uint32_t samples,
               std::array<VkImageView, 4> previousCoarse = {},
               VkBuffer captureChanges = VK_NULL_HANDLE);

private:
  struct Buffer {
    VkBuffer handle{};
    VkDeviceMemory memory{};
    void *mapped{};
  };
  struct Slot {
    Buffer ages, parameters;
    VkDescriptorSet set{};
    uint64_t pixels{};
  };
  Buffer buffer(VkDeviceSize bytes, bool host);
  void release(Buffer &buffer);
  void destroy();
  VkPhysicalDevice physical_{};
  VkDevice device_{};
  VkDescriptorSetLayout layout_{};
  VkDescriptorPool pool_{};
  VkSampler sampler_{};
  VkDeviceSize maximumRange_{};
  std::array<Slot, 3> slots_{};
  int previous_{-1};
  Lighting lighting_{};
  std::array<float, 16> camera_{};
  bool exactReuse_{};
};
} // namespace ovr::detail
