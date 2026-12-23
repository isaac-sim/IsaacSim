// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <array>
#include <chrono>
#include <cstddef>
#include <future>
#include <system_error>
#include <vulkan/vulkan.h>

namespace ovr::detail {
// A submitting thread owns publication; the worker owns only unpublished
// handles. Factories read immutable inputs and clean up partial creation on
// failure. Owners capturing `this` must reset before destroying those inputs,
// pipeline layouts or the device. reset is also safe after partial
// construction.
template <std::size_t Count> class PreparedComputePipelines {
public:
  using Handles = std::array<VkPipeline, Count>;
  PreparedComputePipelines() = default;
  ~PreparedComputePipelines() { reset(); }
  PreparedComputePipelines(const PreparedComputePipelines &) = delete;
  PreparedComputePipelines &
  operator=(const PreparedComputePipelines &) = delete;

  template <class Factory>
  bool prepare(VkDevice device, bool provisional, Factory create) {
    if (handles_[0])
      return true;
    device_ = device;
    if (!pending_.valid()) {
      if (provisional) {
        try {
          pending_ = std::async(std::launch::async, create);
        } catch (const std::system_error &) {
          // Thread exhaustion delays a frame rather than dropping a feature.
          handles_ = create();
        }
      } else {
        handles_ = create();
      }
    }
    if (pending_.valid()) {
      if (provisional && pending_.wait_for(std::chrono::seconds(0)) !=
                             std::future_status::ready)
        return false;
      handles_ = pending_.get();
    }
    return true;
  }
  VkPipeline operator[](std::size_t index) const { return handles_[index]; }
  void reset() noexcept {
    if (pending_.valid()) {
      try {
        handles_ = pending_.get();
      } catch (
          ...) { /* The factory releases partial handles before throwing. */
      }
    }
    for (auto pipeline : handles_)
      if (pipeline)
        vkDestroyPipeline(device_, pipeline, nullptr);
    handles_ = {};
    device_ = VK_NULL_HANDLE;
  }

private:
  static_assert(Count > 0);
  VkDevice device_{};
  Handles handles_{};
  std::future<Handles> pending_;
};
} // namespace ovr::detail
