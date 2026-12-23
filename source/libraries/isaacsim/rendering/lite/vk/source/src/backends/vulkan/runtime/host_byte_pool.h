// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "device_lifetime.h"
#include <ovr/host_byte_storage.h>
#include <optional>

namespace ovr::vulkan {
// Optional cached, coherent upload storage. Every copy publishes a separate
// immutable lease; recycling waits for both CPU owners and GPU frame leases.
class HostBytePool final : public ImmutableByteAllocator {
public:
  struct Limits {
    VkDeviceSize bytes{64 * 1024 * 1024};
    size_t allocations{256};
  };
  struct TransferSource {
    std::shared_ptr<const void> lease;
    VkBuffer buffer{};
    VkDeviceSize offset{}, size{};
  };
  struct Stats {
    VkDeviceSize allocatedBytes{}, idleBytes{};
    size_t allocations{}, idleAllocations{}, activeLeases{};
    bool closed{};
  };
  static std::shared_ptr<HostBytePool> create(std::shared_ptr<DeviceLifetime>);
  static std::shared_ptr<HostBytePool> create(std::shared_ptr<DeviceLifetime>, Limits);
  ~HostBytePool() override;
  ImmutableBytes copy(std::span<const uint8_t>) override;
  // Only this pool's exact allocation owner and an in-bounds logical slice
  // can become a transfer source. Arbitrary external memory is never imported.
  std::optional<TransferSource> resolve(const ImmutableBytes&) const;
  void close() noexcept;
  Stats stats() const;
private:
  struct Impl;
  explicit HostBytePool(std::shared_ptr<DeviceLifetime>, Limits);
  std::shared_ptr<Impl> impl_;
};
} // namespace ovr::vulkan
