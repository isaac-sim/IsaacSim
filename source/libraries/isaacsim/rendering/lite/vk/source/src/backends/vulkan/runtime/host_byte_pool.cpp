// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "host_byte_pool.h"
#include "upload_copy.h"
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <unordered_map>

namespace ovr::vulkan {
struct HostBytePool::Impl {
  struct Block {
    std::shared_ptr<DeviceLifetime> lifetime;
    VkBuffer buffer{};
    VkDeviceMemory memory{};
    void* mapped{};
    VkDeviceSize capacity{}, allocated{};
    explicit Block(std::shared_ptr<DeviceLifetime> owner) : lifetime(std::move(owner)) {}
    ~Block() {
      const auto device = lifetime->device;
      if (mapped) vkUnmapMemory(device, memory);
      if (buffer) vkDestroyBuffer(device, buffer, nullptr);
      if (memory) vkFreeMemory(device, memory, nullptr);
    }
  };
  struct Lease {
    std::unique_ptr<Block> block;
    std::weak_ptr<Impl> pool;
    size_t bytes{};
    Lease(std::unique_ptr<Block> value, const std::shared_ptr<Impl>& owner, size_t size)
        : block(std::move(value)), pool(owner), bytes(size) {}
    ~Lease() {
      if (auto owner = pool.lock()) owner->recycle(this, std::move(block));
    }
  };
  std::shared_ptr<DeviceLifetime> lifetime;
  Limits limits;
  VkPhysicalDeviceMemoryProperties properties{};
  mutable std::mutex mutex;
  std::vector<std::unique_ptr<Block>> idle;
  std::unordered_map<const void*, std::weak_ptr<Lease>> active;
  VkDeviceSize allocatedBytes{};
  size_t allocations{};
  bool closed{}, available{}, profile{};

  Impl(std::shared_ptr<DeviceLifetime> owner, Limits value)
      : lifetime(std::move(owner)), limits(value) {
    const char* setting = std::getenv("OVR_PROFILE_SOURCE_GROUPS");
    profile = setting && std::strcmp(setting, "1") == 0;
    if (!lifetime || !lifetime->device || !lifetime->physical)
      throw std::invalid_argument("Host byte pool requires a live device");
    vkGetPhysicalDeviceMemoryProperties(lifetime->physical, &properties);
    VkPhysicalDeviceProperties deviceProperties;
    vkGetPhysicalDeviceProperties(lifetime->physical, &deviceProperties);
    limits.allocations = std::min(limits.allocations,
        size_t(deviceProperties.limits.maxMemoryAllocationCount));
    for (uint32_t i = 0; i < properties.memoryTypeCount; ++i)
      available |= cached(properties.memoryTypes[i].propertyFlags);
  }
  static bool cached(VkMemoryPropertyFlags flags) {
    constexpr auto required = VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT |
        VK_MEMORY_PROPERTY_HOST_CACHED_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;
    return (flags & required) == required;
  }
  void discardIdle() {
    for (const auto& block : idle) {
      allocatedBytes -= block->allocated;
      --allocations;
    }
    idle.clear();
  }
  std::unique_ptr<Block> acquire(size_t size, bool* reused = nullptr) {
    if (reused) *reused = false;
    std::lock_guard lock(mutex);
    if (closed || !available || !size || !limits.allocations || size > limits.bytes)
      return {};
    auto best = idle.end();
    for (auto at = idle.begin(); at != idle.end(); ++at)
      if ((*at)->capacity >= size &&
          (best == idle.end() || (*at)->capacity < (*best)->capacity)) best = at;
    if (best != idle.end()) {
      if (reused) *reused = true;
      auto block = std::move(*best);idle.erase(best);return block;
    }
    constexpr VkDeviceSize granularity = 4096;
    if (size > std::numeric_limits<VkDeviceSize>::max() - (granularity - 1)) return {};
    const auto capacity = (VkDeviceSize(size) + granularity - 1) & ~(granularity - 1);
    if (capacity > limits.bytes) return {};
    auto block = std::make_unique<Block>(lifetime);
    block->capacity = capacity;
    VkBufferCreateInfo create{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
    create.size = capacity;create.usage = VK_BUFFER_USAGE_TRANSFER_SRC_BIT;
    if (vkCreateBuffer(lifetime->device, &create, nullptr, &block->buffer) != VK_SUCCESS) return {};
    VkMemoryRequirements required;
    vkGetBufferMemoryRequirements(lifetime->device, block->buffer, &required);
    if (required.size > limits.bytes) return {};
    uint32_t type = properties.memoryTypeCount;
    for (uint32_t i = 0; i < properties.memoryTypeCount; ++i)
      if ((required.memoryTypeBits & (1u << i)) && cached(properties.memoryTypes[i].propertyFlags)) {
        type = i;break;
      }
    if (type == properties.memoryTypeCount) return {};
    if (required.size > limits.bytes - allocatedBytes || allocations >= limits.allocations)
      discardIdle();
    if (required.size > limits.bytes - allocatedBytes || allocations >= limits.allocations) return {};
    VkMemoryAllocateInfo allocation{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
    allocation.allocationSize = required.size;allocation.memoryTypeIndex = type;
    if (vkAllocateMemory(lifetime->device, &allocation, nullptr, &block->memory) != VK_SUCCESS ||
        vkBindBufferMemory(lifetime->device, block->buffer, block->memory, 0) != VK_SUCCESS ||
        vkMapMemory(lifetime->device, block->memory, 0, VK_WHOLE_SIZE, 0, &block->mapped) != VK_SUCCESS)
      return {};
    block->allocated = required.size;
    allocatedBytes += required.size;++allocations;
    return block;
  }
  void recycle(const void* lease, std::unique_ptr<Block> block) noexcept {
    if (!block) return;
    std::lock_guard lock(mutex);
    active.erase(lease);
    if (!closed) {
      try { idle.push_back(std::move(block));return; } catch (...) {}
    }
    allocatedBytes -= block->allocated;--allocations;
  }
};

HostBytePool::HostBytePool(std::shared_ptr<DeviceLifetime> owner, Limits limits)
    : impl_(std::make_shared<Impl>(std::move(owner), limits)) {}
std::shared_ptr<HostBytePool> HostBytePool::create(std::shared_ptr<DeviceLifetime> owner) {
  return create(std::move(owner), Limits{});
}
std::shared_ptr<HostBytePool> HostBytePool::create(std::shared_ptr<DeviceLifetime> owner, Limits limits) {
  return std::shared_ptr<HostBytePool>(new HostBytePool(std::move(owner), limits));
}
HostBytePool::~HostBytePool() { close(); }
ImmutableBytes HostBytePool::copy(std::span<const uint8_t> bytes) {
  // Empty or declined allocations use the ordinary owned-vector path. No
  // Vulkan error or pool pressure changes the source reader's acceptance.
  std::unique_ptr<Impl::Block> block;
  using Clock = std::chrono::steady_clock;
  const auto started = impl_->profile ? Clock::now() : Clock::time_point{};
  bool reused = false;
  try {
    block = impl_->acquire(bytes.size(), impl_->profile ? &reused : nullptr);
    if (!block) return {};
    const auto acquired = impl_->profile ? Clock::now() : Clock::time_point{};
    auto lease = std::make_shared<Impl::Lease>(std::move(block), impl_, bytes.size());
    {
      std::lock_guard lock(impl_->mutex);
      impl_->active.emplace(lease.get(), lease);
    }
    const auto prepared = impl_->profile ? Clock::now() : Clock::time_point{};
    copyToUpload(lease->block->mapped, bytes.data(), bytes.size());
    if (impl_->profile) {
      const auto copied = Clock::now();
      const auto ms = [](auto first, auto last) {
        return std::chrono::duration<double, std::milli>(last - first).count();
      };
      std::fprintf(stderr,
          "OVRHOSTCOPY bytes=%zu capacity=%llu reused=%u acquire_ms=%.6f lease_ms=%.6f copy_ms=%.6f\n",
          bytes.size(), static_cast<unsigned long long>(lease->block->capacity), unsigned(reused),
          ms(started, acquired), ms(acquired, prepared), ms(prepared, copied));
    }
    // The allocator only selects coherent memory. All writes finish before
    // publication; later queue submission supplies host-write availability.
    return {lease, {static_cast<const uint8_t*>(lease->block->mapped), bytes.size()}};
  } catch (...) {
    if (block) impl_->recycle(nullptr, std::move(block));
    return {};
  }
}
std::optional<HostBytePool::TransferSource> HostBytePool::resolve(const ImmutableBytes& bytes) const {
  if (!bytes || bytes.empty()) return {};
  std::shared_ptr<Impl::Lease> lease;
  {
    std::lock_guard lock(impl_->mutex);
    const auto found = impl_->active.find(bytes.owner().get());
    if (found == impl_->active.end()) return {};
    lease = found->second.lock();
  }
  if (!lease || bytes.owner().owner_before(lease) || lease.owner_before(bytes.owner())) return {};
  const auto start = reinterpret_cast<uintptr_t>(lease->block->mapped);
  const auto address = reinterpret_cast<uintptr_t>(bytes.data());
  if (address < start || address - start > lease->bytes || bytes.size() > lease->bytes - (address - start))
    return {};
  return TransferSource{lease, lease->block->buffer, VkDeviceSize(address - start), VkDeviceSize(bytes.size())};
}
void HostBytePool::close() noexcept {
  std::lock_guard lock(impl_->mutex);
  impl_->closed = true;impl_->discardIdle();
  // Live allocations own the device independently. Retaining a closed
  // allocator by itself must not keep an otherwise retired device alive.
  impl_->lifetime.reset();
}
HostBytePool::Stats HostBytePool::stats() const {
  std::lock_guard lock(impl_->mutex);
  Stats out{impl_->allocatedBytes, 0, impl_->allocations, impl_->idle.size(),
            impl_->allocations - impl_->idle.size(), impl_->closed};
  for (const auto& block : impl_->idle) out.idleBytes += block->allocated;
  return out;
}
} // namespace ovr::vulkan
