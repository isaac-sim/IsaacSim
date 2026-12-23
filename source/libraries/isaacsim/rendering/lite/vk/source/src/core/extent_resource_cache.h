// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <array>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <utility>

namespace ovr::detail {
// Allocation reuse only: the caller owns GPU synchronization and content
// validity. A resource provides bytes() and releases its allocation in its
// destructor. Switching/releasing requires completion of previous GPU users.
// Active storage is exempt from the inactive byte budget; at most eight
// inactive extents are retained. Hits perform no allocation.
template <class Resource> class ExtentResourceCache {
  struct Entry {
    uint32_t width{}, height{};
    uint64_t used{};
    std::unique_ptr<Resource> resource;
  };
  Entry active_;
  std::array<Entry, 8> idle_;
  uint64_t budget_, serial_{};

  void trim() {
    while (inactiveBytes() > budget_) {
      Entry *oldest = nullptr;
      for (auto &entry : idle_)
        if (entry.resource && (!oldest || entry.used < oldest->used))
          oldest = &entry;
      *oldest = {};
    }
  }

public:
  explicit ExtentResourceCache(uint64_t budget) : budget_(budget) {}
  bool matches(uint32_t width, uint32_t height) const noexcept {
    return active_.resource && active_.width == width &&
           active_.height == height;
  }
  Resource &current() const {
    if (!active_.resource)
      throw std::logic_error("Extent resources are not prepared");
    return *active_.resource;
  }
  uint64_t inactiveBytes() const noexcept {
    uint64_t bytes = 0;
    for (const auto &entry : idle_)
      if (entry.resource)
        bytes += entry.resource->bytes();
    return bytes;
  }
  template <class Create>
  Resource &acquire(uint32_t width, uint32_t height, Create &&create) {
    if (!width || !height)
      throw std::invalid_argument("Invalid resource extent");
    if (matches(width, height))
      return current();
    for (auto &entry : idle_) {
      if (entry.resource && entry.width == width && entry.height == height) {
        std::swap(entry, active_);
        active_.used = ++serial_;
        if (entry.resource && entry.resource->bytes() > budget_)
          entry = {};
        trim();
        return current();
      }
    }
    // Allocation failure must preserve the current resources and every cached
    // extent. The factory's owning result also cleans partial construction.
    auto resource = std::forward<Create>(create)();
    if (!resource)
      throw std::logic_error("Resource factory returned no storage");
    Entry next{width, height, ++serial_, std::move(resource)};
    std::swap(active_, next);
    if (next.resource && next.resource->bytes() <= budget_) {
      Entry *destination = &idle_[0];
      for (auto &entry : idle_) {
        if (!entry.resource) {
          destination = &entry;
          break;
        }
        if (entry.used < destination->used)
          destination = &entry;
      }
      *destination = std::move(next);
    }
    trim();
    return current();
  }
  void clear() noexcept {
    active_ = {};
    for (auto &entry : idle_)
      entry = {};
  }
};
} // namespace ovr::detail
