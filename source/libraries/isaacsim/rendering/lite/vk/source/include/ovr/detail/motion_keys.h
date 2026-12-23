// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <algorithm>
#include <cstdint>
#include <limits>
#include <memory>
#include <span>
#include <stdexcept>
#include <vector>

namespace ovr::detail {
// Object correspondence only. Transform validity and previous clip matrices
// belong to the GPU history, not to this retained CPU identity table.
struct MotionKeys {
  static constexpr uint32_t missing = std::numeric_limits<uint32_t>::max();
  struct Identity {
    uint64_t key;
    uint32_t index;
  };
  struct Topology {
    std::vector<uint64_t> keys;
    std::vector<Identity> unique;
    std::shared_ptr<const std::vector<uint32_t>> identity;
  };
  struct Candidate {
    std::shared_ptr<const Topology> topology;
    std::shared_ptr<const std::vector<uint32_t>> previous;
  };
  static Candidate prepare(uint32_t count, std::span<const uint64_t> keys,
                           const std::shared_ptr<const Topology> &old) {
    if (!keys.empty() && keys.size() != count)
      throw std::invalid_argument("Motion identity count must match instances");
    if (keys.empty()) {
      // No keys deliberately drops correspondence, including the next frame.
      return {nullptr,
              std::make_shared<const std::vector<uint32_t>>(count, missing)};
    }
    if (old && old->keys.size() == count &&
        std::equal(keys.begin(), keys.end(), old->keys.begin()))
      return {old, old->identity};
    auto next = std::make_shared<Topology>();
    next->keys.assign(keys.begin(), keys.end());
    std::vector<Identity> sorted;
    sorted.reserve(count);
    for (uint32_t i = 0; i < count; ++i)
      if (keys[i])
        sorted.push_back({keys[i], i});
    std::sort(sorted.begin(), sorted.end(),
              [](const auto &a, const auto &b) { return a.key < b.key; });
    auto identity = std::make_shared<std::vector<uint32_t>>(count, missing);
    auto matches = std::make_shared<std::vector<uint32_t>>(count, missing);
    size_t previous = 0;
    for (size_t first = 0; first < sorted.size();) {
      size_t end = first + 1;
      while (end < sorted.size() && sorted[end].key == sorted[first].key)
        ++end;
      if (end == first + 1) {
        const auto item = sorted[first];
        next->unique.push_back(item);
        (*identity)[item.index] = item.index;
        if (old) {
          while (previous < old->unique.size() &&
                 old->unique[previous].key < item.key)
            ++previous;
          if (previous < old->unique.size() &&
              old->unique[previous].key == item.key)
            (*matches)[item.index] = old->unique[previous].index;
        }
      }
      first = end;
    }
    next->identity = std::move(identity);
    return {std::move(next), std::move(matches)};
  }
};
} // namespace ovr::detail
