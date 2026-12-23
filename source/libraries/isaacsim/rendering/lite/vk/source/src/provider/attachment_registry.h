// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <unordered_map>

namespace ovr::provider {

// The caller serializes attachment operations with renderer lifecycle calls.
class AttachmentRegistry {
 public:
  bool claim(const void* stage, const void* renderer) {
    return stage && renderer && owners_.emplace(stage, renderer).second;
  }

  bool owns(const void* stage, const void* renderer) const {
    const auto it = owners_.find(stage);
    return it != owners_.end() && it->second == renderer;
  }

  bool release(const void* stage, const void* renderer) {
    const auto it = owners_.find(stage);
    if (it == owners_.end() || it->second != renderer) return false;
    owners_.erase(it);
    return true;
  }

 private:
  std::unordered_map<const void*, const void*> owners_;
};

} // namespace ovr::provider
