// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <algorithm>
#include <cmath>
#include <cstring>
#include <ovr/frame.h>
#include <ovr/instance_view.h>

namespace ovr::detail {
struct MotionTransform {
  std::array<float, 16> previousClip{};
  // Geometric validity, previous instance index, unchanged world matrix,
  // reserved.
  std::array<uint32_t, 4> flags{};
};
static_assert(sizeof(MotionTransform) == 80);

// Correspondence is between consecutive successful submissions, independent
// of frame-slot retirement. Build a candidate before submission; commit it only
// after queue submission succeeds. Geometry replacement and resize clear it.
class MotionState {
  using Matrix = std::array<float, 16>;
  struct Previous {
    uint64_t key;
    Matrix clip;
    Matrix world;
    uint32_t instance;
  };
  // Sorted contiguous records avoid two hash nodes per instance per frame.
  // Sorting only identities keeps the larger matrices out of the sort.
  std::vector<Previous> previous_;
  static bool finite(const Matrix &m) {
    return std::all_of(m.begin(), m.end(),
                       [](float x) { return std::isfinite(x); });
  }

public:
  struct Candidate {
    std::vector<MotionTransform> transforms;
    std::vector<Previous> next;
  };
  void clear() { previous_.clear(); }
  Candidate prepare(const Matrix &camera, InstanceView instances,
                    std::span<const uint64_t> keys, bool reset) const {
    if (!keys.empty() && keys.size() != instances.size())
      throw std::invalid_argument("Motion identity count must match instances");
    Candidate result;
    result.transforms.resize(instances.size());
    if (keys.empty() || !finite(camera))
      return result;
    struct Identity {
      uint64_t key;
      size_t instance;
    };
    std::vector<Identity> identities;
    identities.reserve(keys.size());
    for (size_t i = 0; i < keys.size(); ++i)
      if (keys[i])
        identities.push_back({keys[i], i});
    std::sort(
        identities.begin(), identities.end(),
        [](const Identity &a, const Identity &b) { return a.key < b.key; });
    result.next.reserve(identities.size());
    size_t previous = 0;
    for (size_t begin = 0; begin < identities.size();) {
      size_t end = begin + 1;
      const auto [key, i] = identities[begin];
      while (end < identities.size() && identities[end].key == key)
        ++end;
      const bool unique = end == begin + 1;
      begin = end;
      // Count duplicates before rejecting invalid transforms: a broken
      // instance with the same identity still makes correspondence ambiguous.
      if (!unique || !finite(instances.transform(i)))
        continue;
      Matrix clip{};
      for (unsigned c = 0; c < 4; ++c)
        for (unsigned r = 0; r < 4; ++r)
          for (unsigned k = 0; k < 4; ++k)
            clip[c * 4 + r] +=
                camera[k * 4 + r] * instances.transform(i)[c * 4 + k];
      if (!finite(clip))
        continue;
      result.next.push_back({key, clip, instances.transform(i), uint32_t(i)});
      while (previous < previous_.size() && previous_[previous].key < key)
        ++previous;
      if (!reset && previous < previous_.size() &&
          previous_[previous].key == key) {
        result.transforms[i].previousClip = previous_[previous].clip;
        result.transforms[i].flags[0] = 1;
        result.transforms[i].flags[1] = previous_[previous].instance;
        result.transforms[i].flags[2] =
            std::memcmp(instances.transform(i).data(),
                        previous_[previous].world.data(), sizeof(Matrix)) == 0;
      }
    }
    return result;
  }
  Candidate prepare(const Matrix& camera, std::span<const Instance> instances,
                    std::span<const uint64_t> keys, bool reset) const {
    return prepare(camera, InstanceView(instances), keys, reset);
  }
  void submitted(Candidate &&candidate) noexcept {
    previous_.swap(candidate.next);
  }
};
} // namespace ovr::detail
