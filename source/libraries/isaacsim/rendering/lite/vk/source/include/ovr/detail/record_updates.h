// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <cstring>
#include <ovr/retained_records.h>
#include <span>
#include <stdexcept>
#include <type_traits>
#include <vector>

namespace ovr::detail {
// CPU-owned comparison state for a persistent, fenced GPU record table.
// Never read mapped GPU/BAR memory to discover changes. Full input snapshots
// remain supported, including edits, shrink/grow and reordered records.
template <class T> class RecordUpdates {
  static_assert(std::is_trivially_copyable_v<T>);

public:
  using Range = typename RetainedRecords<T>::Range;

private:
  std::vector<T> previous_;
  std::vector<Range> ranges_;
  size_t changed_{};
  typename RetainedRecords<T>::Version version_{};

public:
  void reset() {
    previous_.clear();
    ranges_.clear();
    changed_ = 0;
    version_ = {};
  }
  size_t changedRecords() const { return changed_; }
  size_t changedBytes() const { return changed_ * sizeof(T); }
  size_t ranges() const { return ranges_.size(); }
  std::span<const Range> changedRanges() const { return ranges_; }
  std::span<const T> previousRecords() const { return previous_; }
  void copyTo(std::span<T> destination, std::span<const T> source,
              const RetainedRecords<T> *retained = nullptr) {
    if (destination.size() < source.size())
      throw std::invalid_argument("Record update destination is too small");
    if (retained && (retained->data() != source.data() ||
                     retained->size() != source.size()))
      throw std::invalid_argument("Retained record source mismatch");
    ranges_.clear();
    changed_ = 0;
    const bool sparse = retained && previous_.size() == source.size() &&
                        retained->changesSince(version_, ranges_);
    if (sparse) {
      for (const auto range : ranges_) changed_ += range.count;
    } else for (size_t i = 0; i < source.size(); ++i) {
      if (i < previous_.size() &&
          std::memcmp(&previous_[i], &source[i], sizeof(T)) == 0)
        continue;
      if (!ranges_.empty() && ranges_.back().first + ranges_.back().count == i)
        ++ranges_.back().count;
      else
        ranges_.push_back({i, 1});
      ++changed_;
    }
    // Finish all potentially throwing allocation before touching the GPU.
    previous_.resize(source.size());
    for (const auto &range : ranges_) {
      const size_t bytes = range.count * sizeof(T);
      std::memcpy(destination.data() + range.first, source.data() + range.first,
                  bytes);
      std::memcpy(previous_.data() + range.first, source.data() + range.first,
                  bytes);
    }
    version_ =
        retained ? retained->version() : typename RetainedRecords<T>::Version{};
  }
};
} // namespace ovr::detail
