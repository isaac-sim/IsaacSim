// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <ovr/detail/record_updates.h>

namespace ovr::detail {
// Tracks publication separately from the CPU comparison/staging snapshot. If
// recording fails after staging advances, the next attempt must still publish
// those bytes, even when RecordUpdates reports no new changes.
template <class T> class RecordUploadPlan {
public:
  using Range = typename RecordUpdates<T>::Range;

  void prepare(std::span<const Range> changed, size_t count) {
    const Range all{0,count};
    prepare(changed,count,count ? std::span<const Range>(&all,1) : std::span<const Range>{});
  }
  // Mixed CPU/GPU buffers have holes that CPU staging never initializes.
  // Recovery republishes only the complete CPU-owned coverage, which may change
  // between failed attempts. Both lists must be sorted, disjoint and in bounds.
  void prepare(std::span<const Range> changed, size_t count,
               std::span<const Range> coverage) {
    const auto validate=[count](std::span<const Range> ranges) {
      size_t end=0;
      for (auto range:ranges) {
        if (!range.count || range.first<end || range.first>count || range.count>count-range.first)
          throw std::invalid_argument("Invalid record upload range");
        end=range.first+range.count;
      }
    };
    validate(changed);validate(coverage);
    size_t covered=0;
    for (auto range:changed) {
      size_t cursor=range.first;
      while(covered<coverage.size() && coverage[covered].first+coverage[covered].count<=cursor) ++covered;
      for(size_t i=covered;i<coverage.size() && cursor<range.first+range.count;++i) {
        if(coverage[i].first>cursor) break;
        cursor=std::max(cursor,coverage[i].first+coverage[i].count);
      }
      if(cursor<range.first+range.count)
        throw std::invalid_argument("Record upload exceeds CPU-owned coverage");
    }
    const bool retry = pending_;
    // Set this before allocation: failure must also force a complete retry.
    pending_ = count && (retry || !changed.empty());
    ranges_.clear();
    if (!pending_)
      return;
    if (retry)
      ranges_.assign(coverage.begin(),coverage.end());
    else
      ranges_.assign(changed.begin(), changed.end());
  }
  std::span<const Range> ranges() const { return ranges_; }
  void submitted() noexcept { pending_ = false; }
  void reset() noexcept {
    pending_ = false;
    ranges_.clear();
  }

private:
  bool pending_{};
  std::vector<Range> ranges_;
};
} // namespace ovr::detail
