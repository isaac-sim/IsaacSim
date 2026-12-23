// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
// Bounded numeric path-list reads. One instance belongs to one leased list.
#pragma once
#include <ovx/path_dictionary/path_dictionary_types.h>
#include <algorithm>
#include <array>
#include <cstddef>
#include <limits>

namespace ovr::source {
class PathIdBlock {
public:
    explicit PathIdBlock(size_t count) : count_(count) {}
    void reset(size_t count, bool dense = true) {
        count_ = count;
        dense_ = dense;
        begin_ = std::numeric_limits<size_t>::max();
        end_ = 0;
    }
    template<class Fetch>
    bool get(size_t index, ovx_primpath_t* out, Fetch&& fetch) const {
        if (!out || index >= count_) return false;
        if (index < begin_ || index >= end_) {
            const size_t begin = dense_ ? index - index % capacity : index;
            const size_t count = dense_ ? std::min(capacity, count_ - begin) : 1;
            // A failed/short fetch may have overwritten part of the old block.
            // Invalidate before calling it, including when revisiting old rows.
            begin_ = std::numeric_limits<size_t>::max();
            end_ = 0;
            if (!fetch(begin, count, paths_.data())) return false;
            begin_ = begin;
            end_ = begin + count;
        }
        *out = paths_[index - begin_];
        return true;
    }
private:
    static constexpr size_t capacity = 256;
    size_t count_;
    bool dense_ = true;
    mutable size_t begin_ = std::numeric_limits<size_t>::max(), end_ = 0;
    mutable std::array<ovx_primpath_t, capacity> paths_;
};
} // namespace ovr::source
