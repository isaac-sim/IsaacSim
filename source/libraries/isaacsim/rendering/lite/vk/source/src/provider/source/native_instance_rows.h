// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "read_column.h"
#include <ovstage/ovstage_api/ovstage_api.h>
#include <cstring>
#include <limits>

namespace ovr::source {
// Borrowed view of scalar prototype path IDs. Prim-list selection and data-row
// selection are independent; neither index map may substitute for the other.
class NativeInstanceRows {
public:
    explicit NativeInstanceRows(const ReadColumn& group) : group_(group) {
        if (group.is_delete || group.is_array || group.data.mask ||
            group.data.tensor_count != 1 || !group.data.tensors) return;
        const auto& t = group.data.tensors[0];
        valid_ = t.device.device_type == kDLCPU && t.dtype.code == kDLUInt &&
            t.dtype.bits == 64 && t.dtype.lanes == 1 && t.ndim == 1 && t.shape &&
            t.shape[0] >= 0 && (t.data || !group.prims.count) &&
            (!t.strides || t.strides[0] == 1);
    }
    bool valid() const { return valid_; }
    bool at(size_t local, size_t pathCount, size_t& prim, ovx_primpath_t& target) const {
        if (!valid_ || local >= group_.prims.count) return false;
        const auto& t = group_.data.tensors[0];
        const size_t row = group_.data.index_map ? group_.data.index_map[local] : local;
        const size_t selected = group_.prims.index_map ? group_.prims.index_map[local]
            : size_t(group_.prims.offset) + local;
        constexpr auto max = std::numeric_limits<size_t>::max();
        if (selected >= pathCount || row >= size_t(t.shape[0]) ||
            t.byte_offset > max - sizeof(target) ||
            row > (max - sizeof(target) - t.byte_offset) / sizeof(target)) return false;
        std::memcpy(&target, static_cast<const uint8_t*>(t.data) + t.byte_offset + row*sizeof(target), sizeof(target));
        prim = selected;
        return true;
    }
private:
    const ReadColumn& group_;
    bool valid_ = false;
};
} // namespace ovr::source
