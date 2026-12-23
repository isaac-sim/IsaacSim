// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
// Borrow public payloads while presenting one component layout to ingestion.
#pragma once
#include "read_column.h"
#include <ovstage/ovstage.h>
#include <cstdint>
#include <limits>
#include <vector>

namespace ovr::source {

// OVStage 0.2 represents tuples in dtype.lanes; 0.3 returns scalar lanes and
// trailing component axes (including two axes for square matrices). Retained
// renderer records use the former element description. Adapt descriptors only:
// no payload copy, no SDK-owned metadata mutation, and no pointer escapes the
// leased native group. Release the ORIGINAL group, never this borrowed view.
// This is a layout adapter, not a substitute for transport/device validation.
class ReadGroupView {
public:
    explicit ReadGroupView(const ReadColumn& group) : group_(group) {
        if (group.is_delete || !group.data.tensors) return;
        bool expanded = false;
        for (size_t i = 0; i < group.data.tensor_count; ++i) {
            const auto& tensor = group.data.tensors[i];
            expanded |= tensor.dtype.lanes == 1 && tensor.ndim > 1;
        }
        if (!expanded) return; // Old SDK and scalar reads allocate nothing.

        tensors_.assign(group.data.tensors, group.data.tensors + group.data.tensor_count);
        rows_.resize(tensors_.size());
        for (size_t i = 0; i < tensors_.size(); ++i) {
            auto& tensor = tensors_[i];
            if (tensor.dtype.lanes != 1 || tensor.ndim <= 1) continue;
            if (!tensor.shape || tensor.shape[0] < 0 || !tensor.dtype.bits || tensor.dtype.bits % 8) {
                valid_ = false; return;
            }
            size_t components = 1;
            for (int32_t axis = tensor.ndim - 1; axis > 0; --axis) {
                const auto width = tensor.shape[axis];
                if (width <= 0 || width > std::numeric_limits<uint16_t>::max() / components ||
                    (tensor.strides && width > 1 && tensor.strides[axis] != int64_t(components))) {
                    valid_ = false; return;
                }
                components *= size_t(width);
            }
            if (tensor.strides && tensor.shape[0] > 1 && tensor.strides[0] != int64_t(components)) {
                valid_ = false; return;
            }
            const size_t element_bytes = components * (tensor.dtype.bits / 8);
            if (uint64_t(tensor.shape[0]) > std::numeric_limits<size_t>::max() / element_bytes ||
                tensor.byte_offset > std::numeric_limits<size_t>::max() -
                    size_t(tensor.shape[0]) * element_bytes) {
                valid_ = false; return;
            }
            rows_[i] = tensor.shape[0];
            tensor.dtype.lanes = uint16_t(components);
            tensor.ndim = 1;
            tensor.shape = &rows_[i];
            tensor.strides = &unit_stride_;
        }
        group_.data.tensors = tensors_.data();
    }
    ReadGroupView(const ReadGroupView&) = delete;
    ReadGroupView& operator=(const ReadGroupView&) = delete;
    bool valid() const { return valid_; }
    const ReadColumn& get() const { return group_; }

private:
    ReadColumn group_;
    std::vector<DLTensor> tensors_;
    std::vector<int64_t> rows_;
    int64_t unit_stride_ = 1;
    bool valid_ = true;
};
} // namespace ovr::source
