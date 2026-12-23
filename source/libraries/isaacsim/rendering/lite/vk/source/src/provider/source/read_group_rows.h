// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "stage_api.h"
#include <string_view>

namespace ovr::source {
namespace detail {
// A row callback dereferences CPU memory. Validate compact storage and size
// arithmetic before exposing a span, including legacy scalar-lane tensors that
// do not require a ReadGroupView shape adapter.
inline bool read_row_tensor_bytes(const DLTensor& tensor, size_t& bytes) {
    if (tensor.device.device_type != kDLCPU || tensor.ndim < 0 ||
        !tensor.dtype.bits || !tensor.dtype.lanes || (tensor.ndim && !tensor.shape)) return false;
    size_t elements = 1;
    for (int i = 0; i < tensor.ndim; ++i) {
        if (tensor.shape[i] < 0 || (elements && uint64_t(tensor.shape[i]) > SIZE_MAX / elements)) return false;
        elements *= size_t(tensor.shape[i]);
    }
    const auto width = dl_elem_bytes(tensor.dtype);
    if (elements > SIZE_MAX / width) return false;
    bytes = elements * width;
    if (tensor.byte_offset > SIZE_MAX - bytes) return false;
    if (elements && tensor.strides) {
        size_t stride = 1;
        for (int i = tensor.ndim - 1; i >= 0; --i) {
            if (tensor.shape[i] > 1 && (tensor.strides[i] < 0 || uint64_t(tensor.strides[i]) != stride)) return false;
            stride *= size_t(tensor.shape[i]);
        }
    }
    return true;
}
} // namespace detail
// Borrowed CPU rows, without path resolution, generic snapshot allocation or
// SDK calls. The caller keeps the original group leased through every callback;
// callbacks retaining bytes beyond this call must retain that lease or copy.
// Normalize component dimensions with ReadGroupView before visiting. Prim-list
// selection is separate: logical rows map through prims.index_map or offset.
// No arrival order, historical precedence or absence coverage is inferred here.
// A false return may follow earlier callbacks: callers publish transactionally.
// fail(message) reports transport errors and returns false; callback refusal is
// returned directly, preserving the consumer's own error.
template<class Record, class Fail>
bool visit_read_group_rows(const ReadColumn& g, Record&& record, Fail&& fail) {
    const uint32_t logical_count = g.prims.count;
    if (logical_count == 0) return true;
    if (g.is_delete) {
        for (uint32_t logical = 0; logical < logical_count; ++logical)
            if (!record(logical, nullptr, 0, true)) return false;
        return true;
    }

    if (g.data.cuda_sync.stream || g.data.cuda_sync.wait_event) {
        return fail("device-resident group");
    }
    if (g.data.index_map && g.data.mask) {
        return fail("group carries both index_map and mask");
    }
    if (g.data.tensor_count == 0 || !g.data.tensors) {
        return fail("value group without tensors");
    }

    const size_t data_rows = g.data.count ? static_cast<size_t>(g.data.count)
                                          : static_cast<size_t>(logical_count);
    const bool is_per_row = g.is_array && g.data.tensor_count == data_rows;
    if (!is_per_row && (g.is_array || g.data.tensor_count != 1)) {
        return fail("unrecognized group transport");
    }

    const DLTensor& tv = g.data.tensors[0];
    size_t value_total = 0;
    const bool mapped_fixed_rows = !g.is_array && g.data.index_map;
    if (mapped_fixed_rows) {
        // A data index maps a logical element to a physical tensor row.
        // data.count is the logical count, never the backing row count.
        // Preserve compact trailing dimensions for foreign fixed row tuples;
        // native read tensors encode that tuple width in dtype.lanes instead.
        if (g.data.count != logical_count || tv.ndim <= 0 || !tv.shape ||
            tv.device.device_type != kDLCPU || !tv.dtype.bits || !tv.dtype.lanes) {
            return fail("malformed mapped fixed tensor");
        }
        size_t elements = 1;
        for (int dimension = tv.ndim - 1; dimension >= 0; --dimension) {
            if (tv.shape[dimension] <= 0 ||
                (tv.strides && (tv.strides[dimension] < 0 ||
                    static_cast<uint64_t>(tv.strides[dimension]) != elements)) ||
                static_cast<uint64_t>(tv.shape[dimension]) > SIZE_MAX / elements) {
                return fail("noncompact or invalid mapped fixed shape");
            }
            elements *= static_cast<size_t>(tv.shape[dimension]);
        }
        const size_t element_bytes = dl_elem_bytes(tv.dtype);
        if (!element_bytes || elements > SIZE_MAX / element_bytes) {
            return fail("mapped fixed tensor size overflow");
        }
        value_total = elements * element_bytes;
        if (tv.byte_offset > SIZE_MAX - value_total) {
            return fail("mapped fixed tensor offset overflow");
        }
    } else if (!detail::read_row_tensor_bytes(tv, value_total)) {
        return fail("malformed value tensor");
    }
    const uint8_t* values = tv.data
                                ? static_cast<const uint8_t*>(tv.data) + tv.byte_offset
                                : nullptr;

    size_t value_rows = 0, value_row_bytes = 0;
    if (!g.is_array) {
        // Fixed row stride = total_bytes / rows (NOT one dtype element per
        // prim — a fixed multi-element row like extent is 2 float3 elements).
        // Unmapped legacy producers can flatten multiple elements per row.
        // Only an explicit data map selects the physical leading-axis layout.
        value_rows = mapped_fixed_rows ? static_cast<size_t>(tv.shape[0])
                                       : (data_rows ? data_rows : 1);
        if (value_total % value_rows != 0) {
            return fail("fixed group rows do not divide the payload");
        }
        value_row_bytes = value_total / value_rows;
    }

    for (uint32_t logical = 0; logical < logical_count; ++logical) {
        if (g.data.mask) {
            const uint64_t word = g.data.mask[logical / 64];
            if ((word & (uint64_t(1) << (logical % 64))) == 0) continue;
        }
        const uint32_t data_slot = g.data.index_map ? g.data.index_map[logical] : logical;
        const uint8_t* row = nullptr;
        size_t nbytes = 0;
        if (g.is_array) {
            if (data_slot >= g.data.tensor_count) {
                return fail("per-row tensor slot out of range");
            }
            const DLTensor& rt = g.data.tensors[data_slot];
            if (!detail::read_row_tensor_bytes(rt, nbytes)) {
                return fail("malformed row tensor");
            }
            row = rt.data ? static_cast<const uint8_t*>(rt.data) + rt.byte_offset : nullptr;
        } else {
            if (data_slot >= value_rows) {
                return fail("fixed row slot out of range");
            }
            row = values ? values + static_cast<size_t>(data_slot) * value_row_bytes : nullptr;
            nbytes = value_row_bytes;
        }
        if (nbytes != 0 && !row) {
            return fail("NULL row payload");
        }
        if (!record(logical, row, nbytes, false)) return false;
    }
    return true;
}
} // namespace ovr::source
