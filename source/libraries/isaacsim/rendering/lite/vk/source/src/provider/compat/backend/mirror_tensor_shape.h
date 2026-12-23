// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <array>
#include <cstdint>

namespace ovrtx_ovgl_detail {

struct OnePathTensorShape {
    std::array<int64_t, 2> dimensions{};
    int rank = 0;
};

// OVStage distinguishes a fixed column from a ragged array by both the
// is_array flag and the tensor rank. A one-path fixed write is [N], while one
// ragged row is [1, N]. Keeping this spelling in a tiny testable helper avoids
// flattening mesh arrays when heterogeneous writes are transposed by path.
inline OnePathTensorShape one_path_tensor_shape(bool is_array,
                                                int64_t element_count) {
    if (is_array)
        return {{{1, element_count}}, 2};
    return {{{element_count, 0}}, 1};
}

}  // namespace ovrtx_ovgl_detail
