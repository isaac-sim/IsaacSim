// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <string_view>

namespace ovrtx_ovgl_detail {

// LdrColorSD is the stock omni.syntheticdata/Replicator spelling for the
// final LDR color image. Preserve the requested spelling in the output while
// selecting the same raster payload as the viewport-oriented LdrColor name.
inline bool is_color_render_var(std::string_view name) noexcept {
    return name == "LdrColor" || name == "LdrColorSD";
}

}  // namespace ovrtx_ovgl_detail
