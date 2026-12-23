// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include "provider/frame_storage.h"
#include <limits>

namespace ovr::provider::stage {
// Shared publication layout checks and display-alpha normalization for retained frames.
inline void force_opaque_alpha(ovrtx_ovgl_detail::FrameBuffer& rgba) {
    if (rgba.gpu) return; // The raster backend writes opaque alpha in the render pass.
    for (size_t i = 3; i < rgba.size(); i += 4) rgba.data()[i] = 0xFF;
}

inline bool checked_image_byte_size(int width, int height,
                                    size_t bytes_per_pixel,
                                    size_t* out_size) {
    if (!out_size || width <= 0 || height <= 0 || bytes_per_pixel == 0)
        return false;
    const size_t w = static_cast<size_t>(width);
    const size_t h = static_cast<size_t>(height);
    if (w > std::numeric_limits<size_t>::max() / h)
        return false;
    const size_t pixels = w * h;
    if (pixels > std::numeric_limits<size_t>::max() / bytes_per_pixel)
        return false;
    *out_size = pixels * bytes_per_pixel;
    return *out_size <= ovrtx_ovgl_detail::kMaxFrameBytes;
}


}
