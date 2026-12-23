// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <ovr/detail/shadow_atlas.h>
#include <vulkan/vulkan.h>

namespace ovr::detail {
// Half-open framebuffer rectangles for affine environment captures. Old and
// new bounds are both required; a caster removal must expose prior contents.
VkRect2D environmentCaptureRegion(const ShadowMatrix &matrix,
                                 std::span<const ShadowBounds> changed,
                                 const std::array<float, 4> &origin,
                                 uint32_t resolution, float subpixelGuard);
} // namespace ovr::detail
