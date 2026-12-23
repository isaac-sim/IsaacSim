// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include "frame_storage.h"
#include "renderer_interface.h"
#include <span>
#include <string_view>
// Retire resources for products no longer selected, including stage detach.
ovgl_result_t ovr_retain_render_products(ovgl_renderer_t*, std::span<const std::string_view>);
// Scoped by the public step wrapper; false outside an opted-in async step.
bool ovr_allow_deferred_frame() noexcept;
extern "C" void ovr_set_dma_buf_output(ovgl_renderer_t *, bool enabled);
// Scene-scale policy for the backend created next (RendererOptions::largeScene).
extern "C" void ovr_set_large_scene(ovgl_renderer_t *, bool enabled);
// Internal publication seam: retained device output or the existing host path.
extern "C" ovgl_result_t ovr_render_frame(ovgl_renderer_t *, ovstage_ordinal_t,
                               ovrtx_ovgl_detail::FrameBuffer *, int, int,
                               const char* product = nullptr);

// Internal depth product path: no color allocation/publication.
extern "C" ovgl_result_t ovr_render_depth_frame(ovgl_renderer_t *,
                                                ovstage_ordinal_t, int, int,
                                                const char* product = nullptr);
