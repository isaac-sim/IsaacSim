// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <cstddef>
#include <cstdint>
struct ovgl_renderer;
struct be_ctx;
// Private bridge helpers. Opaque IDs are renderer-local and retained while their scene identity survives;
// they are neither USD authored instance IDs nor pointers to another backend.
extern "C" {
uint64_t ovr_selection_geometry_id(const ovgl_renderer*, size_t hit);
uint64_t ovr_product_selection_geometry_id(const be_ctx*, size_t product, size_t hit);
uint64_t ovr_immediate_selection_geometry_id(const be_ctx*, size_t hit);
}
