// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <stdint.h>

// Packed per-material UDIM tile coverage shared by scene translation and Vulkan.
typedef struct {
    int32_t bounds[4];
    uint32_t valid[4];
} GpuUdimLayout;
