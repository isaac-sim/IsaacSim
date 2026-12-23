// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#ifndef OVR_REGIONAL_RASTER_LAYOUT_H
#define OVR_REGIONAL_RASTER_LAYOUT_H
// Byte76 raster-control flag, independent of split-layout and facing bits.
#define OVR_RASTER_REGIONAL_PROVOKING_BIT 4u
// A provoking page uses eight low bits. 0..127 addresses the first corner
// of that local triangle; 128..255 addresses an ordinary cluster vertex.
// The first index of each triangle carries its ID without a remap allocation.
#define OVR_REGIONAL_PROVOKING_SHIFT 8u
#define OVR_REGIONAL_PROVOKING_VERTEX_BIT 128u
#endif
