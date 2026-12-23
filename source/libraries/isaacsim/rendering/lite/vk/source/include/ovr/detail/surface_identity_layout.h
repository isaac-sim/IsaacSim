// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#ifndef OVR_SURFACE_IDENTITY_LAYOUT_H
#define OVR_SURFACE_IDENTITY_LAYOUT_H
// Shared C++/GLSL identity encoding. Primitive bit31 separately identifies
// regional geometry; instance bit31 preserves the authored face after accounting
// for instance reflection and the draw's hardware winding convention.
#define OVR_SURFACE_INSTANCE_BACK_FACE_BIT 0x80000000u
#define OVR_SURFACE_INSTANCE_INDEX_MASK 0x7fffffffu
#define OVR_SURFACE_MAX_INSTANCE_COUNT 0x80000000u
// Geometry vertex push word at byte76. Regional ID reconstruction retains its
// split-vertex-layout selector in bit0. Fullscreen resolve uses its own layout.
#define OVR_RASTER_CONTROL_OFFSET 76u
#define OVR_RASTER_SPLIT_VERTICES_BIT 1u
#define OVR_RASTER_CORRECT_REFLECTION_BIT 2u
#endif
