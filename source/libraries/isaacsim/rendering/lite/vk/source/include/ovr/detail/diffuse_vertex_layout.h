// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#ifndef OVR_DIFFUSE_VERTEX_LAYOUT_H
#define OVR_DIFFUSE_VERTEX_LAYOUT_H
// Optional deferred-diffuse vertex input, in the ordinary lighting set (0).
// The descriptor contains only the frame slot's contiguous mat4 prefix.
#define OVR_DIFFUSE_INSTANCE_TRANSFORMS_BINDING 41
// Optional exact color/normal/UV reads from the existing resident vertex buffer.
#define OVR_DIFFUSE_GEOMETRY_BINDING 42
#define OVR_DIFFUSE_GEOMETRY_COUNT_OFFSET 68u
#define OVR_DIFFUSE_GEOMETRY_LAYOUT_OFFSET 72u
#endif
