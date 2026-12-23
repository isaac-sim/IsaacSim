// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#ifndef OVR_MIP_EXTENT_GLSL
#define OVR_MIP_EXTENT_GLSL
// Keep the image-size query at a constant LOD. The integer shift may vary per
// invocation, including within a fragment quad. This also handles non-power-
// of-two dimensions and the negative leaf sentinel in hierarchy traversal.
ivec2 mipExtent(ivec2 base,int level) {
    return max(ivec2(1),base>>clamp(level,0,31));
}
#endif
