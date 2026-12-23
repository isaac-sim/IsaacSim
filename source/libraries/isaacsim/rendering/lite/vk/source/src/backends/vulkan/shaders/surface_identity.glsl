// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#ifndef OVR_SURFACE_IDENTITY_GLSL
#define OVR_SURFACE_IDENTITY_GLSL
#include "../../../../include/ovr/detail/surface_identity_layout.h"

// Keep the complete identity for correspondence and coverage comparisons.
// Only instance-buffer addressing removes the rasterizer's face bit.
uint surfaceInstanceIndex(uvec2 identity) {
    return identity.y&OVR_SURFACE_INSTANCE_INDEX_MASK;
}
bool surfaceIsFrontFacing(uvec2 identity) {
    return (identity.y&OVR_SURFACE_INSTANCE_BACK_FACE_BIT)==0u;
}
uvec2 surfaceIdentityWithFacing(uvec2 identity,bool frontFacing) {
    return uvec2(identity.x,surfaceInstanceIndex(identity)|
        (frontFacing?0u:OVR_SURFACE_INSTANCE_BACK_FACE_BIT));
}
uvec2 surfaceIdentityRemapInstance(uvec2 identity,uint instanceIndex) {
    return uvec2(identity.x,(instanceIndex&OVR_SURFACE_INSTANCE_INDEX_MASK)|
        (identity.y&OVR_SURFACE_INSTANCE_BACK_FACE_BIT));
}
#endif
