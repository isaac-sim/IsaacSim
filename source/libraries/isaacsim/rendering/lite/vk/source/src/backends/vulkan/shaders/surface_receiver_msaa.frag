#version 460
// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#extension GL_GOOGLE_include_directive : require
#define OVR_SURFACE_RESOLVE 1
#define OVR_SURFACE_MSAA 1
#define OVR_SURFACE_CURRENT_ATTRIBUTES 1
#include "surface_reconstruct.glsl"
#include "lighting.glsl"
layout(location=0) out vec4 position;
layout(location=1) out vec4 normal;
vec3 safeNormalize(vec3 value,vec3 fallback) {
    float magnitude=dot(value,value);
    return magnitude>1e-20?value*inversesqrt(magnitude):fallback;
}
void main() {
    // Coverage, including material cutouts and transform classes, was decided
    // by the identity pass. Reconstruction writes this receiver to precisely
    // its identity's sample mask, without another geometry/material traversal.
    reconstructSurface();
    vec3 geometric=cross(surfaceCurrentDx,surfaceCurrentDy);
    vec3 N=safeNormalize(worldNormal,safeNormalize(geometric,vec3(0,0,1)));
    vec3 V=safeNormalize(lighting.eye.xyz-worldPosition,N);
    vec3 receiver=safeNormalize(geometric,N);
    if(dot(receiver,V)<0)receiver=-receiver;
    position=vec4(worldPosition,1);
    // Grouped color selects its exact sample ordinal; it does not require the
    // conservative depth bound used by the ordinary forward receiver search.
    normal=vec4(receiver,0);
}
