#version 460
// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#extension GL_EXT_nonuniform_qualifier : require
#extension GL_GOOGLE_include_directive : require
#include "opacity.glsl"
layout(location=1) in vec2 texcoord;
layout(location=2) flat in vec3 opacityParams;
layout(location=3) flat in ivec2 opacityMap;
void main() {
    float alpha=materialAlpha(texcoord,opacityParams,opacityMap);
    // Blended surfaces (no cutout threshold, partial coverage) keep a stable
    // hashed fraction of their shadow texels equal to their coverage, so the
    // filtered lookup transmits about 1 - alpha (shadow_atlas.h,
    // OVR_BLEND_SHADOWS). Opaque texels (alpha 1) are never dropped.
    if(opacityParams.y<=0 && alpha<1) {
        uvec2 p=uvec2(gl_FragCoord.xy);
        uint h=p.x*1973u+p.y*9277u+uint(gl_PrimitiveID)*26699u;
        h=(h^(h>>13u))*1274126177u;h^=h>>16u;
        if(float(h&65535u)*(1.0/65536.0)>=alpha)discard;
    }
}
