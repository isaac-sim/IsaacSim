// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#extension GL_GOOGLE_include_directive : require
#include "lighting.glsl"
layout(set=0,binding=2) uniform sampler2D cameraDepth;
layout(set=0,binding=3) uniform sampler2D cameraNormal;
vec3 relativePosition(vec2 uv,float depth) {
    // Main camera and prepass use a negative-height Vulkan viewport.
    vec4 p=lighting.inverseViewProjection*vec4(uv.x*2-1,1-uv.y*2,depth,1);
    return p.xyz/p.w;
}
vec3 cameraForward() {
    return normalize(relativePosition(vec2(.5),.25)-relativePosition(vec2(.5),.75));
}

// Nearest depth belongs to a texel center, not the floating lookup position.
vec3 depthPosition(vec2 uv,float depth) {
    vec2 size=vec2(textureSize(cameraDepth,0));
    vec2 pixel=clamp(floor(uv*size),vec2(0),size-1);
    return relativePosition((pixel+.5)/size,depth);
}
