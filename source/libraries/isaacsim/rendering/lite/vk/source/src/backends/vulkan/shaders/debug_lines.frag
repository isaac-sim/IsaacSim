#version 460
// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

layout(set=0,binding=1) uniform sampler2D sceneDepth;
layout(location=0) flat in vec4 color;
layout(location=1) flat in float bias;
layout(location=2) flat in uint testDepth;
layout(location=3) noperspective in float acrossLine;
layout(location=4) flat in float halfWidth;
layout(location=5) flat in vec2 inverseExtent;
layout(location=0) out vec4 outputColor;
void main() {
    ivec2 depthExtent=textureSize(sceneDepth,0);
    ivec2 at=min(ivec2(gl_FragCoord.xy*inverseExtent*vec2(depthExtent)),depthExtent-1);
    if(testDepth!=0 && gl_FragCoord.z+bias<texelFetch(sceneDepth,at,0).r)discard;
    // Screen-linear distance avoids perspective-dependent width/coverage.
    // Width is in output pixels; this is independent of scene MSAA.
    float coverage=clamp(min(acrossLine+.5,halfWidth)-
                         max(acrossLine-.5,-halfWidth),0,1);
    outputColor=vec4(color.rgb,color.a*coverage);
}
