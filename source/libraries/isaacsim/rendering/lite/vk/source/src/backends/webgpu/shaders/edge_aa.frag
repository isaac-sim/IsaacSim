#version 460
// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// Edge-aware anti-aliasing on the display-encoded colour, as the Vulkan
// backend's edge_aa.comp (guide H36): where the 3x3 luma contrast exceeds a
// threshold, blend toward the 3x3 mean, up to 75%. Flat regions keep their
// exact values. WebGPU draws it as a fullscreen pass that reads a copy of the
// frame, so the colour target needs no storage binding.
layout(location=0) out vec4 color;
layout(set=0,binding=0) uniform texture2D source;
layout(set=0,binding=1) uniform sampler unusedSampler;
const float threshold=.05;
const float strength=.75;
void main() {
    ivec2 p=ivec2(gl_FragCoord.xy);
    ivec2 last=textureSize(sampler2D(source,unusedSampler),0)-1;
    vec4 centre=texelFetch(sampler2D(source,unusedSampler),p,0);
    vec3 sum=vec3(0);float low=1e9,high=-1e9;
    for(int y=-1;y<=1;++y)for(int x=-1;x<=1;++x) {
        vec3 c=texelFetch(sampler2D(source,unusedSampler),clamp(p+ivec2(x,y),ivec2(0),last),0).rgb;
        float luma=dot(c,vec3(.299,.587,.114));
        low=min(low,luma);high=max(high,luma);sum+=c;
    }
    float weight=clamp((high-low-threshold)/max(threshold,1e-6),0,1)*strength;
    color=vec4(mix(centre.rgb,sum/9,weight),centre.a);
}
