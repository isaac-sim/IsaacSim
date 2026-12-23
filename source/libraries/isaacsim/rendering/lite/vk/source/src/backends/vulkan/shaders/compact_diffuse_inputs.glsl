// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

layout(set=1,binding=1) uniform sampler2D materialNormal;
layout(set=1,binding=2) uniform sampler2D materialDepth;
layout(set=2,binding=0,r32ui) uniform uimage2D workMap;
layout(set=2,binding=1,std430) buffer Work {
    uint groupsX,groupsY,groupsZ,taskCount;
    uvec2 tasks[];
} work;
// Diffuse irradiance history (large-scene policy): the previous frame's packed
// irradiance per pixel, and the camera-relative position (previous eye) and
// encoded normal where it was evaluated. x == 0xffffffff marks no surface.
layout(set=2,binding=2,rg32ui) uniform readonly uimage2D historyIrradiance;
layout(set=2,binding=3,rgba32ui) uniform readonly uimage2D historySource;
layout(set=2,binding=4,rg32ui) uniform writeonly uimage2D irradianceOut;
layout(set=2,binding=5,rgba32ui) uniform writeonly uimage2D sourceOut;
vec3 relativePosition(ivec2 pixel) {
    vec2 ndc=(vec2(pixel)+.5)/vec2(textureSize(materialDepth,0))*2-1;
    ndc.y=-ndc.y;
    vec4 p=lighting.inverseViewProjection*vec4(ndc,texelFetch(materialDepth,pixel,0).r,1);
    return p.xyz/p.w;
}
vec3 decodeNormal(vec2 encoded) {
    vec3 n=vec3(encoded,1-abs(encoded.x)-abs(encoded.y));
    n.xy+=mix(vec2(1),vec2(-1),greaterThanEqual(n.xy,vec2(0)))*max(-n.z,0);
    return normalize(n);
}
