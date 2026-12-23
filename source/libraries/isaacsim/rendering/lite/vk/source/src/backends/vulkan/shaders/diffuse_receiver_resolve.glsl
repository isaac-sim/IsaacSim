// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#ifndef OVR_DIFFUSE_RECEIVER_RESOLVE_GLSL
#define OVR_DIFFUSE_RECEIVER_RESOLVE_GLSL
layout(set=0,binding=26,std430) buffer DiffuseResolveOutput {
    uvec4 receiverResolveCounts; // gathers, reconstructed, fallback, reserved
};
layout(set=0,binding=27,std140) uniform DiffuseResolveParameters {
    uvec4 receiverResolveExtent; // full extent, stride, active
    mat4 receiverResolveCamera;
    uvec4 receiverResolveGeometry; // vertex count, split, reduced extent
    vec4 receiverResolveEdge; // final interval correction xy, preceding sample zw
};
#ifdef OVR_DIFFUSE_RECEIVER_COMPUTE
layout(set=0,binding=28,rgba32f) uniform writeonly image2D resolvedIrradianceOutput;
layout(set=0,binding=29,rgba32ui) uniform writeonly uimage2D resolvedGuideOutput;
#else
layout(set=0,binding=30) uniform sampler2D resolvedIrradiance;
layout(set=0,binding=31) uniform usampler2D resolvedGuides;
#endif
vec3 receiverDecodeNormal(uint value) {
    vec2 xy=unpackSnorm2x16(value);
    vec3 n=vec3(xy,1-abs(xy.x)-abs(xy.y));
    if(n.z<0)n.xy=(1-abs(n.yx))*mix(vec2(-1),vec2(1),greaterThanEqual(n.xy,vec2(0)));
    return normalize(n);
}
#ifndef OVR_DIFFUSE_RECEIVER_COMPUTE
vec3 resolvedDiffuseIrradiance(uvec2 id,vec3 position,vec3 normal,vec3 geometric) {
    vec2 grid=(gl_FragCoord.xy-.5)/float(receiverResolveExtent.z)-.5;
    // A partial final block may clamp its sample to the last image pixel.
    // Use that shorter interval; do not blend toward a center outside the image.
    if(any(notEqual(receiverResolveEdge.xy,vec2(0))))
        grid+=max(gl_FragCoord.xy-.5-receiverResolveEdge.zw,vec2(0))*receiverResolveEdge.xy;
    vec2 uv=(grid+.5)/vec2(receiverResolveGeometry.zw);
    uvec4 primitive=textureGather(resolvedGuides,uv,0);
    uvec4 instance=textureGather(resolvedGuides,uv,1);
    ivec2 nearPixel=clamp(ivec2(floor(grid+.5)),ivec2(0),ivec2(receiverResolveGeometry.zw)-1);
    uint packedNormal=texelFetch(resolvedGuides,nearPixel,0).z;
    // Hardware filtering is safe only when its entire footprint belongs to
    // this triangle. Boundary/thin/normal-map cases keep the exact gather.
    if(all(equal(primitive,uvec4(id.x))) && all(equal(instance,uvec4(id.y))) &&
       dot(normal,receiverDecodeNormal(packedNormal))>=.99) {
        if(receiverProfile)atomicAdd(receiverResolveCounts.y,1u);
        return textureLod(resolvedIrradiance,uv,0).rgb;
    }
    if(receiverProfile)atomicAdd(receiverResolveCounts.z,1u);
    return cachedDiffuseIrradiance(id,position,normal,geometric);
}
#endif
#endif
