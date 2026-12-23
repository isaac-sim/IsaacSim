// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#ifndef OVR_SOFTWARE_BOUNDS_GLSL
#define OVR_SOFTWARE_BOUNDS_GLSL
// With a fixed-sign homogeneous divisor, each divided coordinate reaches
// its extrema at box corners. Crossing w=0 requires unbounded traversal.
bool swProjectiveBounds(vec3 low,vec3 high,mat4 transform,vec3 origin,
                        out vec3 minimum,out vec3 maximum) {
    minimum=vec3(3.402823466e38);maximum=-minimum;
    float minimumW=3.402823466e38,maximumW=-3.402823466e38;
    bool bounded=true;
    for(uint corner=0u;corner<8u;++corner) {
        vec3 p=mix(low,high,bvec3((corner&1u)!=0u,(corner&2u)!=0u,(corner&4u)!=0u));
        vec4 h=transform*vec4(p,1);
        minimumW=min(minimumW,h.w);maximumW=max(maximumW,h.w);
        vec3 world=h.xyz/h.w-origin;
        bounded=bounded && !any(isnan(h)) && !any(isinf(h)) &&
                !any(isnan(world)) && !any(isinf(world));
        minimum=min(minimum,world);maximum=max(maximum,world);
    }
    return bounded && (minimumW>0 || maximumW<0);
}
#endif
