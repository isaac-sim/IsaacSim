// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#ifndef OVR_COVERAGE_SOURCE_GLSL
#define OVR_COVERAGE_SOURCE_GLSL
struct Prototype {vec4 minimum,maximum;uvec4 revision,draw;};
const float coverageCaptureFraction=124.0/128.0;
mat3 coverageBasis(vec3 direction) {
    vec3 d=direction/length(direction);
    vec3 right=normalize(cross(abs(d.y)<.9?vec3(0,1,0):vec3(0,0,1),d));
    return mat3(right,cross(d,right),d);
}
vec3 coveragePlanePosition(Prototype p,mat3 basis,float mean,vec2 uv) {
    float diagonal=length(p.maximum.xyz-p.minimum.xyz);
    return (p.minimum.xyz+p.maximum.xyz)*.5+basis*vec3((uv.x-.5)*diagonal/coverageCaptureFraction,
        (.5-uv.y)*diagonal/coverageCaptureFraction,(.5-mean)*2.*diagonal);
}
#endif
