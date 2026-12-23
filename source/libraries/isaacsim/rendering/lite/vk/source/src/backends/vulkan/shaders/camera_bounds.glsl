// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

bool finite4(vec4 v) { return !any(isnan(v)) && !any(isinf(v)); }
uint classifyBounds(vec4 lower, vec4 upper, uint instance) {
    if(!finite4(lower) || !finite4(upper) || any(greaterThan(lower.xyz,upper.xyz))) return 1u;
    uint base=instance*16u;
    vec4 center=vec4(0),radius=vec4(0);
    for(uint row=0u;row<4u;++row) {
        center[row]=instances[base+12u+row];
        float magnitude=abs(center[row]);
        for(uint c=0u;c<3u;++c) {
            float scale=instances[base+4u*c+row];
            center[row]+=scale*(lower[c]*.5+upper[c]*.5);
            radius[row]+=abs(scale)*(upper[c]*.5-lower[c]*.5);
            magnitude+=abs(scale)*max(abs(lower[c]),abs(upper[c]));
        }
        radius[row]+=2e-5*max(1,magnitude);
    }
    if(!finite4(center) || !finite4(radius)) return 1u;
    mat4 rows=transpose(camera.viewProjection);
    for(uint i=0u;i<4u;++i) if(!finite4(rows[i])) return 1u;
    bool inside=true;
    for(uint p=0u;p<6u;++p) {
        vec4 plane=p==4u ? rows[2] : rows[3]+(p%2u==0u?1:-1)*rows[p/2u];
        vec4 absolutePlane=p==4u ? abs(rows[2]) : abs(rows[3])+abs(rows[p/2u]);
        float maximum=dot(plane,center)+dot(abs(plane),radius);
        float magnitude=dot(absolutePlane,abs(center)+radius);
        if(!isnan(maximum) && !isinf(maximum) && !isnan(magnitude) && !isinf(magnitude) &&
           maximum < -2e-5*max(1,magnitude)) return 0u;
        float minimum=dot(plane,center)-dot(abs(plane),radius);
        inside=inside && !isnan(minimum) && !isinf(minimum) &&
            !isnan(magnitude) && !isinf(magnitude) && minimum>2e-5*max(1,magnitude);
    }
    return inside?2u:1u;
}

bool visibleBounds(vec4 lower, vec4 upper, uint instance) {
    return classifyBounds(lower,upper,instance)!=0u;
}
