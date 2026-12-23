// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// The first 256 words are ordinary indirect draw counts. The remaining
// private storage holds per-view seed commands and this slot's caster history.
layout(set=0,binding=3,std430) buffer CaptureState { uint state[]; };
const uint seedBase=256u, dirtyBase=1280u, changedCount=1536u, changedBase=1537u;
// Environment capture has no shadow seeds. Its diagnostics reuse that range
// for per-view instanced command totals.
const uint environmentCommandBase=seedBase;
uint recordBase(uint record) { return ((changedBase+capture.info.x+3u)&~3u)+record*40u; }
vec4 load4(uint offset) { return uintBitsToFloat(uvec4(state[offset],state[offset+1],state[offset+2],state[offset+3])); }
void store4(uint offset,vec4 value) {
    uvec4 bits=floatBitsToUint(value);
    for(uint i=0u;i<4u;++i)state[offset+i]=bits[i];
}
bool finite4(vec4 v) { return !any(isnan(v)) && !any(isinf(v)); }
bool worldVisible(vec4 lower,vec4 upper,uint view) {
    if(!finite4(lower) || !finite4(upper) || any(greaterThan(lower.xyz,upper.xyz)))return true;
    vec4 center=vec4(lower.xyz*.5+upper.xyz*.5,1);
    vec4 radius=vec4(upper.xyz*.5-lower.xyz*.5,0);
    mat4 rows=transpose(capture.matrices[view]);
    for(uint p=0u;p<6u;++p) {
        vec4 plane=p==4u?rows[2]:rows[3]+(p%2u==0u?1:-1)*rows[p/2u];
        vec4 magnitude=p==4u?abs(rows[2]):abs(rows[3])+abs(rows[p/2u]);
        float maximum=dot(plane,center)+dot(abs(plane),radius);
        float bound=dot(magnitude,abs(center)+radius);
        if(!isnan(maximum) && !isinf(maximum) && !isnan(bound) && !isinf(bound) &&
            maximum < -2e-5*max(1,bound))return false;
    }
    return true;
}
