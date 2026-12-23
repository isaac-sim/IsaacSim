// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// Compiled only into opt-in diagnostic shaders. Counts describe texture
// instructions, not physical texels
// fetched by PCF or GPU cache transactions.
// The software connection variant uses the same reduction/readback layout
// for proposal, connection, hierarchy and triangle events; its report has
// separate names rather than interpreting these events as texture reads.
layout(constant_id=11) const bool profileShadowSamples=false;
uvec4 shadowSampleCounts[3]=uvec4[3](uvec4(0),uvec4(0),uvec4(0));
shared uvec4 shadowSampleGroup[192];
void shadowSampleEvent(uint index) {
    if(profileShadowSamples)shadowSampleCounts[index/4u][index%4u]++;
}
void writeShadowSampleProfile() {
    if(!profileShadowSamples)return;
    for(uint i=0u;i<3u;++i)shadowSampleGroup[gl_LocalInvocationIndex*3u+i]=shadowSampleCounts[i];
    barrier();
    if(gl_LocalInvocationIndex!=0u)return;
    uvec4 sums[3]=uvec4[3](uvec4(0),uvec4(0),uvec4(0));
    for(uint i=0u;i<64u;++i) {
        for(uint j=0u;j<3u;++j)sums[j]+=shadowSampleGroup[i*3u+j];
    }
    // Profiling requires bounded dispatch: one light per workgroup.
    uint slot=uint(lights[firstLight].directionOuter.w)-1u;
    uint base=workOffset+slot*OVR_VISIBILITY_WORK_WORDS+OVR_SHADOW_SAMPLE_COUNTER_OFFSET;
    for(uint i=0u;i<OVR_SHADOW_SAMPLE_COUNTERS;++i) {
        uint value=sums[i/4u][i%4u];
        if(value==0u)continue;
        uint old=atomicAdd(visibility[base+2u*i],value);
        // Carry supports large viewports and four-origin/MSAA diagnostics
        // without requiring shaderInt64 or 64-bit atomic features.
        if(old>0xffffffffu-value)atomicAdd(visibility[base+2u*i+1u],1u);
    }
}
