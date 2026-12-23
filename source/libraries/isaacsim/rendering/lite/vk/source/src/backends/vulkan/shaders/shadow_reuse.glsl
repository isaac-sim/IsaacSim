// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// Compiled only into the non-RT, 1x diagnostic visibility module. This records
// a sufficient reuse certificate while still performing every ordinary query.
#include "../../../shaders/shadow_reuse_layout.h"
// First 64 bytes of the renderer's UBO; preparation also reads a view mask.
layout(set=1,binding=1,std140) uniform ShadowReuseParameters {
    uvec4 dataLayout; // Diagnostic base word, width, height, light count.
    uvec4 control;    // Previous inputs eligible; remaining words reserved.
    uvec4 atlas;      // Tile size, initialized view count; remaining reserved.
    uvec4 reserved;
} shadowReuse;
uint shadowReuseRawQueries=0u,shadowReusePcfQueries=0u;
bool shadowReuseTouchedDirty=false;
uvec4 shadowReuseCounts[3]=uvec4[3](uvec4(0),uvec4(0),uvec4(0));
shared uvec4 shadowReuseGroup[192];
void shadowReuseBegin() {
    shadowReuseRawQueries=0u;
    shadowReusePcfQueries=0u;
    shadowReuseTouchedDirty=false;
}
bool shadowReuseDirtyBlock(ivec2 pixel) {
    pixel=clamp(pixel,ivec2(0),ivec2(OVR_SHADOW_REUSE_ATLAS_SIDE-1u));
    uvec2 block=uvec2(pixel)/OVR_SHADOW_REUSE_BLOCK_SIDE;
    uint at=shadowReuse.dataLayout.x+OVR_SHADOW_REUSE_MASK_OFFSET+
        block.y*OVR_SHADOW_REUSE_BLOCK_COLUMNS+block.x;
    return visibility[at]!=0u;
}
void shadowReuseRaw(ivec2 pixel) {
    ++shadowReuseRawQueries;
    if(shadowReuse.control.x!=0u && !shadowReuseTouchedDirty)
        shadowReuseTouchedDirty=shadowReuseDirtyBlock(pixel);
}
void shadowReuseCompare(vec2 atlasUv) {
    ++shadowReusePcfQueries;
    if(shadowReuse.control.x==0u || shadowReuseTouchedDirty)return;
    // Use the exact atlas-coordinate expression passed to the sampler. Its
    // nominal bilinear support is floor(uv*extent-.5)+{0,1}^2. A one-texel
    // guard on each side covers sampler coordinate quantization at boundaries;
    // do not drop nominal zero-weight neighbors. Block coarsening adds further
    // conservative false positives without missing a possible dependency.
    ivec2 nominal=ivec2(floor(atlasUv*float(OVR_SHADOW_REUSE_ATLAS_SIDE)-.5));
    ivec2 lo=clamp(nominal-1,ivec2(0),ivec2(OVR_SHADOW_REUSE_ATLAS_SIDE-1u))
        /int(OVR_SHADOW_REUSE_BLOCK_SIDE);
    ivec2 hi=clamp(nominal+2,ivec2(0),ivec2(OVR_SHADOW_REUSE_ATLAS_SIDE-1u))
        /int(OVR_SHADOW_REUSE_BLOCK_SIDE);
    for(int y=lo.y;y<=hi.y;++y)for(int x=lo.x;x<=hi.x;++x) {
        uint at=shadowReuse.dataLayout.x+OVR_SHADOW_REUSE_MASK_OFFSET+
            uint(y)*OVR_SHADOW_REUSE_BLOCK_COLUMNS+uint(x);
        if(visibility[at]!=0u)shadowReuseTouchedDirty=true;
    }
}
void shadowReuseEvent(uint index,uint value) {
    shadowReuseCounts[index/4u][index%4u]+=value;
}
void shadowReuseEnd(uint address,uint valueAddress,uint newBits) {
    shadowReuseEvent(OVR_SHADOW_REUSE_EVALUATIONS,1u);
    shadowReuseEvent(OVR_SHADOW_REUSE_RAW,shadowReuseRawQueries);
    shadowReuseEvent(OVR_SHADOW_REUSE_PCF,shadowReusePcfQueries);
    uint receiver=shadowReuse.dataLayout.x+OVR_SHADOW_REUSE_RECEIVER_OFFSET+
        address*OVR_SHADOW_REUSE_RECEIVER_WORDS;
    if(shadowReuse.control.x==0u || visibility[receiver+7u]==0u)return;
    shadowReuseEvent(OVR_SHADOW_REUSE_ELIGIBLE,1u);
    if(shadowReuseTouchedDirty) {
        shadowReuseEvent(OVR_SHADOW_REUSE_DIRTY,1u);
        return;
    }
    // With identical light/sampler inputs and exact receiver bits, absence of
    // changed queried texels preserves the old execution by first divergence.
    // Keep the old value in the existing buffer until this check completes.
    shadowReuseEvent(OVR_SHADOW_REUSE_CERTIFIED,1u);
    shadowReuseEvent(OVR_SHADOW_REUSE_CERTIFIED_RAW,shadowReuseRawQueries);
    shadowReuseEvent(OVR_SHADOW_REUSE_CERTIFIED_PCF,shadowReusePcfQueries);
    if(visibility[valueAddress]!=newBits)
        shadowReuseEvent(OVR_SHADOW_REUSE_MISMATCH,1u);
}
void writeShadowReuseProfile() {
    for(uint i=0u;i<3u;++i)
        shadowReuseGroup[gl_LocalInvocationIndex*3u+i]=shadowReuseCounts[i];
    barrier();
    if(gl_LocalInvocationIndex!=0u)return;
    uvec4 sums[3]=uvec4[3](uvec4(0),uvec4(0),uvec4(0));
    for(uint lane=0u;lane<64u;++lane)
        for(uint i=0u;i<3u;++i)sums[i]+=shadowReuseGroup[lane*3u+i];
    for(uint i=0u;i<OVR_SHADOW_REUSE_COUNTERS;++i) {
        uint value=sums[i/4u][i%4u];
        if(value==0u)continue;
        uint at=shadowReuse.dataLayout.x+2u*i;
        uint old=atomicAdd(visibility[at],value);
        if(old>0xffffffffu-value)atomicAdd(visibility[at+1u],1u);
    }
}
