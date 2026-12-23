// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// One candidate per material range. History belongs to the retired frame slot;
// the seed pass reads it and only the final camera pass updates it, so both
// passes choose identical current geometry without a readback.
#ifdef OVR_CAMERA_SEED_HISTORY
layout(binding=7,std430) readonly buffer Lods { uvec4 lods[]; };
#else
layout(binding=7,std430) buffer Lods { uvec4 lods[]; };
#endif
// Diagnostic classes: 0 invisible, 1 no candidate, 2 disabled, 3 invalid,
// 4 clip crossing, 5 projected error, 6 selected. Ordinary variants discard the
// return code after selection; no diagnostic buffer or readback is required.
uint lodSelection(Record r, uvec4 lod) {
    if((camera.work.z&2u)==0u)return 2u;
    if(lod.y==0u)return 1u;
    if(any(equal(camera.work.xy,uvec2(0))))return 3u;
    if(!finite4(r.lower)||!finite4(r.upper)||any(greaterThan(r.lower.xyz,r.upper.xyz)))return 3u;
    float error=uintBitsToFloat(lod.z);
    if(isnan(error)||isinf(error)||error<0)return 3u;
    uint base=r.draw.z*16u;
    mat4 transform;
    for(uint c=0u;c<4u;++c)for(uint row=0u;row<4u;++row)transform[c][row]=instances[base+4u*c+row];
    mat4 projection=camera.viewProjection*transform;
    float nearestW=1e30;vec2 largestNdc=vec2(0);
    for(uint i=0u;i<8u;++i) {
        vec3 p=mix(r.lower.xyz,r.upper.xyz,bvec3((i&1u)!=0u,(i&2u)!=0u,(i&4u)!=0u));
        vec4 clip=projection*vec4(p,1);
        if(!finite4(clip))return 3u;
        if(clip.w<=1e-5||clip.z<=0||clip.z>=clip.w)return 4u;
        nearestW=min(nearestW,clip.w);largestNdc=max(largestNdc,abs(clip.xy/clip.w));
    }
    float wSlope=length(vec3(projection[0].w,projection[1].w,projection[2].w));
    vec2 slope=vec2(length(vec3(projection[0].x,projection[1].x,projection[2].x)),
                    length(vec3(projection[0].y,projection[1].y,projection[2].y)));
    float denominator=nearestW-error*wSlope;
    if(denominator<=1e-5)return 4u;
    // Bounds projection of the error estimate under perspective, including
    // nonuniform scale/shear. The simplifier metric itself is not a strict
    // Hausdorff bound; thin-surface coverage still needs image qualification.
    vec2 pixels=.5*vec2(camera.work.xy)*error*(slope+largestNdc*wSlope)/denominator;
    float threshold=(lod.w&1u)!=0u?1.5*lodPixels:lodPixels;
    if(any(isnan(pixels))||any(isinf(pixels)))return 3u;
    return max(pixels.x,pixels.y)<=threshold?6u:5u;
}
// Level chains (CameraWork::lodChainBit): lod.x addresses lod.y&7 table
// entries (first, count, error), finest first; lod.w&7 is the selected level+1.
// Pick the coarsest level within the projected-error threshold, using the
// wider threshold for the level already selected.
uint applyLodChain(inout Record r, uint at, bool visible, uvec4 lod) {
    uint levels=min(lod.y&7u,7u), previous=lod.w&7u, selected=0u, reason=0u;
    if(visible) {
        reason=(camera.work.z&2u)==0u?2u:any(equal(camera.work.xy,uvec2(0)))?3u:
            (!finite4(r.lower)||!finite4(r.upper)||any(greaterThan(r.lower.xyz,r.upper.xyz)))?3u:0u;
        float nearestW=1e30,wSlope=0.;vec2 largestNdc=vec2(0),slope=vec2(0);
        if(reason==0u) {
            uint base=r.draw.z*16u;
            mat4 transform;
            for(uint c=0u;c<4u;++c)for(uint row=0u;row<4u;++row)transform[c][row]=instances[base+4u*c+row];
            mat4 projection=camera.viewProjection*transform;
            for(uint i=0u;i<8u && reason==0u;++i) {
                vec3 p=mix(r.lower.xyz,r.upper.xyz,bvec3((i&1u)!=0u,(i&2u)!=0u,(i&4u)!=0u));
                vec4 clip=projection*vec4(p,1);
                if(!finite4(clip))reason=3u;
                else if(clip.w<=1e-5||clip.z<=0||clip.z>=clip.w)reason=4u;
                else {nearestW=min(nearestW,clip.w);largestNdc=max(largestNdc,abs(clip.xy/clip.w));}
            }
            wSlope=length(vec3(projection[0].w,projection[1].w,projection[2].w));
            slope=vec2(length(vec3(projection[0].x,projection[1].x,projection[2].x)),
                       length(vec3(projection[0].y,projection[1].y,projection[2].y)));
        }
        if(reason==0u) {
            reason=5u;
            for(uint k=levels;k>0u;--k) {
                float error=uintBitsToFloat(lods[lod.x+k-1u].z);
                float denominator=nearestW-error*wSlope;
                if(isnan(error)||isinf(error)||error<0||denominator<=1e-5)continue;
                vec2 pixels=.5*vec2(camera.work.xy)*error*(slope+largestNdc*wSlope)/denominator;
                if(any(isnan(pixels))||any(isinf(pixels)))continue;
                if(max(pixels.x,pixels.y)<=(previous==k?1.5*lodPixels:lodPixels)){selected=k;reason=6u;break;}
            }
        }
    }
#ifndef OVR_CAMERA_SEED_HISTORY
    if(previous!=selected) lods[at].w=(lod.w&~7u)|selected;
#endif
    if(selected!=0u) {
        uvec4 level=lods[lod.x+selected-1u];
        r.draw.xy=level.xy;r.draw.w=0xffffffffu;
    }
    return reason<<12u;
}
uint applyLod(inout Record r, uint at, bool visible) {
    uvec4 lod=lods[at];
    if((lod.y&0x80000000u)!=0u)return applyLodChain(r,at,visible,lod);
    uint reason=visible?lodSelection(r,lod):0u;
    bool selected=reason==6u;
#ifndef OVR_CAMERA_SEED_HISTORY
    // Records live in host-visible memory: store only a changed selection
    // bit, not one PCIe write per record per frame.
    if(((lod.w&1u)!=0u)!=selected) lods[at].w=(lod.w&~1u)|uint(selected);
#endif
    if(selected) {r.draw.xy=lod.xy;r.draw.w=lod.w>>1u;}
    return reason<<12u;
}
