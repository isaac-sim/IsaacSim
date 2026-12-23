// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#ifndef OVR_TINY_COMMON
#define OVR_TINY_COMMON
struct Request { uvec4 region,original; };
layout(binding=0,std430) readonly buffer Arena { uint arena[]; };
layout(binding=1,std430) readonly buffer Source { float source[]; };
layout(binding=2,std430) readonly buffer Instances { float instances[]; };
layout(binding=3,std430) readonly buffer Requests { Request requests[]; };
layout(binding=4,std430) buffer Control { uint control[]; };
layout(binding=5,std430) readonly buffer Specifications { uvec4 specs[]; };
layout(binding=6,std430) buffer Metadata { uint metadata[]; };
#ifdef OVR_TINY_READONLY_OUTPUT
layout(binding=7,std430) readonly buffer Output { uint outputWords[]; };
#else
layout(binding=7,std430) buffer Output { uint outputWords[]; };
#endif
layout(push_constant) uniform Parameters {
    mat4 viewProjection;
    uvec4 limits; // request capacity, mask words, bins, mask first
    uvec4 sourceLayout; // vertices, stride words, classified, GPU actual count
    uvec4 storage; // job capacity, depth first, metadata bin-stat first, counter first
    uvec4 viewport; // width, height, max dispatch X, subpixel precision bits
} p;
const uint SELECTED=0u,TRIANGLES=1u,COMPUTE=2u,COMPUTE_TRIANGLES=3u,HARDWARE=4u;
const uint AMBIGUOUS=5u,INVALID=6u,OVERFLOW=7u,WRITES=8u,REF_PIXELS=9u,HYB_PIXELS=10u;
const uint MASK_MISMATCH=11u,DEPTH_MISMATCH=12u,BIT_MISMATCH=13u,MAX_ABS=14u,MAX_ULP=15u,INVALID_BINS=16u;
const uint HEADER=128u;
bool validRange(uint first,uint count,uint length) { return first<=length && count<=length-first; }
bool finite4(vec4 x) { return !any(isnan(x)) && !any(isinf(x)); }
#ifndef OVR_TINY_READONLY_OUTPUT
void countAdd(uint c,uint n) {
    uint at=p.storage.w+c*2u,old=atomicAdd(outputWords[at],n);
    if(old>0xffffffffu-n)atomicAdd(outputWords[at+1u],1u);
}
#endif
uint actualRequests() { return p.sourceLayout.w!=0u?min(control[14],p.limits.x):p.limits.x; }
uint binFor(uint request,uvec4 mask) {
    uint bin=requests[request].region.x;
    if(!validRange(bin,mask.w,p.limits.z) || (mask.w!=1u && mask.w!=3u))return p.limits.z;
    if(p.sourceLayout.z!=0u && mask.w==3u) {
        uint flags=control[16u+p.limits.x+request];
        bin+=(flags&8u)!=0u?2u:((flags&4u)!=0u?1u:0u);
    }
    return bin;
}
mat4 instanceMatrix(uint instance) {
    mat4 m;for(uint c=0u;c<4u;++c)for(uint r=0u;r<4u;++r)m[c][r]=instances[instance*16u+c*4u+r];
    return m;
}
bool positionAt(uint cluster,uint local,out vec3 position) {
    if(cluster>=uint(arena.length())/12u)return false;
    uint first=arena[cluster*12u+4u],vertices=arena[cluster*12u+5u];
    if(local>=vertices || !validRange(first,vertices,uint(arena.length())))return false;
    uint ref=arena[first+local];
    if((ref&0x80000000u)!=0u) {
        uint d=ref&0x7fffffffu;if(d>=uint(arena.length())/4u)return false;
        position=uintBitsToFloat(uvec3(arena[d*4u],arena[d*4u+1u],arena[d*4u+2u]));
    } else {
        if(ref>=p.sourceLayout.x)return false;
        uint at=ref*p.sourceLayout.y;position=vec3(source[at],source[at+1u],source[at+2u]);
    }
    return true;
}
uvec3 corners(uint word,uint triangle) {
    uvec3 at=uvec3(triangle*3u)+uvec3(0,1,2),v;
    for(uint i=0u;i<3u;++i)v[i]=(arena[word+at[i]/4u]>>((at[i]%4u)*8u))&255u;
    return v;
}
#endif
