// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "../../../shaders/shadow_tile_layout.h"
#include "../../../../include/ovr/detail/shadow_metadata.h"
layout(set=1,binding=1,std140) uniform ShadowReuseParameters {
    uvec4 dataLayout;
    uvec4 control;
    uvec4 atlas;
    uvec4 reserved;
} shadowReuse;
// These are dependencies of the actual estimator, not geometric shadow-volume
// bounds. Retaining a value is exact only while every old query stays unchanged.
// Named scalar pairs avoid dynamically indexed private arrays, which spilled
// the original six uvec4 bounds on the first measured Vulkan implementation.
// Pair.x packs minimum XY, pair.y maximum XY, in inclusive atlas blocks.
uvec2 shadowTileBounds0,shadowTileBounds1,shadowTileBounds2;
uvec2 shadowTileBounds3,shadowTileBounds4,shadowTileBounds5;
shared uvec4 shadowTileGroupBounds[6];
shared uint shadowTileGroupInvalid;
bool shadowTileInvalid=false;
bool shadowTileActive=false;
uint shadowTileID=0u,shadowTileSlot=0u,shadowTileCount=0u,shadowTileFirstView=0u;
uint shadowTilePack(uvec2 coordinate) {
    return coordinate.x|(coordinate.y<<OVR_SHADOW_TILE_COORD_BITS);
}
uvec2 shadowTileUnpack(uint packed) {
    return uvec2(packed&OVR_SHADOW_TILE_COORD_MASK,packed>>OVR_SHADOW_TILE_COORD_BITS);
}
uvec2 shadowTileUnion(uvec2 packed,uvec2 lo,uvec2 hi) {
    return uvec2(shadowTilePack(min(shadowTileUnpack(packed.x),lo)),
                 shadowTilePack(max(shadowTileUnpack(packed.y),hi)));
}
void shadowTileBegin() {
    uvec2 empty=uvec2(shadowTilePack(uvec2(OVR_SHADOW_TILE_EMPTY_MIN)),0u);
    shadowTileBounds0=empty;shadowTileBounds1=empty;shadowTileBounds2=empty;
    shadowTileBounds3=empty;shadowTileBounds4=empty;shadowTileBounds5=empty;
    for(uint face=0u;face<OVR_SHADOW_TILE_FACES;++face) {
        if(gl_LocalInvocationIndex==face)
            shadowTileGroupBounds[face]=uvec4(OVR_SHADOW_TILE_EMPTY_MIN,OVR_SHADOW_TILE_EMPTY_MIN,0u,0u);
    }
    if(gl_LocalInvocationIndex==0u)shadowTileGroupInvalid=0u;
    shadowTileInvalid=false;
    LightRecord light=lights[firstLight];
    if(light.directionOuter.w>=1 && uint(light.directionOuter.w)-1u<shadowReuse.dataLayout.w) {
        shadowTileSlot=uint(light.directionOuter.w)-1u;
        uint columns=(shadowReuse.dataLayout.y+7u)/8u;
        shadowTileCount=columns*((shadowReuse.dataLayout.z+7u)/8u);
        uint queue=shadowReuse.reserved.z+shadowTileSlot*(OVR_SHADOW_TILE_QUEUE_HEADER_WORDS+shadowTileCount);
        uint group=gl_WorkGroupID.y*OVR_SHADOW_TILE_DISPATCH_X+gl_WorkGroupID.x;
        if(group<visibility[queue+3u]) {
            shadowTileID=visibility[queue+OVR_SHADOW_TILE_QUEUE_HEADER_WORDS+group];
            shadowTileActive=shadowTileID<shadowTileCount;
        }
        shadowTileFirstView=uint(light.axisU.w)-1u;
        shadowTileInvalid=endLight!=firstLight+1u || light.axisU.w<=0 ||
            (uint(light.axisV.w)&OVR_SHADOW_VIEW_MASK)!=OVR_SHADOW_TILE_FACES;
    }
    barrier();
}
uvec2 shadowTilePixel() {
    uint columns=(shadowReuse.dataLayout.y+7u)/8u;
    return uvec2(shadowTileID%columns,shadowTileID/columns)*OVR_SHADOW_TILE_SIDE+
        gl_LocalInvocationID.xy;
}
void shadowTileReject() { shadowTileInvalid=true; }
void shadowTileInclude(uint view,ivec2 lo,ivec2 hi) {
    if(view<shadowTileFirstView || view-shadowTileFirstView>=OVR_SHADOW_TILE_FACES ||
       any(lessThan(lo,ivec2(0))) || any(greaterThanEqual(hi,ivec2(OVR_SHADOW_REUSE_ATLAS_SIDE)))) {
        shadowTileInvalid=true;
        return;
    }
    uint face=view-shadowTileFirstView;
    // Coarsen only after the exact tap/guard and atlas-edge clamp. Componentwise
    // union commutes with division by eight, preserving the prior SAT rectangle.
    uvec2 blockLo=uvec2(lo)/OVR_SHADOW_REUSE_BLOCK_SIDE;
    uvec2 blockHi=uvec2(hi)/OVR_SHADOW_REUSE_BLOCK_SIDE;
    switch(face) {
        case 0u:shadowTileBounds0=shadowTileUnion(shadowTileBounds0,blockLo,blockHi);break;
        case 1u:shadowTileBounds1=shadowTileUnion(shadowTileBounds1,blockLo,blockHi);break;
        case 2u:shadowTileBounds2=shadowTileUnion(shadowTileBounds2,blockLo,blockHi);break;
        case 3u:shadowTileBounds3=shadowTileUnion(shadowTileBounds3,blockLo,blockHi);break;
        case 4u:shadowTileBounds4=shadowTileUnion(shadowTileBounds4,blockLo,blockHi);break;
        case 5u:shadowTileBounds5=shadowTileUnion(shadowTileBounds5,blockLo,blockHi);break;
    }
}
void shadowTileRaw(uint view,ivec2 pixel) { shadowTileInclude(view,pixel,pixel); }
void shadowTileCompare(uint view,vec2 atlasUv) {
    if(any(isnan(atlasUv)) || any(isinf(atlasUv))) {
        shadowTileInvalid=true;
        return;
    }
    // Include nominal bilinear support plus a texel on both sides to cover
    // hardware coordinate quantization. Include clamped/cube-seam neighbors.
    ivec2 nominal=ivec2(floor(atlasUv*float(OVR_SHADOW_REUSE_ATLAS_SIDE)-.5));
    ivec2 lo=clamp(nominal-1,ivec2(0),ivec2(OVR_SHADOW_REUSE_ATLAS_SIDE-1u));
    ivec2 hi=clamp(nominal+2,ivec2(0),ivec2(OVR_SHADOW_REUSE_ATLAS_SIDE-1u));
    shadowTileInclude(view,lo,hi);
}
void shadowTileReduceFace(uint face,uvec2 packed) {
    uvec2 lo=shadowTileUnpack(packed.x),hi=shadowTileUnpack(packed.y);
    if(all(lessThanEqual(lo,hi))) {
        atomicMin(shadowTileGroupBounds[face].x,lo.x);
        atomicMin(shadowTileGroupBounds[face].y,lo.y);
        atomicMax(shadowTileGroupBounds[face].z,hi.x);
        atomicMax(shadowTileGroupBounds[face].w,hi.y);
    }
}
void shadowTileEnd() {
    // Every lane reaches this even when its receiver/work bounds returned
    // early. Each lane unions into shared memory once per face, not per tap.
    if(shadowTileInvalid)atomicOr(shadowTileGroupInvalid,1u);
    shadowTileReduceFace(0u,shadowTileBounds0);
    shadowTileReduceFace(1u,shadowTileBounds1);
    shadowTileReduceFace(2u,shadowTileBounds2);
    shadowTileReduceFace(3u,shadowTileBounds3);
    shadowTileReduceFace(4u,shadowTileBounds4);
    shadowTileReduceFace(5u,shadowTileBounds5);
    barrier();
    if(gl_LocalInvocationIndex==0u && shadowTileActive) {
        uint record=shadowReuse.reserved.y+
            (shadowTileSlot*shadowTileCount+shadowTileID)*OVR_SHADOW_TILE_RECORD_WORDS;
        for(uint face=0u;face<OVR_SHADOW_TILE_FACES;++face) {
            uint at=record+1u+face*2u;
            uvec4 bounds=shadowTileGroupBounds[face];
            visibility[at]=shadowTilePack(bounds.xy);
            visibility[at+1u]=shadowTilePack(bounds.zw);
        }
        visibility[record]=shadowTileGroupInvalid==0u?1u:0u;
    }
}
