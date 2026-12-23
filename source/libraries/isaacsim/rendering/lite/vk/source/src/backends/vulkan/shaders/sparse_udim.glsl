// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#ifndef OVR_SPARSE_UDIM_GLSL
#define OVR_SPARSE_UDIM_GLSL
#include "../../../../include/ovr/detail/udim.h"

// Resident UVs are (u, 1-v). Resolve after interpolation so triangles can
// cross any number of tile boundaries. Table entries are one-based offsets
// into consecutive independently filtered images. Zero means no tile.
int ovrUdimTile(int ref, inout vec2 uv) {
    vec2 st=vec2(uv.x,1.0-uv.y);
    if(!all(greaterThanEqual(st,vec2(0))) ||
       !all(lessThan(st,vec2(OVR_UDIM_COLUMNS,OVR_UDIM_ROWS))))return -1;
    int table=ref&OVR_UDIM_TABLE_MASK;
    ivec2 cell=ivec2(st);
    if(any(greaterThanEqual(cell,textureSize(textures[nonuniformEXT(table)],0))))return -1;
    float code=texelFetch(textures[nonuniformEXT(table)],cell,0).r;
    if(!(code>0.0 && code<=1.0))return -1;
    int tile=int(code*255.0+0.5);
    if(tile<1 || tile>1+((ref>>OVR_UDIM_COUNT_SHIFT)&63))return -1;
    uv=st-vec2(cell);
    uv.y=1.0-uv.y;
#ifdef OVR_WEBGPU_TEXTURES_GLSL
    // Bucket images share a repeat sampler. Keep bilinear taps inside the tile.
    int imageIndex=table+tile;
    vec2 halfTexel=.5/vec2(textureSize(textures[nonuniformEXT(imageIndex)],0));
    uv=clamp(uv,halfTexel,1.0-halfTexel);
#endif
    return table+tile;
}
vec4 ovrSampleGrad(int index,vec2 uv,vec2 dx,vec2 dy,vec4 missing) {
    if(index>=OVR_UDIM_TAG) {
        index=ovrUdimTile(index,uv);
        if(index<0)return missing;
    }
    // Use the original footprint, never derivatives of fract(uv).
    return textureGrad(textures[nonuniformEXT(index)],uv,dx,dy);
}
vec4 ovrSampleLod0(int index,vec2 uv) {
    if(index>=OVR_UDIM_TAG) {
        index=ovrUdimTile(index,uv);
        if(index<0)return vec4(0);
    }
    return textureLod(textures[nonuniformEXT(index)],uv,0.0);
}
#endif
