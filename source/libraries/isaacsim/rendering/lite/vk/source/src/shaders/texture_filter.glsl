// SPDX-FileCopyrightText: Copyright (c) 2013-2026 NVIDIA CORPORATION. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause

/******************************************************************************
 * Copyright (c) 2013-2026, NVIDIA CORPORATION. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *  * Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 *  * Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *  * Neither the name of NVIDIA CORPORATION nor the names of its
 *    contributors may be used to endorse or promote products derived
 *    from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS ''AS IS'' AND ANY
 * EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR
 * CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
 * EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
 * PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
 * PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY
 * OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 *****************************************************************************/
// Shared level-zero MDL texture math, ported from SDK mdlrt_texture.cpp.
// Storage/resource access remains with the consumer. No descriptors or state.
#ifndef OVR_TEXTURE_FILTER_SOURCE
#define OVR_TEXTURE_FILTER_SOURCE
int ovrTextureRemap(float position,int size,int mode) {
    int cell=int(position);
    if(position>=0.0 && floor(position)<size)return cell;
    if(mode==0 || mode==3)return clamp(cell,0,size-1);
    int negative=position<0.0 ? 1 : 0;
    int quotient=cell/size;
    cell-=quotient*size;
    int alternate=(mode==2 ? 1 : 0)&((quotient^negative)&1);
    if(alternate!=0)cell=-cell;
    if(negative!=alternate)cell+=size-1;
    return cell;
}
bool ovrTextureClipped(vec2 uv,ivec2 wrap) {
    return (wrap.x==3 && (uv.x<0 || uv.x>1)) ||
           (wrap.y==3 && (uv.y<0 || uv.y>1));
}
struct OvrTextureFootprint {ivec2 lo,hi;vec2 weight;};
OvrTextureFootprint ovrTextureFootprint(vec2 uv,uvec2 full,ivec2 wrap,vec4 cropRange) {
    vec2 span=clamp(vec2(cropRange.y-cropRange.x,cropRange.w-cropRange.z),vec2(0),vec2(1));
    ivec2 size=max(ivec2(vec2(full)*span),ivec2(1));
    ivec2 crop=ivec2(vec2(full-uvec2(1))*clamp(cropRange.xz,vec2(0),vec2(1)));
    precise vec2 position=uv*vec2(size)-0.5;
    ivec2 lo=ivec2(ovrTextureRemap(position.x,size.x,wrap.x),
                   ovrTextureRemap(position.y,size.y,wrap.y))+crop;
    ivec2 hi=ivec2(ovrTextureRemap(position.x+1,size.x,wrap.x),
                   ovrTextureRemap(position.y+1,size.y,wrap.y))+crop;
    vec2 weight=fract(position);
    weight=weight*weight*weight*(weight*(weight*6.0-15.0)+10.0);
    return OvrTextureFootprint(lo,hi,weight);
}
vec4 ovrTextureDecode(vec4 value,float gamma) {
    if(gamma!=1.0)value.rgb=pow(max(value.rgb,vec3(0)),vec3(gamma));
    return value;
}
vec4 ovrTextureFilter(vec4 a,vec4 b,vec4 c,vec4 d,vec2 weight) {
    return a*((1-weight.x)*(1-weight.y))+b*(weight.x*(1-weight.y))+
           c*((1-weight.x)*weight.y)+d*(weight.x*weight.y);
}
#endif
