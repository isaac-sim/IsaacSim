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
 * PURPOSE ARE DISCLAIMED.  IN NO EVENT SHALL THE COPYRIGHT OWNER OR
 * CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
 * EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
 * PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
 * PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY
 * OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 *****************************************************************************/
// Static 2D MDL level-zero sampling, ported from SDK mdlrt_texture.cpp.
// No descriptors or shader-stage declarations. The consumer provides:
uvec2 ovrMdlTextureSize(int textureIndex);
float ovrMdlTextureGamma(int textureIndex);
vec4 ovrMdlTexel(int textureIndex, ivec2 position);
uint ovrMdlArgumentWord(uint wordIndex);

vec4 ovrMdlFetchPixel(int tex, ivec2 position, float gamma) {
    return ovrTextureDecode(ovrMdlTexel(tex,position),gamma);
}
vec4 tex_lookup_float4_2d(int tex,vec2 coord,int wu,int wv,vec2 cu,vec2 cv,float frame) {
    if(tex==0 || ovrTextureClipped(coord,ivec2(wu,wv)))return vec4(0);
    uvec2 full=ovrMdlTextureSize(tex);
    float gamma=ovrMdlTextureGamma(tex);
    OvrTextureFootprint p=ovrTextureFootprint(coord,full,ivec2(wu,wv),vec4(cu,cv));
    vec4 a=ovrMdlFetchPixel(tex,p.lo,gamma);
    vec4 b=ovrMdlFetchPixel(tex,ivec2(p.hi.x,p.lo.y),gamma);
    vec4 c=ovrMdlFetchPixel(tex,ivec2(p.lo.x,p.hi.y),gamma);
    vec4 d=ovrMdlFetchPixel(tex,p.hi,gamma);
    return ovrTextureFilter(a,b,c,d,p.weight);
}
vec3 tex_lookup_color_2d(int tex,vec2 coord,int wu,int wv,vec2 cu,vec2 cv,float frame) {
    return tex_lookup_float4_2d(tex,coord,wu,wv,cu,cv,frame).rgb;
}

vec3 tex_lookup_float3_2d(int tex,vec2 coord,int wu,int wv,vec2 cu,vec2 cv,float frame) {
    return tex_lookup_float4_2d(tex,coord,wu,wv,cu,cv,frame).rgb;
}

int mdl_read_argblock_as_int(int offset) { return int(ovrMdlArgumentWord(uint(offset)/4u)); }
float mdl_read_argblock_as_float(int offset) { return uintBitsToFloat(ovrMdlArgumentWord(uint(offset)/4u)); }
bool mdl_read_argblock_as_bool(int offset) {
    return ((ovrMdlArgumentWord(uint(offset)/4u) >> (8u*(uint(offset)%4u))) & 255u) != 0u;
}
