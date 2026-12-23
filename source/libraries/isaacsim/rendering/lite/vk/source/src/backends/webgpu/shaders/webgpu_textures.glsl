// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// WebGPU replacement for the Vulkan bindless `textures[]` table. Core WebGPU
// has no runtime-sized texture arrays and allows 16 sampled textures per
// stage, so resident textures share ten texture_2d_array buckets
// keyed by format and extent. The table maps a public texture index to its
// bucket, layer and true dimensions. tools/webgpu_shader.py rewrites
// textures[nonuniformEXT(i)] calls into the ovr_* helpers below. The bucket
// count must match kTextureBuckets in renderer.cpp.
#ifndef OVR_WEBGPU_TEXTURES_GLSL
#define OVR_WEBGPU_TEXTURES_GLSL
#define OVR_MATERIAL_TEXTURES_DECLARED
#define OVR_WEBGPU_TEXTURE_BUCKETS 10
struct OvrTextureEntry { uint bucket, layer, width, height, levels, pad0, pad1, pad2; };
layout(set=1,binding=0) uniform sampler ovrMaterialSampler;
layout(set=1,binding=1,std430) readonly buffer OvrTextureTable { OvrTextureEntry ovrTextureEntries[]; };
layout(set=1,binding=2) uniform texture2DArray ovrBucket0;
layout(set=1,binding=3) uniform texture2DArray ovrBucket1;
layout(set=1,binding=4) uniform texture2DArray ovrBucket2;
layout(set=1,binding=5) uniform texture2DArray ovrBucket3;
layout(set=1,binding=6) uniform texture2DArray ovrBucket4;
layout(set=1,binding=7) uniform texture2DArray ovrBucket5;
layout(set=1,binding=8) uniform texture2DArray ovrBucket6;
layout(set=1,binding=9) uniform texture2DArray ovrBucket7;
layout(set=1,binding=10) uniform texture2DArray ovrBucket8;
layout(set=1,binding=11) uniform texture2DArray ovrBucket9;
#define OVR_BUCKET_DISPATCH(entry, CALL) \
    switch(entry.bucket) { \
    case 0u: CALL(ovrBucket0); case 1u: CALL(ovrBucket1); \
    case 2u: CALL(ovrBucket2); case 3u: CALL(ovrBucket3); \
    case 4u: CALL(ovrBucket4); case 5u: CALL(ovrBucket5); \
    case 6u: CALL(ovrBucket6); case 7u: CALL(ovrBucket7); \
    case 8u: CALL(ovrBucket8); default: CALL(ovrBucket9); }
vec4 ovr_textureGrad(int index,vec2 uv,vec2 dx,vec2 dy) {
    OvrTextureEntry entry=ovrTextureEntries[index];
    vec3 at=vec3(uv,float(entry.layer));
#define OVR_SAMPLE_GRAD(b) return textureGrad(sampler2DArray(b,ovrMaterialSampler),at,dx,dy)
    OVR_BUCKET_DISPATCH(entry,OVR_SAMPLE_GRAD)
#undef OVR_SAMPLE_GRAD
}
vec4 ovr_textureLod(int index,vec2 uv,float lod) {
    OvrTextureEntry entry=ovrTextureEntries[index];
    vec3 at=vec3(uv,float(entry.layer));
#define OVR_SAMPLE_LOD(b) return textureLod(sampler2DArray(b,ovrMaterialSampler),at,lod)
    OVR_BUCKET_DISPATCH(entry,OVR_SAMPLE_LOD)
#undef OVR_SAMPLE_LOD
}
vec4 ovr_texelFetch(int index,ivec2 pixel,int lod) {
    OvrTextureEntry entry=ovrTextureEntries[index];
    ivec3 at=ivec3(pixel,int(entry.layer));
#define OVR_FETCH(b) return texelFetch(sampler2DArray(b,ovrMaterialSampler),at,lod)
    OVR_BUCKET_DISPATCH(entry,OVR_FETCH)
#undef OVR_FETCH
}
// Dimensions come from the table: a bucket layer has its texture's extent.
ivec2 ovr_textureSize(int index,int lod) {
    OvrTextureEntry entry=ovrTextureEntries[index];
    return max(ivec2(int(entry.width),int(entry.height))>>lod,ivec2(1));
}
int ovr_textureQueryLevels(int index) { return int(ovrTextureEntries[index].levels); }
#include "../../vulkan/shaders/sparse_udim.glsl"
#define OVR_MATERIAL_SAMPLE(index,uv) ovrSampleGrad(index,uv,dFdxFine(uv),dFdyFine(uv),vec4(0))
#endif
