// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#ifndef OVR_SURFACE_INSTANCE_GLSL
#define OVR_SURFACE_INSTANCE_GLSL
// Logical record, reconstructed from the packed GPU table. The buffer stores
// N matrices (4 words each), then N material records (9 words each). Use uvec4
// storage so integer IDs never pass through floating-point denormal handling.
struct SurfaceInstance {
    mat4 transform;
    vec4 tint,surface,emission;
    ivec4 textures;
    vec4 textureParams,factors;
    ivec4 extraTextures;
    vec4 sortCenter,pbr;
};
#define OVR_INSTANCE_TRANSFORM(words, i) mat4( \
    uintBitsToFloat(words[(i)*4u]), uintBitsToFloat(words[(i)*4u+1u]), \
    uintBitsToFloat(words[(i)*4u+2u]), uintBitsToFloat(words[(i)*4u+3u]))
#define OVR_INSTANCE_MATERIAL_BASE(words, i) (uint(words.length())/13u*4u+(i)*9u)
#define OVR_INSTANCE_LOAD(words, i) SurfaceInstance( \
    OVR_INSTANCE_TRANSFORM(words, i), \
    uintBitsToFloat(words[OVR_INSTANCE_MATERIAL_BASE(words,i)]), \
    uintBitsToFloat(words[OVR_INSTANCE_MATERIAL_BASE(words,i)+1u]), \
    uintBitsToFloat(words[OVR_INSTANCE_MATERIAL_BASE(words,i)+2u]), \
    ivec4(words[OVR_INSTANCE_MATERIAL_BASE(words,i)+3u]), \
    uintBitsToFloat(words[OVR_INSTANCE_MATERIAL_BASE(words,i)+4u]), \
    uintBitsToFloat(words[OVR_INSTANCE_MATERIAL_BASE(words,i)+5u]), \
    ivec4(words[OVR_INSTANCE_MATERIAL_BASE(words,i)+6u]), \
    uintBitsToFloat(words[OVR_INSTANCE_MATERIAL_BASE(words,i)+7u]), \
    uintBitsToFloat(words[OVR_INSTANCE_MATERIAL_BASE(words,i)+8u]))
#endif
