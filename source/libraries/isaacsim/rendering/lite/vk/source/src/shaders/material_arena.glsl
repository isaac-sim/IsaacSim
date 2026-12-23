// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
// Packed view of MaterialStorage. Include the fixed material evaluator first.
// The consumer supplies one word accessor and ovrCommonImageTexel; there are
// no descriptor or shader-stage declarations here. Instance IDs always address
// the original submitted array, including when work has been compacted.
#ifndef OVR_COMMON_MATERIAL_ARENA_SOURCE
#define OVR_COMMON_MATERIAL_ARENA_SOURCE
uint ovrMaterialArenaWord(uint at);
uint ovrCommonWord(uint at) {
    return ovrMaterialArenaWord(ovrMaterialArenaWord(OVR_MATERIAL_ARENA_ARGUMENTS)+at);
}
uint ovrCommonResourceWord(uint at) {
    return ovrMaterialArenaWord(ovrMaterialArenaWord(OVR_MATERIAL_ARENA_RESOURCES)+at);
}
struct OvrCommonMaterial {
    uint argumentBase,kind;
    vec2 uvScale,uvOffset;
};
OvrCommonMaterial ovrCommonMaterialAt(uint originalInstance) {
    OvrCommonMaterial fallback=OvrCommonMaterial(0u,OVR_MATERIAL_INSTANCE_FALLBACK,vec2(1),vec2(0));
#ifdef OVR_COMMON_MATERIAL_ENABLED
    if(!OVR_COMMON_MATERIAL_ENABLED)return fallback;
#endif
    if(ovrMaterialArenaWord(OVR_MATERIAL_ARENA_SCHEMA)!=OVR_MATERIAL_ARENA_VERSION ||
       (ovrMaterialArenaWord(OVR_MATERIAL_ARENA_FLAGS)&OVR_MATERIAL_ARENA_COMMON)==0u ||
       originalInstance>=ovrMaterialArenaWord(OVR_MATERIAL_ARENA_INSTANCE_COUNT))return fallback;
    uint at=ovrMaterialArenaWord(OVR_MATERIAL_ARENA_INSTANCES)+originalInstance*OVR_MATERIAL_INSTANCE_WORDS;
    uint kind=ovrMaterialArenaWord(at+1u);
    if(kind==OVR_MATERIAL_INSTANCE_FALLBACK || kind>OVR_MATERIAL_INSTANCE_RASTER)return fallback;
    vec2 scale=uintBitsToFloat(uvec2(ovrMaterialArenaWord(at+2u),ovrMaterialArenaWord(at+3u)));
    vec2 offset=uintBitsToFloat(uvec2(ovrMaterialArenaWord(at+4u),ovrMaterialArenaWord(at+5u)));
    return OvrCommonMaterial(ovrMaterialArenaWord(at),kind,scale,offset);
}
vec2 ovrCommonMaterialUv(vec2 uv,OvrCommonMaterial material) {
    return uv*material.uvScale+material.uvOffset;
}
#endif
