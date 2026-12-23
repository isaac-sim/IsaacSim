// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// Shared fixed material records for camera, coverage and source queries.
// The caller declares textures[] and supplies the original scene instance ID.
#ifndef OVR_COMMON_MATERIAL_BINDINGS
#define OVR_COMMON_MATERIAL_BINDINGS
#extension GL_EXT_control_flow_attributes : require
#include "material_arena_bindings.glsl"
vec4 ovrCommonImageTexel(uint image,ivec2 p) {
    return texelFetch(textures[nonuniformEXT(image)],p,0);
}
#include "../../../shaders/texture_filter.glsl"
#define OVR_COMMON_NATIVE_SAMPLE ovrMaterialImageSample
#include "material_image_sample.glsl"
#include "../../../shaders/material_records.glsl"
OvrCommonCoordinates ovrCommonMaterialUv(OvrCommonCoordinates uv,OvrCommonMaterial material) {
    return ovrCommonCoordinates(ovrCommonMaterialUv(uv.value,material),
                                 uv.dx*material.uvScale,uv.dy*material.uvScale);
}
vec3 ovrCommonBaseColor(OvrCommonCoordinates uv,OvrCommonMaterial material) {
    uint base=material.argumentBase;
    uint offset=ovrCommonWord(base+OVR_MATERIAL_COLOR_OFFSET);
    return offset==0u ? ovrCommonFloats(base).rgb :
        ovrCommonColorRecord(ovrCommonMaterialUv(uv,material),base+offset/4u,
                             ovrCommonWord(base+OVR_MATERIAL_RESOURCE_BASE));
}
#ifdef OVR_COMMON_FORWARD_BLEND
// Forward blending benefits from sharing the color-expression decoder between
// base color and emission. Keep opaque resolve separate: combining these roots
// increases its live register set and was slower in the Warehouse GPU screen.
vec3 ovrCommonSurfaceColors(OvrCommonCoordinates uv,OvrCommonMaterial material,bool surface,
                            out vec3 emission) {
    uv=ovrCommonMaterialUv(uv,material);
    uint base=material.argumentBase;
    uint count=surface && material.kind==OVR_MATERIAL_INSTANCE_RASTER ? 2u : 1u;
    vec3 baseColor=vec3(0);
    emission=vec3(0);
    [[dont_unroll]] for(uint i=0u;i<count;++i) {
        uint entry=i==0u ? base : ovrCommonProperty(base,OVR_MATERIAL_EMISSION);
        uint offset=ovrCommonWord(entry+(i==0u ? OVR_MATERIAL_COLOR_OFFSET
                                              : OVR_MATERIAL_PROPERTY_OFFSET));
        vec3 color=offset==0u ? ovrCommonFloats(entry).rgb :
            ovrCommonColorRecord(uv,base+offset/4u,
                                 ovrCommonWord(base+OVR_MATERIAL_RESOURCE_BASE));
        if(i==0u)baseColor=color;else emission=color;
    }
    return baseColor;
}
#endif
float ovrCommonOpacity(OvrCommonCoordinates uv,OvrCommonMaterial material) {
    uint base=material.argumentBase;
    uint offset=ovrCommonWord(base+OVR_MATERIAL_OPACITY_OFFSET);
    return offset==0u ? uintBitsToFloat(ovrCommonWord(base+3u)) :
        ovrCommonScalarRecord(ovrCommonMaterialUv(uv,material),base+offset/4u,
                              ovrCommonWord(base+OVR_MATERIAL_RESOURCE_BASE));
}
// Values retain MDL conventions here. The shading boundary converts GGX alpha
// to perceptual roughness and diffuse exitance to radiance exactly once.
struct OvrRasterSurface {
    vec3 normal; float roughness; float metallic; vec3 emission;
    float specular; float coat; float coatRoughness;
    float normalVariance;
};
#ifdef OVR_COMMON_FORWARD_BLEND
OvrRasterSurface ovrCommonSurface(OvrCommonCoordinates uv,OvrCommonMaterial material,vec3 emission) {
#else
OvrRasterSurface ovrCommonSurface(OvrCommonCoordinates uv,OvrCommonMaterial material) {
#endif
    uv=ovrCommonMaterialUv(uv,material);
    uint base=material.argumentBase;
    // Keep one scalar evaluator in the driver input. Duplicating its UV,
    // filtering and expression branches for every property inflates both
    // compilation and register allocation in combined lighting shaders.
    float scalar[5];
    [[dont_unroll]] for(uint i=0u;i<5u;++i) {
        uint property=i<2u ? i+1u : i+2u; // Skip vector normal/emission.
        scalar[i]=ovrCommonScalarProperty(uv,base,property);
    }
    vec4 normal=ovrCommonNormalMomentsProperty(uv,base);
    return OvrRasterSurface(normal.xyz,scalar[0],scalar[1],
#ifdef OVR_COMMON_FORWARD_BLEND
        emission,
#else
        ovrCommonEmissionProperty(uv,base),
#endif
        scalar[2],scalar[3],scalar[4],normal.w);
}

vec3 ovrCommonBaseColor(vec2 uv,OvrCommonMaterial material) {
    return ovrCommonBaseColor(ovrCommonCoordinates(uv),material);
}
float ovrCommonOpacity(vec2 uv,OvrCommonMaterial material) {
    return ovrCommonOpacity(ovrCommonCoordinates(uv),material);
}
#endif
