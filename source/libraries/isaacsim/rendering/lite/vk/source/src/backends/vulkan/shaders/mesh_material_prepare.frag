#version 460
// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#extension GL_EXT_nonuniform_qualifier : require
#extension GL_GOOGLE_include_directive : require
// Class-specialized raster MDL evaluation for surfaces that passed the camera
// depth/coverage pass. Numeric values and original images come from the shared
// material record; the class only fixes expression topology.
layout(early_fragment_tests) in;
layout(location=0) in vec3 vertexColor;
layout(location=1) in vec3 worldPosition;
layout(location=2) in vec3 worldNormal;
layout(location=3) flat in vec4 surface;
layout(location=5) in vec2 texcoord;
layout(location=8) flat in float materialOcclusion;
layout(location=9) flat in int occlusionTexture;
layout(location=11) flat in vec3 opacityParams;
layout(location=12) flat in ivec2 opacityMap;
layout(location=12,component=3) flat in int rasterReflection;
layout(location=15) in vec3 derivativePosition;
#define OVR_DEFER_OPACITY_DISCARD
#include "opacity.glsl"
#include "lighting.glsl"
#include "surface_material.glsl"
#include "../../../shaders/pbr.h"
#include "shading_frame.glsl"

vec3 ovrRasterNormal(vec2 uv,uint base);
float ovrRasterRoughness(vec2 uv,uint base);
float ovrRasterMetallic(vec2 uv,uint base);
vec3 ovrRasterEmission(vec2 uv,uint base);
float ovrRasterSpecular(vec2 uv,uint base);
float ovrRasterCoat(vec2 uv,uint base);
float ovrRasterCoatRoughness(vec2 uv,uint base);

vec3 preparedNormal(vec3 tangentNormal,vec2 uv) {
    vec3 dx=dFdxFine(derivativePosition),dy=dFdyFine(derivativePosition);
    vec2 ux=dFdxFine(uv),uy=dFdyFine(uv);
    float side=(gl_FrontFacing!=(rasterReflection!=0))?1:-1;
    vec3 frontNormal=shadingFrontNormal(worldNormal,cross(dx,dy),
        lighting.eye.xyz-worldPosition,side);
    return shadingMappedNormal(tangentNormal,frontNormal,dx,dy,ux,uy,side);
}
void main() {
    float alpha=materialAlpha(texcoord,opacityParams,opacityMap);
    if(!materialCovered) discard;
    uint base=ovrMaterialArgumentBase();
    vec2 uv=ovrMaterialUv(texcoord);
    vec3 color=max(vertexColor*ovrDiffuseColor(uv,base),vec3(0));
    uint pixel=uint(gl_FragCoord.y)*preparedExtentGeometry.x+uint(gl_FragCoord.x);
    if(surface.z<.5) {
        preparedMaterials[pixel]=SurfaceMaterial(vec4(color,alpha),vec4(0,0,0,-1),
                                                vec4(0),vec4(0,0,0,1));
        return;
    }
    vec3 N=preparedNormal(ovrRasterNormal(uv,base),uv);
    float roughness=clamp(sqrt(clamp(ovrRasterRoughness(uv,base),0,1)),.04,1);
    float metallic=clamp(ovrRasterMetallic(uv,base),0,1);
    vec3 materialPbr=clamp(vec3(ovrRasterSpecular(uv,base),
                                ovrRasterCoat(uv,base),
                                sqrt(clamp(ovrRasterCoatRoughness(uv,base),0,1))),
                           vec3(0,0,.04),vec3(12.5,1,1));
    float ao=materialOcclusion;
    if(occlusionTexture>=0)
        ao*=OVR_MATERIAL_SAMPLE(occlusionTexture,texcoord).r;
    vec3 emitted=max(ovrRasterEmission(uv,base),vec3(0))*(1.0/3.141592653589793);
    preparedMaterials[pixel]=SurfaceMaterial(vec4(color,alpha),vec4(N,roughness),
                                             vec4(materialPbr,metallic),vec4(emitted,ao));
}
