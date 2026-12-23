#version 460
// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#extension GL_EXT_nonuniform_qualifier : require
#extension GL_GOOGLE_include_directive : require
// Complete Unlit/Diffuse/FlatDiffuse shading. Keep the material, coverage and
// lighting implementations shared with Lit, without its unused BRDF/visibility
// code. Diffuse applies the instance normal map with Lit's tangent frame.
layout(constant_id=73) const bool evaluateCommonMaterials=false;
#define OVR_COMMON_MATERIAL_ENABLED evaluateCommonMaterials
#ifdef OVR_SURFACE_RESOLVE
#define OVR_SURFACE_CURRENT_ATTRIBUTES
#include "surface_reconstruct.glsl"
#else
#include "mesh_inputs.glsl"
#endif
layout(location=0) out vec4 color;
#ifdef OVR_HDR_SCENE_COLOR
layout(location=1) out vec4 linearSceneColor;
void captureLinearColor(vec3 radiance,float alpha) {
    linearSceneColor=vec4(clamp(radiance,vec3(0),vec3(65504)),alpha);
}
#endif
#define OVR_PIXEL_COORD gl_FragCoord
#define OVR_DEFER_OPACITY_DISCARD
#include "opacity.glsl"
#include "lighting.glsl"
const float PI=3.141592653589793;
vec3 safeNormalize(vec3 value,vec3 fallback) {
    float magnitude=dot(value,value);
    return magnitude>1e-20 ? value*inversesqrt(magnitude) : fallback;
}
#include "../../../shaders/cluster.h"
#define OVR_AREA_DIFFUSE_ONLY
#include "../../../shaders/area_light.h"
// The pipeline key already tracks rectangle-light presence. Avoid retaining
// its integration code and temporary storage in point/directional-only scenes.
#define OVR_DIFFUSE_AREA_SPECIALIZATION
#include "../../../shaders/diffuse_light.h"
layout(set=0,binding=8,std430) readonly buffer LightData { LightRecord lights[]; };
layout(set=0,binding=9,std430) readonly buffer Counts { uint counts[]; };
layout(set=0,binding=10,std430) readonly buffer Indices { uint indices[]; };
layout(set=0,binding=11,std140) uniform Parameters { ClusterParams clusters; };
#include "minimal_diffuse.glsl"
#include "shading_frame.glsl"

void main() {
#ifdef OVR_SURFACE_RESOLVE
    reconstructSurface();
#endif
    float alpha=materialAlpha(texcoord,opacityParams,opacityMap);
    vec3 albedo=vertexColor*materialBaseColor(texcoord,textureIndices.x);
    if(lighting.renderControl.x>1.5) {
#ifdef OVR_SURFACE_RESOLVE
        vec3 dx=surfaceCurrentDx,dy=surfaceCurrentDy;
#else
        vec3 dx=dFdxFine(derivativePosition),dy=dFdyFine(derivativePosition);
#endif
        vec3 geometric=safeNormalize(cross(dx,dy),vec3(0,0,1));
        vec3 N=lighting.renderControl.x>2.5
            ? geometric : safeNormalize(worldNormal,geometric);
        if(dot(N,lighting.eye.xyz-worldPosition)<0) N=-N;
        // Diffuse (not FlatDiffuse) bends the shading normal by the normal map,
        // as Lit does: its diffuse response is most of a rough floor's image.
        if(lighting.renderControl.x<=2.5 && textureIndices.w>=0) {
#ifdef OVR_SURFACE_RESOLVE
            vec2 ux=materialUvDx,uy=materialUvDy;
#else
            vec2 ux=dFdxFine(texcoord),uy=dFdyFine(texcoord);
#endif
            mat3 frame;
            if(shadingTangentFrame(N,dx,dy,ux,uy,uint(int(emission.w)),1.0,frame)) {
                vec3 mapN=ovrSampleGrad(textureIndices.w,texcoord,ux,uy,vec4(.5,.5,1,0)).xyz*2-1;
                mapN.xy*=surface.w;
                N=shadingNormalize(frame*mapN,N);
            }
        }
        if(!materialCovered) discard;
        color=vec4(minimalDiffuse(N,max(albedo,vec3(0))),alpha);
#ifdef OVR_HDR_SCENE_COLOR
        linearSceneColor.a=alpha;
#endif
    } else {
        if(!materialCovered) discard;
#ifdef OVR_HDR_SCENE_COLOR
        captureLinearColor(albedo,alpha);
#endif
        albedo=lighting.display.z>0 ? pow(max(albedo,vec3(0)),vec3(lighting.display.z))
                                  : srgb(max(albedo,vec3(0)));
        color=vec4(albedo,alpha);
    }
}
