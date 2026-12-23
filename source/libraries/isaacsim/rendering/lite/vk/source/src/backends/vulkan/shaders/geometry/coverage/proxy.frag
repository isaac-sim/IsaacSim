// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#version 460
#extension GL_GOOGLE_include_directive : require
// The proxy pipeline reads depth without writing depth or stencil. Hidden
// fragments can be rejected before any atlas access, including alpha discard.
layout(early_fragment_tests) in;
layout(location=0) in vec2 uv;
layout(location=1) in vec3 worldPosition;
layout(location=2) flat in mat3 normalMatrix;
layout(location=5) flat in uvec2 slotLayer;
layout(location=6) flat in vec3 fallbackNormal;
layout(set=1,binding=6) uniform sampler2DArray coverage;
layout(set=1,binding=7) uniform sampler2DArray albedo;
layout(set=1,binding=8) uniform sampler2DArray normals;
layout(location=0) out vec4 color;
layout(location=1) out vec4 linearSceneColor;
#include "../../lighting.glsl"
#include "../../../../../shaders/cluster.h"
const float PI=3.141592653589793;
vec3 safeNormalize(vec3 value,vec3 fallback) {
    float squared=dot(value,value);return squared>1e-20?value*inversesqrt(squared):fallback;
}
#define OVR_AREA_DIFFUSE_ONLY
#include "../../../../../shaders/area_light.h"
#include "../../../../../shaders/diffuse_light.h"
layout(set=0,binding=8,std430) readonly buffer LightData {LightRecord lights[];};
layout(set=0,binding=9,std430) readonly buffer Counts {uint counts[];};
layout(set=0,binding=10,std430) readonly buffer Indices {uint indices[];};
layout(set=0,binding=11,std140) uniform Parameters {ClusterParams clusters;};
#define OVR_PIXEL_COORD gl_FragCoord
#define OVR_HDR_SCENE_COLOR
void captureLinearColor(vec3 linear,float alpha) {linearSceneColor=vec4(linear,alpha);}
#ifdef OVR_COVERAGE_LIGHT_FIELD
#include "light_field.glsl"
#include "../../../../../shaders/diffuse_angular.h"
layout(set=1,binding=9) uniform sampler3D lightField;
layout(set=1,binding=10,std430) readonly buffer LightFieldState {CoverageLightState field;};
vec3 coverageDiffuse(vec3 N,vec3 base) {
    // Clamp within each coefficient slab, never interpolate across slab edges.
    vec3 position=clamp((worldPosition-field.originScale.xyz)/field.extent.xyz,vec3(0),vec3(1));
    vec3 coordinate=position*vec3(coverageFieldSize-1u)+.5;
    vec3 value=vec3(0);
    for(uint i=0u;i<9u;++i) {
        vec3 uvw=(coordinate+vec3(i*coverageFieldSize.x,0,0))/vec3(coverageFieldSize*uvec3(9,1,1));
        value+=textureLod(lightField,uvw,0).rgb*diffuseAngularBasis(i,N);
    }
    value=max(value,vec3(0))*field.originScale.w;
    for(uint i=0u;i<field.status.y;++i)value+=fastDiffuseSceneLight(lights[field.exact[i]],worldPosition,N,vec3(1));
    return base*value;
}
#define OVR_SCENE_DIFFUSE coverageDiffuse
#endif
#include "../../minimal_diffuse.glsl"
void main() {
    vec2 dx=dFdxFine(uv),dy=dFdyFine(uv);
    vec4 mass=textureGrad(coverage,vec3(uv,slotLayer.x),dx,dy);
    float front=0.;for(uint k=0u;k<slotLayer.y;++k)front+=mass[k];
    float alpha=clamp(mass[slotLayer.y]/max(1.-front,1e-8),0.,1.);
    if(alpha<=0)discard;
    // Preserve the original gradients across divergent coverage. Empty quad
    // regions need neither material payload nor normal reads.
    vec4 weighted=textureGrad(albedo,vec3(uv,slotLayer.x*4u+slotLayer.y),dx,dy);
    if(weighted.a<=0)discard;
    vec3 normal=textureGrad(normals,vec3(uv,slotLayer.x*4u+slotLayer.y),dx,dy).xyz;
    vec3 base=weighted.rgb/weighted.a;
    vec3 N=safeNormalize(normalMatrix*normal,safeNormalize(fallbackNormal,vec3(0,0,1)));
    if(dot(N,lighting.eye.xyz-worldPosition)<0)N=-N;
    color=vec4(minimalDiffuse(N,base),alpha);linearSceneColor.a=alpha;
}
