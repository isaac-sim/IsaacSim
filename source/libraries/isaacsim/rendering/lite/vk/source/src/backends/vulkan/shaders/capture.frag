#version 460
// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#extension GL_GOOGLE_include_directive : require
#extension GL_EXT_nonuniform_qualifier : require
#ifdef OVR_COVERAGE_SURFACE
#define OVR_DEFER_OPACITY_DISCARD 1
#endif
#include "opacity.glsl"
layout(location=1) in vec2 texcoord;
layout(location=2) flat in vec3 opacityParams;
layout(location=3) flat in ivec2 opacityMap;
layout(location=4) flat in uvec2 face;
#ifdef OVR_COVERAGE_SURFACE
layout(location=0) in vec3 vertexColor;
layout(location=5) in vec3 localPosition;
layout(location=6) flat in int baseTexture;
layout(location=7) flat in vec3 captureDirection;
layout(location=0) out vec4 capturedAlbedo;
layout(location=1) out vec4 capturedNormal;
#endif
void main() {
    // The pipeline uses CCW and no hardware culling. A single compact stream
    // can contain either authored winding, reflected transforms and cutouts.
    bool culled=face.x!=0u && gl_FrontFacing==(face.y!=0u);
#ifndef OVR_COVERAGE_SURFACE
    if(culled)discard;
#endif
    materialAlpha(texcoord,opacityParams,opacityMap);
#ifdef OVR_COVERAGE_SURFACE
    vec3 albedo=vertexColor*materialBaseColor(texcoord,baseTexture);
    bool validColor=!any(isnan(albedo)) && !any(isinf(albedo)) && all(lessThanEqual(albedo,vec3(65504)));
    // Some devices saturate rather than preserve infinity when narrowing a
    // color attachment. Carry validity before conversion; never discard the
    // depth winner merely because its material cannot fit this payload.
    capturedAlbedo=vec4(max(albedo,vec3(0)),validColor ? 1 : 0);
    // Match Fast Diffuse's geometric-normal model. Retain normals in prototype
    // space; the receiver applies the current inverse-transpose and lighting.
    vec3 n=cross(dFdxFine(localPosition),dFdyFine(localPosition));
    float magnitude=dot(n,n);
    n=magnitude>0 ? n*inversesqrt(magnitude) : captureDirection;
    if(dot(n,captureDirection)<0)n=-n;
    bool validNormal=!any(isnan(n)) && !any(isinf(n)) && dot(n,n)>0;
    capturedNormal=vec4(n,validNormal ? 1 : 0);
    // Keep helpers available through texture footprints and geometric normals.
    if(culled || !materialCovered)discard;
#endif
}
