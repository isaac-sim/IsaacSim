#version 460
// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#extension GL_EXT_nonuniform_qualifier : require
#extension GL_GOOGLE_include_directive : require
#ifdef OVR_MESH_GEOMETRY
#extension GL_EXT_mesh_shader : require
#define OVR_ID_PRIMITIVE perprimitiveEXT
#else
#define OVR_ID_PRIMITIVE
#endif
layout(location=0) OVR_ID_PRIMITIVE flat in uvec2 identity;
layout(location=1) in vec2 texcoord;
#ifdef OVR_MESH_GEOMETRY
// The stable surface ID already names the instance. Fetch its small coverage
// record for rasterized samples instead of exporting it for every primitive.
#include "../../../../include/ovr/detail/surface_identity_layout.h"
#define OVR_MATERIAL_INSTANCE_ID (identity.y & OVR_SURFACE_INSTANCE_INDEX_MASK)
#include "surface_instance.glsl"
layout(set=4,binding=3,std430) readonly buffer SurfaceInstances { uvec4 surfaceInstances[]; };
#else
layout(location=2) OVR_ID_PRIMITIVE flat in vec3 opacityParams;
layout(location=3) OVR_ID_PRIMITIVE flat in ivec2 opacityMap;
#endif
layout(location=0) out uvec2 surfaceId;
#ifdef OVR_ID_AO
layout(location=6) in vec3 worldNormal;
layout(location=1) out vec4 normal;
#endif
#ifndef OVR_MESH_GEOMETRY
layout(location=5) OVR_ID_PRIMITIVE flat in uint rasterReflection;
#endif
#if defined(OVR_REGIONAL_GEOMETRY) && !defined(OVR_REGIONAL_PROVOKING) && !defined(OVR_MESH_GEOMETRY)
layout(location=4) flat in uint regionalTriangleOffset;
#endif
#include "opacity.glsl"
#include "surface_identity.glsl"
void main() {
#ifdef OVR_MESH_GEOMETRY
    if(evaluateOpacity) {
        uint base=OVR_INSTANCE_MATERIAL_BASE(surfaceInstances,surfaceInstanceIndex(identity));
        vec3 params=vec3(uintBitsToFloat(surfaceInstances[base+5u]).yz,
                         uintBitsToFloat(surfaceInstances[base]).w);
        materialAlpha(texcoord,params,ivec2(surfaceInstances[base+6u].zw));
    }
#else
    materialAlpha(texcoord,opacityParams,opacityMap);
#endif
#ifdef OVR_ID_AO
    normal=vec4(dot(worldNormal,worldNormal)>1e-20 ? normalize(worldNormal) : vec3(0),1);
#endif
#ifdef OVR_SELECTION_ID
    // Selection needs the owning draw/instance and depth, not gl_PrimitiveID.
    // Avoid imposing the geometryShader feature on a forward-only device.
    surfaceId=identity;
#elif defined(OVR_REGIONAL_PROVOKING) || defined(OVR_MESH_GEOMETRY)
    surfaceId=identity;
#elif defined(OVR_REGIONAL_GEOMETRY)
    surfaceId=uvec2(0x80000000u|(identity.x+uint(gl_PrimitiveID)-regionalTriangleOffset),identity.y);
#else
    surfaceId=uvec2(identity.x+3u*uint(gl_PrimitiveID),identity.y);
#endif
#ifdef OVR_MESH_GEOMETRY
#ifdef OVR_SELECTION_ID
    surfaceId.y=surfaceInstanceIndex(surfaceId);
#else
    // The mesh stage preloads reflection into the face bit. Preserve the
    // original instance index and combine it with the rasterizer's winding.
    surfaceId.y^=gl_FrontFacing?0u:OVR_SURFACE_INSTANCE_BACK_FACE_BIT;
#endif
#elif !defined(OVR_SELECTION_ID)
    surfaceId=surfaceIdentityWithFacing(surfaceId,gl_FrontFacing!=(rasterReflection!=0u));
#endif
}
