// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "sparse_udim.glsl"
// Shared geometry visibility. The caller supplies a scene-relative origin,
// direction and endpoint bound; primary surfaces remain rasterized.
layout(set=3,binding=0) uniform accelerationStructureEXT rayScene;
layout(set=3,binding=1,std430) readonly buffer RayVertices { float rayVertices[]; };
layout(set=3,binding=2,std430) readonly buffer RayIndices { uint rayIndices[]; };
struct RayMaterial { uvec4 geometry; vec4 coverage; };
layout(set=3,binding=3,std430) readonly buffer RayMaterials { RayMaterial rayMaterials[]; };
vec2 rayUv(uint vertex,uvec4 geometry) {
    uint offset=geometry.y+vertex*geometry.z;
    return vec2(rayVertices[offset],rayVertices[offset+1]);
}
// After raySegmentHit: the product of the transmittances (1 - alpha x opacity) of the blended surfaces the segment
// crosses (1 when none), and the nearest one's parameter (-1 when none). Meaningful when the segment is otherwise clear.
float rayTransmittance=1,rayBlendedHit=-1;
// The committed blocker's parameter along direction (t, direction units), or -1 when the segment is clear of opaque
// and alpha-tested geometry (blended surfaces only attenuate it: rayTransmittance).
#define OVR_RAY_HIT_DISTANCE 1
float raySegmentHit(vec3 origin,vec3 direction,float maximum) {
    rayTransmittance=1;
    rayBlendedHit=-1;
    rayQueryEXT query;
    rayQueryInitializeEXT(query,rayScene,
        gl_RayFlagsTerminateOnFirstHitEXT|gl_RayFlagsCullBackFacingTrianglesEXT,
        255,origin,0,direction,maximum);
    while(rayQueryProceedEXT(query)) {
        if(rayQueryGetIntersectionTypeEXT(query,false)!=gl_RayQueryCandidateIntersectionTriangleEXT) continue;
        uint instance=rayQueryGetIntersectionInstanceCustomIndexEXT(query,false);
        RayMaterial material=rayMaterials[instance];
        float coverage=material.coverage.x;
        if(material.geometry.w>0u) {
            uint index=material.geometry.x+3u*rayQueryGetIntersectionPrimitiveIndexEXT(query,false);
            vec2 barycentric=rayQueryGetIntersectionBarycentricsEXT(query,false);
            vec2 uv=rayUv(rayIndices[index],material.geometry)*(1-barycentric.x-barycentric.y)
                   +rayUv(rayIndices[index+1],material.geometry)*barycentric.x
                   +rayUv(rayIndices[index+2],material.geometry)*barycentric.y;
            // Explicit base level; raster derivative-based opacity LOD is not
            // defined along secondary rays. Thin/minified cutouts need review.
            coverage*=ovrSampleLod0(int(material.geometry.w-1u),uv)[int(material.coverage.w)];
        }
        if(!(material.coverage.z>0 && coverage>0)) continue;
        // Alpha-tested surfaces block where they pass their cutoff, blended ones (no cutoff) only when they saturate;
        // otherwise a blended surface attenuates the segment by its transmittance and traversal goes on. Each
        // candidate is visited once (NO_DUPLICATE_ANY_HIT, ray_scene.cpp) and the product does not depend on the
        // order; a candidate beyond an opaque blocker found later does not matter, since the segment is then blocked.
        if(material.coverage.y>0 ? coverage>=material.coverage.y : coverage*material.coverage.z>=.999)
            rayQueryConfirmIntersectionEXT(query);
        else if(material.coverage.y<=0) {
            rayTransmittance*=1-coverage*material.coverage.z;
            float t=rayQueryGetIntersectionTEXT(query,false);
            rayBlendedHit=rayBlendedHit<0?t:min(rayBlendedHit,t);
        }
    }
    return rayQueryGetIntersectionTypeEXT(query,true)==gl_RayQueryCommittedIntersectionNoneEXT?-1:
           rayQueryGetIntersectionTEXT(query,true);
}
float raySegmentVisibility(vec3 origin,vec3 direction,float maximum) {
    return raySegmentHit(origin,direction,maximum)<0?rayTransmittance:0;
}
