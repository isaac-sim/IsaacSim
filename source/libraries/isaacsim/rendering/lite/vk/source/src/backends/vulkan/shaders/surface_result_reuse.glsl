// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// Exact runtime reuse. No reprojection or approximation: CPU gates identical
// camera/capture coordinates and GPU gates identical captures and receivers.
#include "surface_identity.glsl"
layout(set=6,binding=0,std430) readonly buffer PreviousResults { float oldVisibilityWords[]; };
layout(set=6,binding=1,std430) readonly buffer PreviousPrepared {
    mat4 oldMaterialCamera; uvec4 oldExtentGeometry; SurfaceMaterial oldMaterials[];
};
layout(set=6,binding=2) uniform usampler2D oldSurfaceIds;
layout(set=6,binding=3,std430) readonly buffer PreviousEvaluations { uint oldEvaluated[]; };
layout(set=6,binding=4,std430) buffer CurrentEvaluations { uint currentEvaluated[]; };
layout(set=6,binding=5,std140) uniform ReuseParameters { uvec4 reuseExtentValid; uvec4 reuseCaptureCounts; };
layout(set=6,binding=8) uniform sampler2D oldDiffuse;
layout(set=6,binding=9) uniform sampler2D oldSpecular;
layout(set=6,binding=10) uniform sampler2D oldCoat;
layout(set=6,binding=11) uniform sampler2D oldGuide;
layout(set=6,binding=12,std430) readonly buffer CaptureChanges { uint captureChanges[]; };
struct ReuseMotionTransform { mat4 clip; uvec4 flags; };
layout(set=4,binding=4,std430) readonly buffer ReuseMotionTransforms {
    mat4 reuseCamera; uvec4 reuseGeometry; ReuseMotionTransform reuseTransforms[];
};
bool resultReuseEligible(ivec2 pixel) {
    if(reuseExtentValid.z==0u) return false;
    if(captureChanges[108]!=0u) return false;
    uvec2 identity=texelFetch(surfaceIds,pixel,0).xy;
    if(identity.x==0xffffffffu) return false;
    ReuseMotionTransform transform=reuseTransforms[surfaceInstanceIndex(identity)];
    if(transform.flags.x==0u || transform.flags.z==0u) return false;
    if(any(notEqual(texelFetch(oldSurfaceIds,pixel,0).xy,
                    surfaceIdentityRemapInstance(identity,transform.flags.y)))) return false;
    uint at=uint(pixel.y)*reuseExtentValid.x+uint(pixel.x);
    SurfaceMaterial a=preparedMaterials[at],b=oldMaterials[at];
    return a.normalRoughness.w>=0 &&
        all(equal(floatBitsToUint(a.baseAlpha),floatBitsToUint(b.baseAlpha))) &&
        all(equal(floatBitsToUint(a.normalRoughness),floatBitsToUint(b.normalRoughness))) &&
        all(equal(floatBitsToUint(a.pbrMetallic),floatBitsToUint(b.pbrMetallic)));
}
vec3 reuseVisibilityLobe(uint pixel,uint lobe) {
    uint offset=pixel*9u+lobe*3u;
    return vec3(oldVisibilityWords[offset],oldVisibilityWords[offset+1u],oldVisibilityWords[offset+2u]);
}
