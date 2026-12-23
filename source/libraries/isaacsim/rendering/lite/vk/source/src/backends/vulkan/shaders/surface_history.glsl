// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// Included after surface IDs and SurfaceMaterial declarations. History is
// renderer-owned and corresponds to the last successfully submitted frame.
#include "surface_identity.glsl"
layout(set=6,binding=0,std430) readonly buffer PreviousVisibility { float previousVisibilityWords[]; };
layout(set=6,binding=1,std430) readonly buffer PreviousMaterials {
    mat4 previousMaterialCamera; uvec4 previousExtentGeometry;
    SurfaceMaterial previousMaterials[];
};
layout(set=6,binding=2) uniform usampler2D previousSurfaceIds;
layout(set=6,binding=3,std430) readonly buffer PreviousAges { uint previousAges[]; };
layout(set=6,binding=4,std430) buffer CurrentAges { uint currentAges[]; };
layout(set=6,binding=5,std140) uniform HistoryParameters { uvec4 historyExtentSamples; uvec4 historySequence; };
layout(set=6,binding=6) uniform sampler2D currentSurfaceDepth;
layout(set=6,binding=7) uniform sampler2D previousSurfaceDepth;
struct HistoryMotionTransform { mat4 clip; uvec4 flags; };
layout(set=4,binding=4,std430) readonly buffer HistoryMotionTransforms {
    mat4 historyCurrentCamera; uvec4 historyGeometry;
    HistoryMotionTransform historyTransforms[];
};
layout(set=4,binding=5,std430) readonly buffer HistoryMotions { vec4 historyMotions[]; };
bvec3 historyMaterialCompatible(SurfaceMaterial a,SurfaceMaterial b) {
    if(a.normalRoughness.w<0 || b.normalRoughness.w<0 || dot(a.normalRoughness.xyz,b.normalRoughness.xyz)<.995) return bvec3(false);
    bool coat=abs(a.pbrMetallic.y-b.pbrMetallic.y)<.015;
    bool reflectance=all(lessThan(abs(a.baseAlpha.xyz-b.baseAlpha.xyz),vec3(.02))) &&
                     abs(a.pbrMetallic.w-b.pbrMetallic.w)<.015 && abs(a.pbrMetallic.x-b.pbrMetallic.x)<.015;
    return bvec3(coat,coat && reflectance && abs(a.normalRoughness.w-b.normalRoughness.w)<.015,
                 abs(a.pbrMetallic.z-b.pbrMetallic.z)<.015);
}
bvec3 historyCorrespondence(ivec2 pixel,out uint oldPixel) {
    oldPixel=0u;
    if(historyExtentSamples.z==0u) return bvec3(false);
    uint at=uint(pixel.y)*historyExtentSamples.x+uint(pixel.x);
    vec4 motion=historyMotions[at];
    if(motion.w==0) return bvec3(false);
    uvec2 identity=texelFetch(surfaceIds,pixel,0).xy;
    if(identity.x==0xffffffffu) return bvec3(false);
    ivec2 old=ivec2(floor(vec2(pixel)+.5+motion.xy));
    if(any(lessThan(old,ivec2(0))) || any(greaterThanEqual(old,ivec2(historyExtentSamples.xy)))) return bvec3(false);
    uvec2 expected=surfaceIdentityRemapInstance(identity,
        historyTransforms[surfaceInstanceIndex(identity)].flags.y);
    if(any(notEqual(texelFetch(previousSurfaceIds,old,0).xy,expected))) return bvec3(false);
    float depth=texelFetch(previousSurfaceDepth,old,0).r;
    float slope=0;
    for(int axis=0;axis<2;++axis) for(int sign=-1;sign<=1;sign+=2) {
        ivec2 q=clamp(old+(axis==0?ivec2(sign,0):ivec2(0,sign)),ivec2(0),ivec2(historyExtentSamples.xy)-1);
        if(all(equal(texelFetch(previousSurfaceIds,q,0).xy,expected)))
            slope=max(slope,abs(texelFetch(previousSurfaceDepth,q,0).r-depth));
    }
    if(abs(depth-motion.z)>max(2e-5,1.5*slope)) return bvec3(false);
    oldPixel=uint(old.y)*historyExtentSamples.x+uint(old.x);
    SurfaceMaterial material=preparedMaterials[at];
    bvec3 accepted=historyMaterialCompatible(material,previousMaterials[oldPixel]);
    // Sharp view-dependent lobes need a dedicated reflected-motion model.
    accepted.y=accepted.y && material.normalRoughness.w>=.2 && dot(motion.xy,motion.xy)<64;
    accepted.z=accepted.z && material.pbrMetallic.z>=.2 && dot(motion.xy,motion.xy)<64;
    uint ages=previousAges[oldPixel];
    for(uint lobe=0u;lobe<3u;++lobe) accepted[lobe]=accepted[lobe] && ((ages>>(lobe*8u))&255u)>0u;
    return accepted;
}
bvec3 temporalSamplingValid=bvec3(false);
uint temporalSamplingSeed=0u,temporalLobe=0u;
uint historyHash(uint value) {
    value^=value>>16u;value*=0x7feb352du;value^=value>>15u;value*=0x846ca68bu;return value^(value>>16u);
}
vec2 temporalRotation() {
    uint seed=historyHash(temporalSamplingSeed+temporalLobe*0x9e3779b9u);
    return vec2(seed,historyHash(seed))*2.3283064365386963e-10;
}
void configureHistorySampling(ivec2 pixel) {
    uint old;
    temporalSamplingValid=historyCorrespondence(pixel,old);
    temporalSamplingSeed=historyHash(uint(pixel.y)*historyExtentSamples.x+uint(pixel.x)) ^ historyHash(historySequence.x);
}
