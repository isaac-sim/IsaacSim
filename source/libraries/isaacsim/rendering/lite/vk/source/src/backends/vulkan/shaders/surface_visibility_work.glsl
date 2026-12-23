// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// One record per pixel requiring direct evaluation. Classification and resolve
// own disjoint phases; no host readback controls dispatch.
struct VisibilityWork { vec4 positionRoughness,normalCoat,geometricCoatRoughness,f0PixelMask; };
layout(set=5,binding=5,std430) buffer VisibilityQueue {
    uint groupsX,groupsY,groupsZ,workCount;
#ifdef OVR_SURFACE_MATERIAL_READ
    uint visibilityWork[];
#else
    VisibilityWork visibilityWork[];
#endif
};
struct ResolvedVisibility { vec3 diffuse,specular,coat; };
// Scalar layout removes vec3's per-record padding without reducing precision.
layout(set=5,binding=6,std430) buffer ResolvedVisibilityBuffer { float resolvedVisibilityWords[]; };
void storeVisibilityLobe(uint pixel,uint lobe,vec3 value) {
    uint at=pixel*9u+lobe*3u;
    resolvedVisibilityWords[at]=value.x;
    resolvedVisibilityWords[at+1u]=value.y;
    resolvedVisibilityWords[at+2u]=value.z;
}
vec3 loadVisibilityLobe(uint pixel,uint lobe) {
    uint at=pixel*9u+lobe*3u;
    return vec3(resolvedVisibilityWords[at],resolvedVisibilityWords[at+1u],resolvedVisibilityWords[at+2u]);
}
ResolvedVisibility loadResolvedVisibility(uint pixel) {
    return ResolvedVisibility(loadVisibilityLobe(pixel,0u),loadVisibilityLobe(pixel,1u),loadVisibilityLobe(pixel,2u));
}
