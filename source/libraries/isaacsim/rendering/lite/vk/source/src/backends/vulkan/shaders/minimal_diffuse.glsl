// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "cluster_list.glsl"
#include "photometric_light.glsl"
#include "far_field_light.glsl"

// Shared by ordinary forward shading and the direct-MDL minimal material pass.
// Callers provide lighting, clustered lights, PI and safeNormalize.
vec3 srgb(vec3 value) {
    return mix(12.92*value,1.055*pow(value,vec3(1/2.4))-.055,greaterThan(value,vec3(.0031308)));
}
// Most clustered lights miss a given pixel (outside their range or behind the
// emitter). Their photometric profile lookup is skipped; a zero contribution
// would add nothing anyway.
vec3 photometricDiffuseLight(uint index,vec3 N,vec3 base) {
    vec3 contribution=fastDiffuseSceneLight(lights[index],worldPosition,N,base);
    return all(equal(contribution,vec3(0)))?contribution:
        contribution*photometricLightFactor(index,worldPosition);
}
vec3 minimalDiffuse(vec3 N,vec3 base) {
    // The base colour is a dielectric diffuse base (F0 .04) under the layer
    // the reference renderer adds: it darkens toward grazing view
    // (layer_weight.h). One weight per pixel covers every light and the dome.
    float nv=clamp(dot(N,safeNormalize(lighting.eye.xyz-worldPosition,N)),0.0,1.0);
    // The provider supplies a tint-only dome approximation at the authored
    // radiance scale; no environment texture or visibility work is needed.
    vec3 environment=base*diffuseDomeRadiance(N);
    vec3 result=base*(lighting.keyRadiance.rgb*max(dot(N,safeNormalize(lighting.keyDirection.xyz,N)),0.0)
                 +lighting.fillRadiance.rgb*max(dot(N,safeNormalize(lighting.fillDirection.xyz,N)),0.0))/PI;
#ifdef OVR_SCENE_DIFFUSE
    result+=OVR_SCENE_DIFFUSE(N,base);
#else
    result+=base*farFieldLightRadiance(worldPosition,N);
    for(uint i=0;i<clusters.counts.y;++i) result+=photometricDiffuseLight(i,N,base);
    if(clusters.counts.x>clusters.counts.y) {
        ClusterList list=clusterList(clusterIndex(worldPosition,OVR_PIXEL_COORD.xy,clusters));
        for(uint i=0u;i<list.count;++i) {
            uint index=clusterLightIndex(list,i);
            result+=photometricDiffuseLight(index,N,base);
        }
    }
#endif
#ifdef OVR_DIFFUSE_IRRADIANCE_ONLY
    // Irradiance history must stay view-independent: return the unweighted
    // sum; compact_diffuse_compose.frag applies the same layer weights.
    return result+base*diffuseDomeRadiance(N);
#else
    result=(result+environment)*layerBaseWeight(.04,nv);
#ifdef OVR_HDR_SCENE_COLOR
    captureLinearColor(result,1);
#endif
    vec3 linear=max(result,vec3(0))*lighting.display.x;
    vec3 mapped=ovrToneCurve(linear);
    return lighting.display.z>0?pow(mapped,vec3(lighting.display.z)):srgb(mapped);
#endif
}
