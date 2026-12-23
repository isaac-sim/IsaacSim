// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// Included by mesh.frag after cachedAreaVisibility; mesh.frag's AREA_SPECULAR_VISIBILITY applies it.
layout(constant_id=77) const bool areaSpecularLobe=false;
// With lobe-sampled specular planes (areaSpecularLobe; renderer_state.h areaSpecularLobe), each opaque pixel's
// filtered roughness, for the next frame's rays (visibility.comp areaReceiverRoughness): the visibility buffer's last
// width x height floats, wherever that buffer currently ends.
void areaStoreRoughness(float roughness) {
#if !defined(OVR_VISIBILITY_MSAA) && !defined(OVR_SURFACE_MSAA) && !defined(OVR_COMMON_FORWARD_BLEND) && !defined(OVR_SURFACE_COMPUTE)
    if(!areaSpecularLobe || !cachedAreaVisibility)return;
    uint pixels=clusters.counts.z*clusters.counts.w,end=uint(lightingData.length())*4u;
    if(end<OVR_LIGHTING_TABLE_FLOATS+2u*pixels)return;
    uint index=end-pixels+uint(OVR_PIXEL_COORD.y)*clusters.counts.z+uint(OVR_PIXEL_COORD.x);
    lightingData[index>>2u][index&3u]=roughness;
#endif
}
// The traced environment plane at this pixel (lighting.displayControl.z: its index + 1; visibility.comp): the
// share of the glossy lobe's reflections that reach the sky, or -1 where this frame traced none (the environment
// field's marching stands in; environment_visibility.glsl).
#define OVR_ENVIRONMENT_RAY_PLANE 1
float environmentRayPlaneVisibility() {
#if defined(OVR_VISIBILITY_MSAA) || defined(OVR_SURFACE_COMPUTE)
    return -1;
#else
    if(!cachedAreaVisibility || lighting.displayControl.z<.5)return -1;
    uint pixels=clusters.counts.z*clusters.counts.w;
    uint index=OVR_LIGHTING_TABLE_FLOATS+(uint(lighting.displayControl.z)-1u)*pixels+
               uint(OVR_PIXEL_COORD.y)*clusters.counts.z+uint(OVR_PIXEL_COORD.x);
    // Up to 4: a few rays estimate the visible radiance without bias (area_shadow_ray.glsl).
    return clamp(lightingData[index>>2u][index&3u],0.0,4.0);
#endif
}
// A traced rectangle's slot + 0.5 (directionOuter.w) marks a specular plane after its diffuse one
// (OVR_AREA_SHADOW_SPECULAR, visibility.comp): specular visibility / diffuse visibility, which the diffuse ratio
// applied to the whole contribution in lightVisibility turns back into the specular visibility. The mirror point
// stands for a narrow lobe only: from roughness 0.1 to 0.35 the ratio fades to 1 (the diffuse-weighted visibility),
// since a broad lobe sees most of a broad emitter even where its mirror point is blocked. Lobe-sampled planes
// (areaSpecularLobe) hold the lobe's own visibility and apply at any roughness.
float areaSpecularRatio(LightRecord light,float roughness) {
#ifdef OVR_VISIBILITY_MSAA
    return 1;
#else
    if(!cachedAreaVisibility || !evaluateLightShadows || light.intensityType.w<2.5 || light.axisU.w<=0 ||
       light.directionOuter.w<1 || fract(light.directionOuter.w)<.25)
        return 1;
    uint pixels=clusters.counts.z*clusters.counts.w;
    uint pixel=uint(OVR_PIXEL_COORD.y)*clusters.counts.z+uint(OVR_PIXEL_COORD.x);
    uint index=OVR_LIGHTING_TABLE_FLOATS+(uint(light.directionOuter.w)-1u)*pixels+pixel;
    float diffuse=lightingData[index>>2u][index&3u];
    index+=pixels;
    float specular=lightingData[index>>2u][index&3u];
    float ratio=clamp(specular/max(diffuse,1.0/64.0),0.0,64.0);
    return areaSpecularLobe?ratio:mix(ratio,1.0,smoothstep(.1,.35,roughness));
#endif
}
// A traced sphere, spot or distant light's visibility (OVR_AREA_SHADOW_SPHERES / _SUN: shapingCone.w holds minus its
// slot, - 0.5 with a specular plane), or -1 for any other light; lightVisibility returns it in place of shadow maps.
float tracedSphereVisibility(LightRecord light) {
#ifdef OVR_VISIBILITY_MSAA
    return -1;
#else
    if(light.intensityType.w>2.5 || light.shapingCone.w>-1)
        return -1;
    // Traced, but this pipeline reads no planes (transparent surfaces): the light has no shadow views to fall back on.
    if(!cachedAreaVisibility)
        return 1;
    uint pixels=clusters.counts.z*clusters.counts.w;
    uint pixel=uint(OVR_PIXEL_COORD.y)*clusters.counts.z+uint(OVR_PIXEL_COORD.x);
    uint index=OVR_LIGHTING_TABLE_FLOATS+(uint(-light.shapingCone.w)-1u)*pixels+pixel;
    return lightingData[index>>2u][index&3u];
#endif
}
