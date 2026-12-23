// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#ifndef OVR_DIFFUSE_LIGHT_H
#define OVR_DIFFUSE_LIGHT_H
// Shared GLSL/MSL minimal direct illumination. No material BRDF tables,
// visibility, normal maps, metallic, roughness or clearcoat evaluation.
#ifdef __METAL_VERSION__
#define DIFF_VEC3 float3
#define DIFF_VEC4 float4
#else
#define DIFF_VEC3 vec3
#define DIFF_VEC4 vec4
#endif
#include "layer_weight.h"
DIFF_VEC3 diffuseSceneLight(LightRecord light,DIFF_VEC3 position,
                           DIFF_VEC3 N,DIFF_VEC3 base) {
    if(light.params.z<=0)return DIFF_VEC3(0);
    DIFF_VEC3 L=-light.directionOuter.xyz;
    float attenuation=1;
    if(light.intensityType.w>.5) {
        DIFF_VEC3 delta=light.positionRange.xyz-position;
        float distance=length(delta);
        if(distance>=light.positionRange.w)return DIFF_VEC3(0);
        L=distance>1e-10?delta/distance:N;
        float ratio=distance/light.positionRange.w;
        float window=1-ratio*ratio*ratio*ratio;
        attenuation=window*window;
        if(light.intensityType.w>2.5) {
#ifdef OVR_DIFFUSE_AREA_SPECIALIZATION
            if(!evaluateAreaLights)return DIFF_VEC3(0);
#endif
            if(dot(-delta,light.directionOuter.xyz)<=0)return DIFF_VEC3(0);
            // The existing hemisphere-clipped rectangle integral is diffuse
            // irradiance/pi. It handles tilted receivers and large emitters.
            DIFF_VEC3 axis=abs(N.z)<.9?DIFF_VEC3(0,0,1):DIFF_VEC3(0,1,0);
            DIFF_VEC3 tangent=normalize(cross(axis,N));
            AreaConeClip clip=areaConeClip(light,delta);
            if(clip.state<0)return DIFF_VEC3(0);
            AreaEmitter emitter=prepareAreaEmitter(clip.center,clip.u,clip.v,N,tangent);
            float integral=areaIntegral(emitter,DIFF_VEC4(1,0,0,1),true);
            return base*light.intensityType.rgb*(attenuation*integral*light.params.z)
                   *(clip.state>0?lightFocus(light,normalize(-delta)):lightShaping(light,normalize(-delta)));
        }
        float clampedDistance=max(distance,light.params.y);
        attenuation/=max(clampedDistance*clampedDistance,1e-12);
        if(light.intensityType.w>1.5) {
            attenuation *=
                spotConeFalloff(dot(-L, light.directionOuter.xyz), light.directionOuter.w,
                                light.params.x, light.params.y, distance);
        }
    }
    DIFF_VEC3 shaped=light.intensityType.w>.5?lightShaping(light,-L):DIFF_VEC3(1);
    return base*light.intensityType.rgb*shaped*(max(dot(N,L),0.0)*attenuation*light.params.z/3.141592653589793);
}
// Fast Diffuse does not evaluate shadows or specular lobes. A solid-angle
// estimate avoids four edge fits per rectangular light at every camera pixel.
// The horizon transition retains partial support when a large emitter straddles
// the receiver plane; the full LTC integral remains in General Raster.
DIFF_VEC3 fastDiffuseSceneLight(LightRecord light,DIFF_VEC3 position,
                               DIFF_VEC3 N,DIFF_VEC3 base) {
    if(light.intensityType.w<=2.5 || (light.shapingCone.x>0.0 && light.shapingCone.w>.5))
        return diffuseSceneLight(light,position,N,base);
#ifdef OVR_DIFFUSE_AREA_SPECIALIZATION
    if(!evaluateAreaLights)return DIFF_VEC3(0);
#endif
    if(light.params.z<=0)return DIFF_VEC3(0);
    DIFF_VEC3 delta=light.positionRange.xyz-position;
    float distanceSquared=dot(delta,delta);
    float distance=sqrt(distanceSquared);
    if(distance>=light.positionRange.w ||
       dot(-delta,light.directionOuter.xyz)<=0)return DIFF_VEC3(0);
    DIFF_VEC3 direction=delta/max(distance,1e-10);
    float area=4.0*length(cross(light.axisU.xyz,light.axisV.xyz));
    if(area<=1e-12)return DIFF_VEC3(0);
    const float inversePi=0.3183098861837907;
    float radiusSquared=area*inversePi;
    // Large or elongated panels subtend a broad solid angle. A center-based
    // estimate loses much of their irradiance, especially on tilted surfaces.
    // Blend through the narrow crossover so motion cannot reveal a hard switch.
    float longestAxisSquared=max(dot(light.axisU.xyz,light.axisU.xyz),
                                 dot(light.axisV.xyz,light.axisV.xyz));
    float angularExtentSquared=max(radiusSquared,0.25*longestAxisSquared)/
                               max(distanceSquared,1e-10);
    if(angularExtentSquared>=0.17)
        return diffuseSceneLight(light,position,N,base);
    float angularRadius=sqrt(radiusSquared/(distanceSquared+radiusSquared));
    float cosine=dot(N,direction);
    float horizon=max(cosine,0.0);
    if(cosine>-angularRadius && cosine<angularRadius)
        horizon=(cosine+angularRadius)*(cosine+angularRadius)/
                max(4.0*angularRadius,1e-10);
    float emitterFacing=max(dot(-direction,light.directionOuter.xyz),0.0);
    float integral=clamp(area*emitterFacing*horizon*inversePi/
                         (distanceSquared+radiusSquared),0.0,1.0);
    float ratio=distance/light.positionRange.w;
    float window=1.0-ratio*ratio*ratio*ratio;
    DIFF_VEC3 estimate=base*light.intensityType.rgb*(window*window*integral*light.params.z)
                       *lightShaping(light,-direction);
    if(angularExtentSquared<=0.15)return estimate;
    float blend=clamp((angularExtentSquared-0.15)/0.02,0.0,1.0);
    blend=blend*blend*(3.0-2.0*blend);
    return mix(estimate,diffuseSceneLight(light,position,N,base),blend);
}
#undef DIFF_VEC3
#undef DIFF_VEC4
#endif
