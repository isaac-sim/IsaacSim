// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// Raster-only estimator: integrate each rectangle analytically, then select a
// fixed number of lights for shadow-map evaluation. Expected radiance equals
// the ordinary LTC * PCSS sum. No AS, ray query or RT device feature is used.
#include "direct_light_random.glsl"
layout(constant_id=12) const uint directRasterSamples=1u;
PbrDirectLobes sampleDirectRectangles(vec3 N,vec3 V,vec3 geometric,vec3 base,float roughness,
                                    float metallic,vec3 material,vec3 energy) {
    PbrDirectLobes result;result.diffuse=result.specular=vec3(0);
    if(clusters.counts.x<=clusters.counts.y) return result;
    ClusterList list=clusterList(clusterIndex(worldPosition,gl_FragCoord.xy,clusters));
    uint end=list.count;
    if(end==0u) return result;
    AreaReceiver areaReceiver=prepareAreaReceiver(N,V,base,roughness,metallic,material,energy);
    uvec2 pixel=uvec2(gl_FragCoord.xy);
    uint state=directHash(pixel.x+pixel.y*clusters.counts.z);
    if(directRasterSamples==2u || directRasterSamples==4u) {
        // Share the expensive LTC evaluation across independent reservoirs.
        // Reserve a whole cluster-length RNG interval for each reservoir;
        // zero-weight lights may leave gaps, but streams never overlap.
        uint states[4],selected[4];
        float selectedWeight[4];
        PbrDirectLobes values[4];
        for(uint r=0u;r<directRasterSamples;++r) {
            states[r]=state+r*end*0x9e3779b9u;
            selected[r]=0u;selectedWeight[r]=0;
            values[r].diffuse=values[r].specular=vec3(0);
        }
        float total=0;
        for(uint i=0u;i<end;++i) {
            uint index=sortedClusterLightIndex(list,i);
            LightRecord light=lights[index];
            if(light.intensityType.w<=2.5) continue;
            PbrDirectLobes candidate=rectangleLightLobes(light,worldPosition,N,V,metallic,material,areaReceiver);
            float weight=dot(candidate.diffuse+candidate.specular,vec3(.2126,.7152,.0722));
            if(weight<=0) continue;
            total+=weight;
            for(uint r=0u;r<directRasterSamples;++r) {
                if(directRandom(states[r])*total<weight) {
                    selected[r]=index;selectedWeight[r]=weight;values[r]=candidate;
                }
            }
        }
        for(uint r=0u;r<directRasterSamples;++r) {
            if(selectedWeight[r]<=0) continue;
            float visibility=lightVisibility(lights[selected[r]],geometric,false);
            float weight=visibility*(total/selectedWeight[r]);
            result.diffuse+=values[r].diffuse*weight;
            result.specular+=values[r].specular*weight;
        }
        result.diffuse/=float(directRasterSamples);
        result.specular/=float(directRasterSamples);
        return result;
    }
    for(uint r=0u;r<directRasterSamples;++r) {
        float total=0,selectedWeight=0;
        uint selected=0u;
        PbrDirectLobes value;value.diffuse=value.specular=vec3(0);
        for(uint i=0u;i<end;++i) {
            uint index=sortedClusterLightIndex(list,i);
            LightRecord light=lights[index];
            if(light.intensityType.w<=2.5) continue;
            PbrDirectLobes candidate=rectangleLightLobes(light,worldPosition,N,V,metallic,material,areaReceiver);
            float weight=dot(candidate.diffuse+candidate.specular,vec3(.2126,.7152,.0722));
            if(weight<=0) continue;
            total+=weight;
            if(directRandom(state)*total<weight) {
                selected=index;selectedWeight=weight;value=candidate;
            }
        }
        if(selectedWeight<=0) continue;
        float visibility=lightVisibility(lights[selected],geometric,false);
        float weight=visibility*(total/selectedWeight);
        result.diffuse+=value.diffuse*weight;result.specular+=value.specular*weight;
    }
    result.diffuse/=float(directRasterSamples);result.specular/=float(directRasterSamples);
    return result;
}
