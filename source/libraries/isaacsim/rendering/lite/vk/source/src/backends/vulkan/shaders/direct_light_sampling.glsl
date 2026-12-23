// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// Experimental fresh RIS: a bounded candidate/visibility budget shared by all
// rectangles in the cluster. No temporal reuse, denoising or radiance clamping.
#include "ray_visibility.glsl"
layout(constant_id=12) const uint directLightRays=1u;
layout(constant_id=13) const uint directLightCandidates=8u;
#include "direct_light_random.glsl"
PbrDirectLobes rectangleSample(LightRecord light,vec2 uv,vec3 N,vec3 V,vec3 base,float roughness,
                     float metallic,vec3 material,vec3 energy,out vec3 source) {
    source=light.positionRange.xyz+(2*uv.x-1)*light.axisU.xyz+(2*uv.y-1)*light.axisV.xyz;
    vec3 center=light.positionRange.xyz-worldPosition;
    float range2=light.positionRange.w*light.positionRange.w,center2=dot(center,center);
    PbrDirectLobes result;result.diffuse=result.specular=vec3(0);
    if(center2>=range2 || dot(-center,light.directionOuter.xyz)<=0) return result;
    vec3 delta=source-worldPosition;
    float distance2=dot(delta,delta);
    if(distance2<=1e-20) return result;
    vec3 L=delta*inversesqrt(distance2);
    float emitter=max(dot(-L,light.directionOuter.xyz),0);
    float area=4*length(cross(light.axisU.xyz,light.axisV.xyz));
    result=pbrDirectLobes(L,N,V,base,roughness,metallic,material,energy);
    float window=1-(center2/range2)*(center2/range2);
    // BRDF already includes receiver cosine; area is the inverse emitter PDF.
    vec3 radiance=light.intensityType.rgb*(area*emitter/distance2*window*window);
    result.diffuse*=radiance*light.params.z;
    result.specular*=radiance*light.params.w;
    return result;
}
PbrDirectLobes sampleDirectRectangles(vec3 N,vec3 V,vec3 geometric,vec3 base,float roughness,
                           float metallic,vec3 material,vec3 energy) {
    PbrDirectLobes result;result.diffuse=result.specular=vec3(0);
    if(clusters.counts.x<=clusters.counts.y) return result;
    ClusterList list=clusterList(clusterIndex(worldPosition,gl_FragCoord.xy,clusters));
    uint end=list.count;
    if(end==0u) return result;
    uvec2 pixel=uvec2(gl_FragCoord.xy);
    uint state=directHash(pixel.x+pixel.y*clusters.counts.z);
    // This shares the finite-ray prototype's numeric guard. Large coordinates,
    // extreme scales and thin contacts still require error-bounded origins.
    float magnitude=max(max(abs(worldPosition.x),abs(worldPosition.y)),abs(worldPosition.z));
    vec3 origin=worldPosition-lighting.eye.xyz+geometric*max(1e-6,2e-6*magnitude);
    for(uint r=0u;r<directLightRays;++r) {
        float weightSum=0,selectedWeight=0;
        PbrDirectLobes selectedValue;
        selectedValue.diffuse=selectedValue.specular=vec3(0);
        vec3 selectedSource=vec3(0);
        bool shadow=false;
        for(uint c=0u;c<directLightCandidates;++c) {
            uint candidate=min(uint(directRandom(state)*float(end)),end-1u);
            uint index=sortedClusterLightIndex(list,candidate);
            LightRecord light=lights[index];
            // Non-rectangles are summed by the normal exact loop. Sampling a
            // zero here retains the proposal's support/PDF in mixed clusters.
            if(light.intensityType.w<=2.5) continue;
            vec2 uv=vec2(directRandom(state),directRandom(state));
            vec3 source;
            PbrDirectLobes value=rectangleSample(light,uv,N,V,base,roughness,metallic,material,energy,source);
            value.diffuse*=float(end);value.specular*=float(end);
            float weight=dot(value.diffuse+value.specular,vec3(.2126,.7152,.0722));
            if(weight<=0) continue;
            weightSum+=weight;
            if(directRandom(state)*weightSum<weight) {
                selectedWeight=weight; selectedValue=value; selectedSource=source;
                // Preserve existing atlas-budget fallback shadow semantics.
                shadow=evaluateLightShadows && light.axisU.w>0;
            }
        }
        if(selectedWeight<=0) continue;
        float visibility=shadow?raySegmentVisibility(origin,
            (selectedSource-lighting.eye.xyz)-origin,uintBitsToFloat(0x3f7fffffu)):1;
        // Conditional reservoir selection probability is w/sum(w). Dividing
        // by it and candidate count recovers the ordinary MC sample average.
        float weight=visibility*(weightSum/selectedWeight)/float(directLightCandidates);
        result.diffuse+=selectedValue.diffuse*weight;
        result.specular+=selectedValue.specular*weight;
    }
    result.diffuse/=float(directLightRays);result.specular/=float(directLightRays);
    return result;
}
