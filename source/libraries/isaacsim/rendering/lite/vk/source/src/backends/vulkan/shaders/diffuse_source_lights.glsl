// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#ifndef OVR_DIFFUSE_SOURCE_LIGHTS_GLSL
#define OVR_DIFFUSE_SOURCE_LIGHTS_GLSL
#ifndef OVR_DIFFUSE_SOURCE_SAMPLE_DEFAULT
#define OVR_DIFFUSE_SOURCE_SAMPLE_DEFAULT 0u
#endif
layout(constant_id=61) const uint diffuseSourceLightSamples=OVR_DIFFUSE_SOURCE_SAMPLE_DEFAULT;
#ifndef OVR_DIFFUSE_SOURCE_LIGHT_COUNT
#define OVR_DIFFUSE_SOURCE_LIGHT_COUNT clusters.counts.x
#endif
#ifndef OVR_DIFFUSE_SOURCE_LIGHT
#define OVR_DIFFUSE_SOURCE_LIGHT(i) lights[i]
#endif
#ifndef OVR_DIFFUSE_SOURCE_SHADOWS
#define OVR_DIFFUSE_SOURCE_SHADOWS (lighting.renderControl.w>=.5)
#endif
#ifndef OVR_DIFFUSE_SOURCE_RECORD
#define OVR_DIFFUSE_SOURCE_RECORD(i)
#endif
// A source's unshadowed light reflected toward the probe; the default is the
// diffuse base alone.
#ifndef OVR_DIFFUSE_SOURCE_RESPONSE
#define OVR_DIFFUSE_SOURCE_RESPONSE(light,p,n,base) diffuseSceneLight(light,p,n,base)
#endif
#ifndef OVR_DIFFUSE_SOURCE_VISIBILITY
float diffuseDirectLightVisibility(LightRecord light,vec3 position,vec3 geometric) {
    vec3 delta=light.positionRange.xyz-position;
    float maximum=light.intensityType.w>.5?length(delta):diffuseSpacing.w;
    vec3 direction=light.intensityType.w>.5?delta/max(maximum,1e-20):-light.directionOuter.xyz;
    return light.axisU.w!=0?diffuseSourceVisibility(position,geometric,direction,maximum):1;
}
#define OVR_DIFFUSE_SOURCE_VISIBILITY(light,p,g) diffuseDirectLightVisibility(light,p,g)
#endif
vec3 diffuseAllDirectLights(vec3 position,vec3 normal,vec3 geometric,vec3 base) {
    vec3 response=vec3(0);
    for(uint i=0u;i<OVR_DIFFUSE_SOURCE_LIGHT_COUNT;++i) {
        LightRecord light=OVR_DIFFUSE_SOURCE_LIGHT(i);
        vec3 contribution=OVR_DIFFUSE_SOURCE_RESPONSE(light,position,normal,base);
        if(any(greaterThan(contribution,vec3(0)))) {
            if(light.axisU.w!=0 && OVR_DIFFUSE_SOURCE_SHADOWS)OVR_DIFFUSE_SOURCE_RECORD(i);
            response+=contribution*OVR_DIFFUSE_SOURCE_VISIBILITY(light,position,geometric);
        }
    }
    return response;
}
vec3 diffuseSampledDirectLights(vec3 position,vec3 normal,vec3 geometric,vec3 base,uint seed) {
    if(diffuseSourceLightSamples==0u || !OVR_DIFFUSE_SOURCE_SHADOWS)
        return diffuseAllDirectLights(position,normal,geometric,base);
    // Sample only shadowed terms. Unshadowed terms are inexpensive and exact.
    // Mix contribution-weighted and uniform selection. The uniform half keeps
    // dim visible sources sampled when a bright source is behind a blocker.
    // Max RGB gives every positive color channel support. Independent streams
    // avoid coupling the mixture choice to either reservoir's replacement.
    vec4 selected[4];uint indices[4];float visibility[4];
    vec4 uniformSelected[4];uint uniformIndices[4];
    vec3 response=vec3(0);float total=0;uint shadowed=0u;
    for(uint i=0u;i<OVR_DIFFUSE_SOURCE_LIGHT_COUNT;++i) {
        LightRecord light=OVR_DIFFUSE_SOURCE_LIGHT(i);
        vec3 contribution=OVR_DIFFUSE_SOURCE_RESPONSE(light,position,normal,base);
        if(!any(greaterThan(contribution,vec3(0))))continue;
        if(light.axisU.w==0) {response+=contribution;continue;}
        float weight=max(max(contribution.x,contribution.y),contribution.z);
        float next=total+weight;
        if(isnan(next) || isinf(next) || any(isnan(contribution)) || any(isinf(contribution)))
            return diffuseAllDirectLights(position,normal,geometric,base);
        ++shadowed;total=next;
        for(uint slot=0u;slot<diffuseSourceLightSamples;++slot) {
            uint random=diffuseHash(seed+0x9e3779b9u*(i+1u)+0x85ebca6bu*(slot+1u));
            float u=(float(random>>8u)+.5)*(1.0/16777216.0);
            if(shadowed==1u || u*total<weight) {selected[slot]=vec4(contribution,weight);indices[slot]=i;}
            uint uniformRandom=diffuseHash(seed+0xd1b54a35u*(i+1u)+0x94d049bbu*(slot+1u));
            float uniformU=(float(uniformRandom>>8u)+.5)*(1.0/16777216.0);
            if(shadowed==1u || uniformU*float(shadowed)<1) {
                uniformSelected[slot]=vec4(contribution,weight);uniformIndices[slot]=i;
            }
        }
    }
    if(shadowed==0u)return response;
    // With few sources, exact evaluation fits the same connection budget.
    if(shadowed<=diffuseSourceLightSamples)
        return diffuseAllDirectLights(position,normal,geometric,base);
    for(uint slot=0u;slot<diffuseSourceLightSamples;++slot) {
        if((diffuseHash(seed+0xa511e9b3u+0x63d83595u*(slot+1u))&1u)!=0u) {
            selected[slot]=uniformSelected[slot];indices[slot]=uniformIndices[slot];
        }
        bool reused=false;
        for(uint previous=0u;previous<slot;++previous)if(indices[previous]==indices[slot]) {
            visibility[slot]=visibility[previous];reused=true;break;
        }
        if(!reused) {
            OVR_DIFFUSE_SOURCE_RECORD(indices[slot]);
            visibility[slot]=OVR_DIFFUSE_SOURCE_VISIBILITY(
                OVR_DIFFUSE_SOURCE_LIGHT(indices[slot]),position,geometric);
        }
        float probability=.5*(selected[slot].w/total+1.0/float(shadowed));
        response+=selected[slot].rgb*(visibility[slot]/(probability*float(diffuseSourceLightSamples)));
    }
    return response;
}
#undef OVR_DIFFUSE_SOURCE_VISIBILITY
#undef OVR_DIFFUSE_SOURCE_SHADOWS
#undef OVR_DIFFUSE_SOURCE_LIGHT
#undef OVR_DIFFUSE_SOURCE_LIGHT_COUNT
#undef OVR_DIFFUSE_SOURCE_RECORD
#undef OVR_DIFFUSE_SOURCE_RESPONSE
#endif
