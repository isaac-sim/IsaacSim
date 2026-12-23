// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#ifndef OVR_INCIDENT_MOMENTS_PROJECT_GLSL
#define OVR_INCIDENT_MOMENTS_PROJECT_GLSL
#include "incident_moments.glsl"

// One 64-lane workgroup per record. Ordinary float32 compute, no atomics,
// subgroups or optional features. 14,848 bytes fit Vulkan's minimum 16 KiB.
// Flat scalar storage avoids std430 vec3 padding in the shared reduction.
shared float incidentPartials[19*3*64];
shared uint incidentInvalid[64];

uint incidentAccumulate(vec3 inputDirection,float weight,vec3 radiance,
                        inout vec3 coefficients[19]) {
    vec3 direction;
    if(!incidentUnit(inputDirection,direction))return 1u;
    if(isnan(weight) || isinf(weight) || weight<0)return 2u;
    if(!incidentFinite(radiance) || any(lessThan(radiance,vec3(0))))return 4u;
    vec3 mass=radiance*weight;
    if(!incidentFinite(mass))return 8u;
    float basis[19];incidentBasis(direction,basis);
    uint invalid=0u;
    for(uint term=0u;term<19u;++term) {
        coefficients[term]+=mass*basis[term];
        if(!incidentFinite(coefficients[term]))invalid|=8u;
    }
    return invalid;
}

// Every lane must call, including empty/invalid records. The return value is
// identical across the group, allowing lane-local evaluation after publication.
IncidentMoments incidentProject(vec3 coefficients[19],uint invalid,uint sampleCount) {
    uint lane=gl_LocalInvocationIndex;
    for(uint term=0u;term<19u;++term)
        for(uint channel=0u;channel<3u;++channel)
            incidentPartials[(term*3u+channel)*64u+lane]=coefficients[term][channel];
    incidentInvalid[lane]=invalid;
    barrier();
    for(uint stride=32u;stride>0u;stride>>=1u) {
        if(lane<stride) {
            for(uint term=0u;term<19u;++term)
                for(uint channel=0u;channel<3u;++channel) {
                    uint offset=(term*3u+channel)*64u+lane;
                    incidentPartials[offset]+=incidentPartials[offset+stride];
                }
            incidentInvalid[lane]|=incidentInvalid[lane+stride];
        }
        barrier();
    }
    IncidentMoments record;
    uint flags=incidentInvalid[0];
    for(uint term=0u;term<19u;++term) {
        record.terms[term]=vec4(incidentPartials[(term*3u)*64u],
            incidentPartials[(term*3u+1u)*64u],incidentPartials[(term*3u+2u)*64u],0);
        if(!incidentFinite(record.terms[term].xyz))flags|=8u;
    }
    // Account for the lane-local sum, six tree additions and basis/evaluation
    // arithmetic. Bounds concern this prepared discrete measure, not missing
    // source samples or spatial interpolation. Excessively long sums reject.
    uint iterations=sampleCount/64u+uint(sampleCount%64u!=0u);
    float error=(float(iterations)+64)*1.1920928955078125e-7;
    float sigma=error/(1-error);
    if(isnan(sigma) || isinf(sigma) || sigma<0 || sigma>=.01)flags|=16u;
    record.rounding=vec4(sigma,0,0,0);
    record.state=uvec4(sampleCount,uint(flags==0u),0,flags);
    return record;
}
#endif
