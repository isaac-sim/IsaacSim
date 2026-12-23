// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#ifndef OVR_ENVIRONMENT_LOBES_H
#define OVR_ENVIRONMENT_LOBES_H
#ifdef __METAL_VERSION__
#define LOBE_VEC3 float3
#define LOBE_VEC4 float4
#define LOBE_ARGS ,constant Lighting& lighting,array<texture2d<float>,OVR_MAX_TEXTURES> textures,sampler samp,device const float4* lightingData
#define LOBE_TABLE ,lightingData
#define LOBE_SAMPLE ,lighting,textures,samp
#define LOBE_DIRECTION ,lighting
#else
#define LOBE_VEC3 vec3
#define LOBE_VEC4 vec4
#define LOBE_ARGS
#define LOBE_TABLE
#define LOBE_SAMPLE
#define LOBE_DIRECTION
#endif
LOBE_VEC3 environmentRadiance(LOBE_VEC3 N,LOBE_VEC3 V,float roughness,LOBE_VEC4 dfg,float fresnel,LOBE_VEC3 spectral LOBE_ARGS) {
    if(dfg.z>-1.0) {
        LOBE_VEC3 direction=reflect(-V,N);
        return environmentSample(environmentDirection(direction LOBE_DIRECTION),roughness LOBE_SAMPLE);
    }
    float signedNv=dot(N,V);
    float nv=pbrViewCosine(signedNv);
    LOBE_VEC3 tangent=V-N*signedNv;
    if(dot(tangent,tangent)<1e-12) {
        tangent=cross(abs(N.z)<.9?LOBE_VEC3(0,0,1):LOBE_VEC3(0,1,0),N);
    }
    tangent=normalize(tangent);
    LOBE_VEC3 bitangent=cross(N,tangent),radiance=LOBE_VEC3(0);
    for(uint i=0u;i<OVR_ENVIRONMENT_LOBE_PAIRS;++i) {
        LOBE_VEC4 unit=environmentLobe(nv,roughness,i,0u LOBE_TABLE);
        LOBE_VEC4 tail=environmentLobe(nv,roughness,i,1u LOBE_TABLE);
        // The endpoint energies differ within each shared angular region.
        // Interpolate its shape by its own energy, not the global mixture.
        float shape=fresnel*tail.w/max(mix(unit.w,tail.w,fresnel),1e-8);
        LOBE_VEC4 lobe=mix(unit,tail,shape);
        LOBE_VEC3 weight=mix(LOBE_VEC3(unit.w),LOBE_VEC3(tail.w),spectral);
        if(max(weight.x,max(weight.y,weight.z))<=0) continue;
        float z=sqrt(max(1.0-dot(lobe.xy,lobe.xy),0.0));
        LOBE_VEC3 direction=normalize(tangent*lobe.x+bitangent*lobe.y+N*z);
        radiance+=weight*environmentSample(environmentDirection(direction LOBE_DIRECTION),lobe.z LOBE_SAMPLE);
        // The next component is the exact reflection across the view/normal
        // plane. Share its table interpolation and width, retaining both samples.
        direction=normalize(tangent*lobe.x-bitangent*lobe.y+N*z);
        radiance+=weight*environmentSample(environmentDirection(direction LOBE_DIRECTION),lobe.z LOBE_SAMPLE);
    }
    return radiance;
}
#undef LOBE_VEC3
#undef LOBE_VEC4
#undef LOBE_ARGS
#undef LOBE_TABLE
#undef LOBE_SAMPLE
#undef LOBE_DIRECTION
#endif
