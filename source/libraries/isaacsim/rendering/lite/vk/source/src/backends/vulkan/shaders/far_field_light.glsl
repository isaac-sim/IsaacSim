// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#ifndef OVR_FAR_FIELD_LIGHT_GLSL
#define OVR_FAR_FIELD_LIGHT_GLSL
// Far part of unshadowed local lights (src/lighting/light_far_field.h): order-2
// SH on a world grid, after the photometric tail of the light buffer. Reads
// through photometric_light.glsl's alias of the light descriptor. Stored
// coefficients are already convolved with the clamped cosine and divided by pi;
// each point's 28th word scales the specular read (the lights' specular over
// diffuse multiplier).
struct FarFieldSH { vec3 c[9]; float specular; bool valid; };
FarFieldSH farFieldCoefficients(vec3 position) {
    FarFieldSH sh;
    sh.valid=false;
    for(int k=0;k<9;++k)sh.c[k]=vec3(0);
    sh.specular=0;
    uint base=photometricWords[clusters.counts.x*OVR_LIGHT_RECORD_WORDS+3u];
    if(photometricWords[base]==0u)return sh;
    uvec3 dims=uvec3(photometricWords[base+1u],photometricWords[base+2u],photometricWords[base+3u]);
    vec3 origin=vec3(uintBitsToFloat(photometricWords[base+4u]),uintBitsToFloat(photometricWords[base+5u]),
                     uintBitsToFloat(photometricWords[base+6u]));
    float cell=uintBitsToFloat(photometricWords[base+7u]);
    // Receivers outside the region (the grid spans the scene bounds) clamp to it.
    vec3 g=clamp((position-origin)/cell,vec3(0),vec3(dims-1u));
    uvec3 i0=min(uvec3(g),dims-2u);
    vec3 f=g-vec3(i0);
    for(uint corner=0u;corner<8u;++corner) {
        uvec3 o=uvec3(corner&1u,(corner>>1)&1u,(corner>>2)&1u);
        vec3 w3=mix(1-f,f,vec3(o));
        float w=w3.x*w3.y*w3.z;
        if(w<=0)continue;
        uvec3 i=i0+o;
        uint at=base+8u+((i.z*dims.y+i.y)*dims.x+i.x)*28u;
        for(uint k=0u;k<9u;++k)
            sh.c[k]+=w*vec3(uintBitsToFloat(photometricWords[at+3u*k]),
                            uintBitsToFloat(photometricWords[at+3u*k+1u]),
                            uintBitsToFloat(photometricWords[at+3u*k+2u]));
        sh.specular+=w*uintBitsToFloat(photometricWords[at+27u]);
    }
    sh.valid=true;
    return sh;
}
void farFieldBasis(vec3 d,out float y[9]) {
    y[0]=.282095;
    y[1]=.488603*d.y; y[2]=.488603*d.z; y[3]=.488603*d.x;
    y[4]=1.092548*d.x*d.y; y[5]=1.092548*d.y*d.z; y[6]=.315392*(3*d.z*d.z-1);
    y[7]=1.092548*d.x*d.z; y[8]=.546274*(d.x*d.x-d.y*d.y);
}
// Reflected radiance of a white Lambertian receiver with normal N.
vec3 farFieldDiffuse(FarFieldSH sh,vec3 N) {
    if(!sh.valid)return vec3(0);
    float y[9];
    farFieldBasis(N,y);
    vec3 result=vec3(0);
    for(int k=0;k<9;++k)result+=y[k]*sh.c[k];
    return max(result,vec3(0));
}
// Incident radiance around direction R, blurred by a lobe of GGX alpha: the
// stored band weights (1, 2/3, 1/4 of pi/pi) are divided out and replaced by a
// Gaussian zonal falloff. Order-2 SH is itself broad, so this suits rough and
// medium lobes; sharp highlights of individual far lights are not represented.
// Scaled by the lights' specular multiplier (FarFieldSH.specular).
vec3 farFieldRadiance(FarFieldSH sh,vec3 R,float alpha) {
    if(!sh.valid)return vec3(0);
    float y[9];
    farFieldBasis(R,y);
    float s=max(alpha*alpha,1e-3);
    float g1=exp(-1.0*s)*1.5, g2=exp(-3.0*s)*4.0;
    vec3 result=y[0]*sh.c[0];
    for(int k=1;k<4;++k)result+=g1*y[k]*sh.c[k];
    for(int k=4;k<9;++k)result+=g2*y[k]*sh.c[k];
    // Dividing out A_l/pi recovers the incident radiance projection itself.
    return max(result,vec3(0))*sh.specular;
}
vec3 farFieldLightRadiance(vec3 position,vec3 N) {
    return farFieldDiffuse(farFieldCoefficients(position),N);
}
#endif
