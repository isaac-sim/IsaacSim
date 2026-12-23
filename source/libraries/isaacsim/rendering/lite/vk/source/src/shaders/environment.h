// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#ifndef OVR_ENVIRONMENT_H
#define OVR_ENVIRONMENT_H
// Grazing reflectance from normal reflectance (pbr.h).
#ifndef PBR_F90
#define PBR_F90(f0) clamp(50.0 * (f0), 0.0 * (f0), 0.0 * (f0) + 1.0)
#endif
#include "../../include/ovr/detail/environment_filter.h"
#include "../../include/ovr/detail/irradiance_interpolation.h"
#ifdef __METAL_VERSION__
#define ENV_VEC3 float3
#define ENV_VEC2 float2
#define ENV_SH constant float4* coefficients
#else
#define ENV_VEC3 vec3
#define ENV_VEC2 vec2
#define ENV_SH vec4 coefficients[9]
#endif
// Restore the accurately projected linear band after bilinear interpolation
// of the positive irradiance map. In particular, hemispherical illumination
// must not leak across its dark normal merely because that normal lies between
// texel centers. The constant band already survives bilinear interpolation.
ENV_VEC3 environmentIrradianceInterpolation(ENV_VEC3 n,ENV_VEC2 fraction,
                                            ENV_VEC2 step,ENV_SH) {
    float ac=irradianceCircleCosine(fraction.x,step.x);
    float as=irradianceCircleSine(fraction.x,step.x);
    float tc=irradianceCircleCosine(fraction.y,step.y);
    float ts=irradianceCircleSine(fraction.y,step.y);
    float sine=sqrt(max(n.x*n.x+n.z*n.z,1e-20));
    ENV_VEC3 tangent=ENV_VEC3(n.y*n.x/sine,-sine,n.y*n.z/sine);
    ENV_VEC3 latitude=tc*n+ts*tangent;
    ENV_VEC3 interpolated=ENV_VEC3(ac*latitude.x-as*latitude.z,latitude.y,
                                  as*latitude.x+ac*latitude.z);
    ENV_VEC3 delta=n-interpolated;
    return .488602512*(delta.y*coefficients[1].xyz
        +delta.z*coefficients[2].xyz+delta.x*coefficients[3].xyz);
}
ENV_VEC3 environmentIrradiance(ENV_VEC3 n, ENV_SH) {
    float x=n.x,y=n.y,z=n.z;
    return max(ENV_VEC3(0.0),
        .282094792*coefficients[0].xyz + .488602512*y*coefficients[1].xyz
        + .488602512*z*coefficients[2].xyz + .488602512*x*coefficients[3].xyz
        + 1.092548431*x*y*coefficients[4].xyz + 1.092548431*y*z*coefficients[5].xyz
        + .315391565*(3.0*z*z-1.0)*coefficients[6].xyz
        + 1.092548431*x*z*coefficients[7].xyz
        + .546274215*(x*x-y*y)*coefficients[8].xyz);
}
// Project the incoming thin-coat transmission through the same SH bands.
// For K(t)=t*Schlick(.04,t), t>0, convolution weights relative to Lambert
// are 3/35, 2/35, -1/35 for bands 0,1,2. No radiance reconstruction/fetch.
ENV_VEC3 environmentCoatedIrradiance(ENV_VEC3 n, ENV_SH, float coat) {
    float x=n.x,y=n.y,z=n.z;
    ENV_VEC3 l0=.282094792*coefficients[0].xyz;
    ENV_VEC3 l1=.488602512*(y*coefficients[1].xyz+z*coefficients[2].xyz+x*coefficients[3].xyz);
    ENV_VEC3 l2=1.092548431*x*y*coefficients[4].xyz+1.092548431*y*z*coefficients[5].xyz
        +.315391565*(3.0*z*z-1.0)*coefficients[6].xyz
        +1.092548431*x*z*coefficients[7].xyz+.546274215*(x*x-y*y)*coefficients[8].xyz;
    return max(ENV_VEC3(0.0),l0*(1.0-coat*(3.0/35.0))
        +l1*(1.0-coat*(2.0/35.0))+l2*(1.0+coat/35.0));
}
// Integrate incoming coat attenuation against the base specular BRDF, rather
// than using diffuse irradiance's average. The split-sum radiance assumption
// remains: this ratio does not capture environment/attenuation correlation.
ENV_VEC3 environmentCoatTransmission(ENV_VEC3 f0, float coat,
                                     float A, float B, float coatA, float coatB) {
    ENV_VEC3 f90 = PBR_F90(f0);
    ENV_VEC3 absorbed=(f0*coatA+f90*coatB)/max(f0*A+f90*B,ENV_VEC3(1e-8));
    return ENV_VEC3(1.0)-coat*clamp(absorbed,ENV_VEC3(0.0),ENV_VEC3(1.0));
}
// Prepared LUTs' negative B tag enables the component model. Its Fresnel
// weights use the independently integrated A/B energy from RG.
float environmentFresnelWeight(ENV_VEC3 f0, float A, float B) {
    // Schlick is F0 times unit GGX plus (F90-F0) times its grazing tail.
    // Shared lookup directions use integrated luminance; component energies
    // below retain the independent channel weights, including low F0.
    ENV_VEC3 luminance=ENV_VEC3(.2126,.7152,.0722);
    float f90 = dot(PBR_F90(f0), luminance);
    float f=dot(f0,luminance);
    return clamp((f90-f)*B/max(f*A+f90*B,1e-8),0.0,1.0);
}
ENV_VEC3 environmentFresnelWeights(ENV_VEC3 f0, float A, float B) {
    ENV_VEC3 f90 = PBR_F90(f0);
    return clamp((f90-f0)*B/max(f0*A+f90*B,ENV_VEC3(1e-8)),ENV_VEC3(0),ENV_VEC3(1));
}
ENV_VEC3 environmentReflection(ENV_VEC3 N, ENV_VEC3 R, float unitDirection,
                              float dielectricDirection, float dielectric) {
    if(unitDirection<=-1.0) {
        float weight=mix(-1.0-unitDirection,dielectricDirection,dielectric);
        return normalize(mix(N,R,weight));
    }
    return R;
}
ENV_VEC3 environmentReflectance(ENV_VEC3 f0, float A, float B) {
    ENV_VEC3 f90 = PBR_F90(f0);
    // Compensate the single-scattering GGX energy loss in rough reflections.
    // A white conductor stays white under a uniform white environment.
    ENV_VEC3 compensation=pbrCompensation(f0,A+B);
    return clamp((f0*A+f90*B)*compensation,ENV_VEC3(0.0),ENV_VEC3(1.0));
}
float environmentSpecularOcclusion(float nv,float ao,float roughness) {
    return clamp(pow(nv+ao,exp2(-16.0*roughness-1.0))-1.0+ao,0.0,1.0);
}
#undef ENV_VEC3
#undef ENV_VEC2
#undef ENV_SH
#endif
