// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#ifndef OVR_PBR_H
#define OVR_PBR_H
// Shared GLSL/MSL material model. Perceptual roughness r maps to GGX alpha=r*r.
// See docs/backend-interface.md for the model, reference checks and limitations.
#ifdef __METAL_VERSION__
#define PBR_VEC3 float3
#else
#define PBR_VEC3 vec3
#endif
float pbrPow5(float x) { float x2 = x*x; return x2*x2*x; }
#include "layer_weight.h"
// Raster coverage determines the visible side. A perturbed shading normal can
// cross the view horizon without changing that side; keep its cosine finite
// rather than flipping the normal or dropping the whole material response.
float pbrViewCosine(float cosine) {
    return cosine>1e-4 ? min(cosine,1.0) : 1e-4;
}
PBR_VEC3 pbrHalfVector(PBR_VEC3 V, PBR_VEC3 L) {
    PBR_VEC3 sum=V+L;
    // Opposed directions can occur below the perturbed shading horizon.
    // Their zero half vector must not introduce NaNs into diffuse lighting.
    return sum/max(length(sum),1e-10);
}
// Grazing reflectance of a Schlick lobe from its normal reflectance. The default fades the grazing
// term for near-zero reflectance, including a pure diffuse material (F0=0), instead of introducing
// a phantom mirror lobe. A shader may define PBR_F90 first, for materials whose layering prescribes
// another (MDL's OmniPBR: mesh.frag).
#ifndef PBR_F90
#define PBR_F90(f0) clamp(50.0 * (f0), 0.0 * (f0), 0.0 * (f0) + 1.0)
#endif
PBR_VEC3 pbrFresnel(PBR_VEC3 f0, float cosine) {
    PBR_VEC3 f90 = PBR_F90(f0);
    return f0 + (f90-f0)*pbrPow5(1.0-clamp(cosine, 0.0, 1.0));
}
// Turquin's practical multiple-scattering approximation. The albedo is the
// integral of unit-Fresnel GGX; evaluate once per material/pixel, not per light.
PBR_VEC3 pbrCompensation(PBR_VEC3 f0, float albedo) {
    return PBR_VEC3(1.0)+f0*(1.0/max(albedo,.001)-1.0);
}
float pbrCoatFresnel(float cosine) {
    return .04 + .96*pbrPow5(1.0-clamp(cosine, 0.0, 1.0));
}
float pbrDistribution(float nh, float alpha) {
    float a2 = alpha*alpha;
    // This form avoids subtracting two nearly equal numbers at nh=1.
    float denominator = (1.0-nh*nh) + nh*nh*a2;
    return a2 / max(3.141592653589793*denominator*denominator, 1e-20);
}
float pbrVisibility(float nv, float nl, float alpha) {
    float a2 = alpha*alpha;
    float lambdaV = nl*sqrt(nv*nv*(1.0-a2)+a2);
    float lambdaL = nv*sqrt(nl*nl*(1.0-a2)+a2);
    return .5/max(lambdaV+lambdaL, 1e-20);
}
PBR_VEC3 pbrDiffuse(PBR_VEC3 L, PBR_VEC3 N, PBR_VEC3 V, PBR_VEC3 base,
                   float metallic, PBR_VEC3 material) {
    float nl=clamp(dot(N,L),0.0,1.0), nv=pbrViewCosine(dot(N,V));
    if(nl<=0.0) return PBR_VEC3(0.0);
    // The diffuse base sits under a dielectric layer (layer_weight.h).
    PBR_VEC3 value=layerBaseWeight(.08*material.x,PBR_LAYER_NV(nv))*(1.0-metallic)*base*(nl/3.141592653589793);
    if(material.y>0.0) value*=(1.0-material.y*pbrCoatFresnel(nl))*(1.0-material.y*pbrCoatFresnel(nv));
    return value;
}
struct PbrDirectLobes { PBR_VEC3 diffuse,specular; };
PbrDirectLobes pbrDirectLobes(PBR_VEC3 L, PBR_VEC3 N, PBR_VEC3 V, PBR_VEC3 base,
                  float roughness, float metallic, PBR_VEC3 material, PBR_VEC3 energy) {
    float nl = clamp(dot(N,L), 0.0, 1.0);
    float nv = pbrViewCosine(dot(N,V));
    PbrDirectLobes result;
    result.diffuse=result.specular=PBR_VEC3(0.0);
    if (nl <= 0.0) return result;
    PBR_VEC3 H = pbrHalfVector(V,L);
    float nh = clamp(dot(N,H), 0.0, 1.0);
    float vh = clamp(dot(V,H), 0.0, 1.0);
    float alpha = roughness*roughness;
    PBR_VEC3 f0 = mix(PBR_VEC3(.08*material.x), base, metallic);
    PBR_VEC3 F = pbrFresnel(f0, vh);
    // The diffuse base sits under the dielectric layer: 1 - F(n.v), not
    // 1 - F(v.h) (layer_weight.h).
    result.diffuse = layerBaseWeight(.08*material.x,PBR_LAYER_NV(nv))*(1.0-metallic)*base/3.141592653589793;
    result.specular = F*energy*(pbrDistribution(nh,alpha)*pbrVisibility(nv,nl,alpha));
    // Skip the second lobe entirely for uncoated materials. A coat attenuates
    // the underlying layer on both the incoming and outgoing path.
    if (material.y > 0.0) {
        float coatAlpha = material.z*material.z;
        float transmission = (1.0-material.y*pbrCoatFresnel(nl))
                           * (1.0-material.y*pbrCoatFresnel(nv));
        float coat = material.y*pbrCoatFresnel(vh)
                   * pbrDistribution(nh,coatAlpha)*pbrVisibility(nv,nl,coatAlpha);
        result.diffuse *= transmission;
        result.specular = result.specular*transmission + PBR_VEC3(coat);
    }
    result.diffuse*=nl; result.specular*=nl;
    return result;
}
PBR_VEC3 pbrDirect(PBR_VEC3 L, PBR_VEC3 N, PBR_VEC3 V, PBR_VEC3 base,
                  float roughness, float metallic, PBR_VEC3 material, PBR_VEC3 energy) {
    PbrDirectLobes result=pbrDirectLobes(L,N,V,base,roughness,metallic,material,energy);
    return result.diffuse+result.specular;
}
// Filter unresolved normal variation into alpha squared, rather than clipping
// highlights. Derivatives are evaluated by the backend before divergent lights.
float pbrFilteredRoughness(float roughness, float normalVariance) {
    float alpha = roughness*roughness;
    return sqrt(sqrt(clamp(alpha*alpha + min(2.0*normalVariance, .18), 0.00000256, 1.0)));
}
#undef PBR_VEC3
#endif
