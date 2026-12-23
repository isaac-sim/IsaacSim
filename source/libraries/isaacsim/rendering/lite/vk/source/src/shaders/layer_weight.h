// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#ifndef OVR_LAYER_WEIGHT_H
#define OVR_LAYER_WEIGHT_H
// Shared GLSL/MSL weight of a diffuse base under a dielectric specular layer.
//
// The RTX reference (UsdPreviewSurface through MDL) darkens a rough dielectric
// floor toward grazing view; the game-engine form 1 - F(v.h) does not, and left
// such floors about twice as bright as the reference at n.v = 0.1. The weight
// here is 1 - F(n.v), Schlick with the same f90 rule as pbrFresnel (zero
// reflectance has no grazing lobe), for every diffuse term: direct, area,
// dome and far-field light.
//
// MDL's fresnel_layer weights the base by 1 - max(F(n.v), F(n.l)) (MDL SDK
// libbsdf.cpp, curve_layer_evaluate). Including the light-side term, for lights
// and as a hemisphere average for the dome, matched the reference worse on the
// usd-render-harness fixtures: on 22 sun- and dome-lit fixtures at the fast tier
// it passed 9 against 11 for the view side alone, with higher outlier shares on
// all but one (grazing_planes) and a darker mean bias.
// A shader may evaluate the weight with another view cosine than the one its
// BRDF uses (mesh.frag: the interpolated normal's, not the normal map's).
#ifndef PBR_LAYER_NV
#define PBR_LAYER_NV(nv) (nv)
#endif
// The dielectric layer's grazing reflectance; a shader may define PBR_LAYER_F90 first (mesh.frag:
// MDL's OmniPBR).
#ifndef PBR_LAYER_F90
#define PBR_LAYER_F90(f0) clamp(50.0 * (f0), 0.0, 1.0)
#endif
float layerFresnel(float f0, float cosine) {
    float f90 = PBR_LAYER_F90(f0);
    float m = 1.0-clamp(cosine, 0.0, 1.0);
    float m2 = m*m;
    return f0 + (f90-f0)*m2*m2*m;
}
float layerBaseWeight(float f0, float nv) {
    return 1.0-layerFresnel(f0, nv);
}
#endif
