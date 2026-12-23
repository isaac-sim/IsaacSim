// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

vec3 shadingF0=vec3(-1.0),shadingF90=vec3(-1.0);
float shadingLayerF0=-1.0,shadingLayerF90=-1.0;
#define PBR_F90(f0) (shadingF90.x>=0.0 && all(lessThan(abs((f0)-shadingF0),vec3(1e-6)))?shadingF90:clamp(50.0*(f0),0.0*(f0),0.0*(f0)+1.0))
#define PBR_LAYER_F90(f0) (shadingLayerF90>=0.0 && abs((f0)-shadingLayerF0)<1e-6?shadingLayerF90:clamp(50.0*(f0),0.0,1.0))
// The diffuse layer weight follows the interpolated surface normal: with the
// normal map's, bumps tilted away from a grazing view darkened far more than
// the reference (core/materials/normal_map). Set before lighting; negative
// keeps the BRDF's own cosine.
float layerViewCosine=-1.0;
#define PBR_LAYER_NV(nv) (layerViewCosine>=0.0?layerViewCosine:(nv))
