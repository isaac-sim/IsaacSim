// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// Full-precision, frame-local material values. Geometry and derivatives remain
// reconstructible from the identity buffer; no persistent material bake.
struct SurfaceMaterial {
    vec4 baseAlpha,normalRoughness,pbrMetallic,emissionAo;
};
layout(set=5,binding=7,std430) buffer SurfaceMaterials {
    mat4 preparedCamera;
    uvec4 preparedExtentGeometry; // width, height, vertex count, split streams
    SurfaceMaterial preparedMaterials[];
};
