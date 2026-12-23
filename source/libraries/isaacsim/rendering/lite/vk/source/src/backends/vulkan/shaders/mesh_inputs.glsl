// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// Forward mesh interface shared by complete and provisional color shading.
layout(location=0) in vec3 vertexColor;
layout(location=1) in vec3 worldPosition;
layout(location=2) in vec3 worldNormal;
layout(location=3) flat in vec4 surface;
layout(location=4) flat in vec4 emission;
layout(location=5) in vec2 texcoord;
layout(location=6) flat in ivec4 textureIndices;
layout(location=7) flat in vec4 textureParams;
layout(location=8) flat in float materialOcclusion;
layout(location=9) flat in int occlusionTexture;
layout(location=10) flat in int emissiveTexture;
layout(location=11) flat in vec3 opacityParams;
layout(location=12) flat in ivec2 opacityMap;
layout(location=12,component=3) flat in int rasterReflection;
layout(location=13) flat in vec4 pbr;
layout(location=14) flat in float normalMipVariance;
layout(location=15) in vec3 derivativePosition;
