// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once

// Legacy include location for the renderer's scene payloads. No graphics API
// objects, GL calls, or exported OVRTX types are defined here.
#include "udim_layout.h"

typedef struct {
    const unsigned char* pixels;
    int width;
    int height;
    int is_srgb;
    const unsigned char* mips;
    int mip_levels;
    int layers;
    GpuUdimLayout udim;
    // Sparse sets have consecutive base images followed by a 10x32 RGBA8
    // indirection image in the same immutable storage. No dense layer stride.
    const unsigned char* udim_lookup;
} GpuTextureData;

typedef struct {
    float base_color[4];
    float emissive_color[4];
    float metallic;
    float roughness;
    float opacity;
    float ior;
    float occlusion;
    float clearcoat;
    float clearcoat_roughness;
    float normal_scale;
    int tex_indices[8];
    int use_vertex_color;
    float udim_scale_u;
    float udim_scale_v;
    int v_flip;
    float opacity_threshold;
    int opacity_texture_channel;
    int roughness_texture_channel;
    int metallic_texture_channel;
    float mdl_uv_transform[4];
    float transmission_color[4];
    float transmission_weight;
    float transmission_ior;
    /* OmniPBR's metallic_texture_influence k as the metallic map's scale (k) and bias (constant *
     * (1 - k)): metallic = bias + map * scale. Zero scale: the map alone. */
    float metallic_tex_scale, metallic_tex_bias;
    int use_specular_workflow;
    float _pad_f, _pad_g, _pad_h;
    float specular_color[4];
    float roughness_tex_scale;
    float roughness_tex_bias;
    /* Cubic (box) projection of UV set zero from the vertex position, for MDL
     * materials authored with project_uvw (OmniPBR base::coordinate_projection
     * cubic): 0 none, 1 object space, 2 world space (approximated in object
     * space: vertex buffers are shared between instances). */
    float uv_projection;
    float _pad_j;
    GpuUdimLayout udim[8];
    /* Texture coordinate wrapping of the material's textures, from its diffuse
     * (else first) UsdUVTexture: S | T << 2, each 0 repeat, 1 clamp, 2 mirror,
     * 3 black. Zero repeats, as the material sampler does. */
    int uv_wrap;
    /* Authored texture coordinate transform (UsdTransform2d) of collections
     * without material records, as rows of a 2x3 matrix applied to authored UVs
     * before the operations above, when uv_affine_set is nonzero. */
    int uv_affine_set;
    float uv_affine[6];
} GpuMaterialParams;

typedef struct {
    float position[3];
    float intensity;
    float normal[3];
    int kind;
    float u_axis[3];
    int normalize;
    float v_axis[3];
    float angle_deg;
    float color[3];
    float _pad;
} GpuLight;
