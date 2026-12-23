// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#ifndef OVR_MATERIAL_RECORD_LAYOUT_H
#define OVR_MATERIAL_RECORD_LAYOUT_H

// Shared C++/GLSL schema, in uint32 words unless explicitly marked bytes.
// Resources use image index, width, height and gamma bits. Texture zero is
// invalid within a material; an image index of zero remains valid.
#define OVR_MATERIAL_RESOURCE_WORDS 4u
#define OVR_MATERIAL_INVALID_IMAGE 0xffffffffu
#define OVR_MATERIAL_HEADER_WORDS 8u
#define OVR_MATERIAL_COLOR_OFFSET 4u
#define OVR_MATERIAL_OPACITY_OFFSET 5u
#define OVR_MATERIAL_RESOURCE_BASE 6u
#define OVR_MATERIAL_SURFACE_OFFSET 7u
#define OVR_MATERIAL_PROPERTY_WORDS 8u
#define OVR_MATERIAL_PROPERTY_OFFSET 4u

// Optional packed view of the same argument/resource/instance storage. All
// offsets are absolute words from the start of the arena, not GPU addresses.
#define OVR_MATERIAL_ARENA_VERSION 1u
#define OVR_MATERIAL_ARENA_HEADER_WORDS 8u
#define OVR_MATERIAL_ARENA_SCHEMA 0u
#define OVR_MATERIAL_ARENA_ARGUMENTS 1u
#define OVR_MATERIAL_ARENA_RESOURCES 2u
#define OVR_MATERIAL_ARENA_INSTANCES 3u
#define OVR_MATERIAL_ARENA_ARGUMENT_WORDS 4u
#define OVR_MATERIAL_ARENA_RESOURCE_COUNT 5u
#define OVR_MATERIAL_ARENA_INSTANCE_COUNT 6u
#define OVR_MATERIAL_ARENA_FLAGS 7u
#define OVR_MATERIAL_ARENA_COMMON 1u
#define OVR_MATERIAL_INSTANCE_WORDS 6u
#define OVR_MATERIAL_INSTANCE_FALLBACK 0u
#define OVR_MATERIAL_INSTANCE_DIFFUSE 1u
#define OVR_MATERIAL_INSTANCE_RASTER 2u

#define OVR_COMMON_UV_STEPS 4u
#define OVR_COMMON_UV_AXIS_WORDS 6u
#define OVR_COMMON_LOOKUP_U 8u
#define OVR_COMMON_LOOKUP_V 14u
#define OVR_COMMON_LOOKUP_WORDS 20u
// Lookup word 3 contains flags. Affine lookups append two padded float3 rows
// after the legacy payload; ordinary lookups remain byte-for-byte unchanged.
#define OVR_COMMON_LOOKUP_AFFINE 1u
#define OVR_COMMON_LOOKUP_NATIVE 2u
#define OVR_COMMON_LOOKUP_TILED 4u
#define OVR_COMMON_LOOKUP_TILE_FLIP_V 8u
// The renderer publishes sampler descriptors after the resident images.
// Resource zero stays invalid; its width word carries this table base on GPU.
#define OVR_MATERIAL_NATIVE_SAMPLER_BASE 1u
#define OVR_MATERIAL_NATIVE_SAMPLERS 16u
#define OVR_COMMON_LOOKUP_AFFINE_ROWS 20u
#define OVR_COMMON_LOOKUP_AFFINE_WORDS 8u
#define OVR_COMMON_UV_MULTIPLY 0u
#define OVR_COMMON_UV_ADD 1u
#define OVR_COMMON_UV_SUBTRACT 2u
#define OVR_COMMON_UV_REVERSE_SUBTRACT 3u
#define OVR_COMMON_UV_DIVIDE 4u

#define OVR_COMMON_COLOR_TINT 0u
#define OVR_COMMON_COLOR_MASK 1u
#define OVR_COMMON_COLOR_PALETTE 2u
#define OVR_COMMON_COLOR_CONSTANT 3u
#define OVR_COMMON_COLOR_SCALE_BIAS 4u
#define OVR_COMMON_COLOR_CLAMP 1u
#define OVR_COMMON_NORMAL_RECONSTRUCTED 0u
#define OVR_COMMON_NORMAL_CONSTANT 1u
#define OVR_COMMON_NORMAL_RGB 2u
#define OVR_COMMON_NORMAL_MOMENTS 3u
#define OVR_COMMON_SCALAR_TEXTURE 0u
#define OVR_COMMON_SCALAR_RANGE 1u
#define OVR_COMMON_SCALAR_PREDICATE 2u
#define OVR_COMMON_SCALAR_CONSTANT 3u
#define OVR_COMMON_CLAMP_INPUT 1u
#define OVR_COMMON_CLAMP_OUTPUT 2u
#define OVR_COMMON_SQUARE 4u
#define OVR_COMMON_SUBTRACT_INPUT 8u
#define OVR_COMMON_LESS 17u
#define OVR_COMMON_LESS_EQUAL 18u
#define OVR_COMMON_GREATER 19u
#define OVR_COMMON_GREATER_EQUAL 20u
#define OVR_COMMON_EQUAL 21u
#define OVR_COMMON_NOT_EQUAL 22u

#define OVR_MATERIAL_NORMAL 0u
#define OVR_MATERIAL_ROUGHNESS 1u
#define OVR_MATERIAL_METALLIC 2u
#define OVR_MATERIAL_EMISSION 3u
#define OVR_MATERIAL_SPECULAR 4u
#define OVR_MATERIAL_COAT 5u
#define OVR_MATERIAL_COAT_ROUGHNESS 6u
#endif
