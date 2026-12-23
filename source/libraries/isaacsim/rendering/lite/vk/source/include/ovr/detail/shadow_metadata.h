// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#ifndef OVR_SHADOW_METADATA_H
#define OVR_SHADOW_METADATA_H
// Keep atlas coordinates, allocation and reuse masks on the same layout.
// The fixed view capacity is independent of the depth-map resolution.
#define OVR_SHADOW_ATLAS_SIDE 4096u
#define OVR_SHADOW_ATLAS_GRID 16u
// Internal CPU/shader contract in LightRecord::axisV.w. Eight low bits hold
// the view count (a four-origin rectangle needs 24), the rest tile resolution.
// The packed value remains exactly representable as a float at all atlas tiers.
#define OVR_SHADOW_VIEW_BITS 8u
#define OVR_SHADOW_VIEW_MASK 255u
// Local light (perspective) shadow views skip casters narrower than the sun cascades' minimum
// (OVR_SHADOW_MIN_CASTER_TEXELS) divided by this: their tiles are small cube faces (256 texels with 42 shadowed
// rect lights), where 32 texels is an eighth of the face and a whole robot or rack falls below it.
#define OVR_SHADOW_LOCAL_CASTER_DIVISOR 16.0
#endif
