// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
// Shared CPU/GLSL diagnostic layout. Entries 0..8 partition output texels.
#ifndef OVR_SKY_VISIBILITY_STATISTICS_H
#define OVR_SKY_VISIBILITY_STATISTICS_H
#define OVR_SKY_BACKGROUND 0
#define OVR_SKY_SETTLED 1
#define OVR_SKY_REUSED_CASTER 2
#define OVR_SKY_REUSED_CAMERA 3
#define OVR_SKY_MISS_NO_HISTORY 4
#define OVR_SKY_MISS_RESEED 5
#define OVR_SKY_MISS_REPROJECT 6
#define OVR_SKY_FRESH_CHANGED 7
#define OVR_SKY_FRESH_MATCHED 8
#define OVR_SKY_RAYS 9
#define OVR_SKY_STATISTICS_COUNT 10
#endif
