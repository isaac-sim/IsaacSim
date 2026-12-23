// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#ifndef OVR_LIGHTING_TABLE_LAYOUT_H
#define OVR_LIGHTING_TABLE_LAYOUT_H
#define OVR_LTC_TABLE_VECTORS 8192u
#define OVR_BRDF_TABLE_VECTORS 16384u
#define OVR_ENVIRONMENT_LOBE_GRID 64u
#define OVR_ENVIRONMENT_LOBE_PAIRS 5u
#define OVR_ENVIRONMENT_LOBE_COUNT (OVR_ENVIRONMENT_LOBE_PAIRS * 2u)
#define OVR_ENVIRONMENT_LOBE_BASE                                              \
  (OVR_LTC_TABLE_VECTORS + OVR_BRDF_TABLE_VECTORS)
#define OVR_ENVIRONMENT_LOBE_VECTORS                                           \
  (OVR_ENVIRONMENT_LOBE_GRID * OVR_ENVIRONMENT_LOBE_GRID *                     \
   OVR_ENVIRONMENT_LOBE_PAIRS * 2u)
#define OVR_LIGHTING_TABLE_FLOATS                                              \
  ((OVR_ENVIRONMENT_LOBE_BASE + OVR_ENVIRONMENT_LOBE_VECTORS) * 4u)
#endif
