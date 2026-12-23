// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#ifndef OVR_SHADOW_REUSE_LAYOUT_H
#define OVR_SHADOW_REUSE_LAYOUT_H
#include "../../include/ovr/detail/shadow_metadata.h"
// Opt-in diagnostics append this layout to the ordinary visibility buffer.
// Offsets and sizes are uint32 words; every counter is a low/high word pair.
#define OVR_SHADOW_REUSE_HEADER_WORDS 64u
#define OVR_SHADOW_REUSE_ATLAS_SIDE OVR_SHADOW_ATLAS_SIDE
#define OVR_SHADOW_REUSE_BLOCK_SIDE 8u
#define OVR_SHADOW_REUSE_BLOCK_COLUMNS \
    (OVR_SHADOW_REUSE_ATLAS_SIDE / OVR_SHADOW_REUSE_BLOCK_SIDE)
#define OVR_SHADOW_REUSE_MASK_WORDS \
    (OVR_SHADOW_REUSE_BLOCK_COLUMNS * OVR_SHADOW_REUSE_BLOCK_COLUMNS)
#define OVR_SHADOW_REUSE_MASK_OFFSET OVR_SHADOW_REUSE_HEADER_WORDS
#define OVR_SHADOW_REUSE_RECEIVER_OFFSET \
    (OVR_SHADOW_REUSE_HEADER_WORDS + OVR_SHADOW_REUSE_MASK_WORDS)
// Exact receiver inputs: P.xyzw followed by N.xyz. Diagnostics append an
// eighth word containing the per-pixel equality flag; tile reuse omits it.
#define OVR_SHADOW_REUSE_RECEIVER_DATA_WORDS 7u
#define OVR_SHADOW_REUSE_RECEIVER_WORDS 8u
#define OVR_SHADOW_REUSE_PARAMETER_BYTES 96u
#define OVR_SHADOW_REUSE_COUNTERS 12u
#define OVR_SHADOW_REUSE_EVALUATIONS 0u
#define OVR_SHADOW_REUSE_ELIGIBLE 1u
#define OVR_SHADOW_REUSE_CERTIFIED 2u
#define OVR_SHADOW_REUSE_DIRTY 3u
#define OVR_SHADOW_REUSE_MISMATCH 4u
#define OVR_SHADOW_REUSE_RAW 5u
#define OVR_SHADOW_REUSE_PCF 6u
#define OVR_SHADOW_REUSE_CERTIFIED_RAW 7u
#define OVR_SHADOW_REUSE_CERTIFIED_PCF 8u
#define OVR_SHADOW_REUSE_CHANGED_TEXELS 9u
#define OVR_SHADOW_REUSE_CHANGED_BLOCKS 10u
#define OVR_SHADOW_REUSE_EQUAL_RECEIVERS 11u
#endif
