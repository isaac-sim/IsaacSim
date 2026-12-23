// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#ifndef OVR_VISIBILITY_WORK_H
#define OVR_VISIBILITY_WORK_H
// Appended to the visibility buffer, one record per existing visibility slot.
// Words 0..2: VkDispatchIndirectCommand; 3: reserved; 4..5: pixel origin;
// 6..7: pixel extent. Words 8..31 are optional low/high uint32 diagnostic
// counter pairs; normal rendering never writes them.
#define OVR_SHADOW_SAMPLE_COUNTERS 12u
#define OVR_SHADOW_SAMPLE_COUNTER_OFFSET 8u
#define OVR_VISIBILITY_WORK_WORDS 32u
#endif
