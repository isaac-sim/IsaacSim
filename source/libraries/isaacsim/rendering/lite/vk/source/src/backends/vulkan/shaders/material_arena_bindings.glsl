// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// Ordinary renderer set one. Metadata consumers need no image declarations.
#ifndef OVR_MATERIAL_ARENA_BINDINGS
#define OVR_MATERIAL_ARENA_BINDINGS
#include "../../../../include/ovr/detail/material_record_layout.h"
layout(set=1,binding=0,std430) readonly buffer CommonMaterialArena {uint commonMaterialArena[];};
uint ovrMaterialArenaWord(uint at) {return commonMaterialArena[at];}
#include "../../../shaders/material_arena.glsl"
#endif
