// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <ovr/half.h>
namespace ovr::materials {
using ovr::half;
// Scene reader owns the format sidecar; called under its existing scene mutex.
bool isMdlTexture(int index);
bool isMdlMaterial(int index);
} // namespace ovr::materials
