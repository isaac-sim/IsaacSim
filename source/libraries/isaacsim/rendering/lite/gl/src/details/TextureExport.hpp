// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "LiteGl.h"

#include <isaacsim/rendering/presentation/DmaBufImage.hpp>

#include <memory>

// Select native export before rendering on the owning GL thread.
void setTextureExport(LiteGlRenderer* renderer, bool enabled);

// Called only on the owning GL thread after a successful render.
std::shared_ptr<const isaacsim::rendering::presentation::DmaBufImage> exportNativeTexture(LiteGlRenderer* renderer);
