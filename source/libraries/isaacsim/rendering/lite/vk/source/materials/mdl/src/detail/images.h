// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include "surface_plan.h"
#include <span>

namespace ovr::mdl::detail {
struct Dependencies;
// Decode referenced images into the SDK's existing image storage. All workers
// finish before returning; no image or material state is retained here.
// FastDiffuse walks only planned color/opacity dependencies, including shared
// temporaries and class arguments; other profile resources remain lazy.
void loadReferencedTexturePixels(mi::neuraylib::ITransaction *,
                                 const mi::neuraylib::ICompiled_material *,
                                 MaterialProfile = MaterialProfile::GeneralRaster);
// Collect and deduplicate images across materials before launching a bounded
// worker group. Materials and transaction must remain valid until this call returns.
void loadReferencedTexturePixels(
    mi::neuraylib::ITransaction *,
    std::span<const mi::neuraylib::ICompiled_material *const>,
    MaterialProfile = MaterialProfile::GeneralRaster,
    const Dependencies * = nullptr, uint32_t maxImageDimension = 0);
} // namespace ovr::mdl::detail
