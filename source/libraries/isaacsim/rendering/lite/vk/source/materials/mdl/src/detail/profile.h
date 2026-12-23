// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <mi/mdl_sdk.h>
#include <string>
#include <vector>
namespace ovr::mdl::detail {
// Diagnostic prefix: an approximated material whose authored cutout opacity
// is a constant 1 must render opaque whatever its distilled opacity says.
inline constexpr const char *kOpaqueAfterApproximation =
    "Approximated MDL material stays opaque (authored cutout opacity 1)";
// Throws for material features the UV-baked PBR profile cannot represent.
// With `approximated`, features the ue4 distillation drops without breaking
// the reflective surface (transmission, volume absorption, displacement) are
// appended there instead of rejecting the material.
void validateProfile(mi::neuraylib::ITransaction *,
                     const mi::neuraylib::ICompiled_material *,
                     std::vector<std::string> *approximated = nullptr,
                     bool scattering = false);
}
