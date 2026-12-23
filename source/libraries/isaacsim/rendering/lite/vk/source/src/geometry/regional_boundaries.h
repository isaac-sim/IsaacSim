// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "lod_input.h"
#include <ovr/geometry_regional_lod.h>

namespace ovr::geometry::detail {
// Input is validated and full-record welded. Unknown topology or exhausted
// contour budgets retains strict locks. nullopt means cancellation.
std::optional<std::vector<unsigned char>>
regionalBoundaryLocks(const LodInput &, RegionalLodPolicy,
                      RegionalContourOptions, std::stop_token);
} // namespace ovr::geometry::detail
