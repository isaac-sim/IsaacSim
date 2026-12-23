// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <ovr/geometry_regional_lod.h>

namespace ovr::geometry::detail {
// Add omitted vertex displacement to Aggregate's approximate simplification
// error, using immutable fine/replacement snapshots. Run once, before building
// the spatial forest. Geometry and GPU record layouts stay unchanged.
// Cancellation may leave partially updated metadata; discard the result.
bool accountRegionalDisplacement(RegionalLod &, std::span<const Vertex>,
                                 std::stop_token = {});
} // namespace ovr::geometry::detail
