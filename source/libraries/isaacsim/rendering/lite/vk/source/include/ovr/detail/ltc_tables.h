// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <array>
namespace ovr::detail {
// Matrix coefficients followed by amplitude/Fresnel coefficients, 64x64 each.
using LtcTables = std::array<std::array<float, 4>, 8192>;
const LtcTables &ltcTables();
} // namespace ovr::detail
