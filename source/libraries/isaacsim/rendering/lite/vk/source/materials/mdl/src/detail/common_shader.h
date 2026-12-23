// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <cstdint>
#include <span>
#include <string>
#include <string_view>

namespace ovr::mdl::detail {
enum class CommonKind { Color, Scalar, Normal };

// Call only with a record produced by packCommon. Numeric values stay in the
// record; UV operation order is structural. Keeping that order in the shader
// avoids a per-lookup interpreter and its driver compilation cost.
std::string commonShaderLayout(CommonKind, std::span<const uint32_t>);
std::string commonShader(CommonKind, std::span<const uint32_t>,
                         std::string_view entryPoint);
std::string_view commonShaderPreamble();
} // namespace ovr::mdl::detail
