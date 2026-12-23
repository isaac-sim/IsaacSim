// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <cstdint>
#include <span>
#include <string_view>

namespace ovr::detail {
std::string_view materialShaderLabel(std::span<const uint32_t> source);
// Ordinary bytecode has fixed-record evaluation removed at build time. Common
// pipelines select its enabled counterpart before creating a module. Forward
// blending may share base-color/emission decoding without changing opaque passes.
std::span<const uint32_t>
commonMaterialShader(std::span<const uint32_t> source, bool forwardBlend = false);
// Final-color resolve companion, preserving the selected material evaluator.
// Empty means this single-pixel capture/cache variant has no MSAA contract.
// cached selects the receiver-dependent shadow companion; uncached modules do
// not declare optional receiver descriptors, even before specialization.
std::span<const uint32_t>
surfaceMultisampleShader(std::span<const uint32_t> source, bool cached = false);
} // namespace ovr::detail
