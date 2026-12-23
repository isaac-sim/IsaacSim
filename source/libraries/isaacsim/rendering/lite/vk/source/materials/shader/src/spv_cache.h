// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <cstdint>
#include <optional>
#include <ovr/shader/compiler.h>
#include <span>
#include <string_view>
#include <vector>

namespace ovr::shader::detail {
// An optional, content-addressed cache of final validated SPIR-V. Cache I/O
// errors are misses; shader compilation never depends on writable storage.
std::optional<std::vector<uint32_t>>
loadSpirv(std::string_view source, Stage stage,
          std::span<const IncludeSource> includes,
          std::string_view sourceName) noexcept;
void saveSpirv(std::string_view source, Stage stage,
               std::span<const IncludeSource> includes,
               std::string_view sourceName,
               std::span<const uint32_t> words) noexcept;
} // namespace ovr::shader::detail
