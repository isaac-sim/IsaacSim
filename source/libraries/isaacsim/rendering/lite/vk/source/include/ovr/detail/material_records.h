// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace ovr::detail {
// Optional publication metadata for consumers retaining derived material data.
// Words contain the validated, reachable record payloads (including relative
// layout and resource sampling parameters), not absolute arena/resource bases
// or image-table indices. Images are ordered dependencies into the publisher's
// immutable image table. Equality additionally requires those image identities
// and the instance's UV transform. This is a conservative identity, not an
// algebraic canonicalizer: different equivalent expression layouts may differ.
struct CommonMaterialDependencies {
  struct Record {
    uint32_t kind{};
    std::vector<uint32_t> words, images;
    bool operator==(const Record&) const = default;
  };
  std::vector<Record> records;
  std::vector<uint32_t> instances;
};
// Validate fixed common records before publishing them to any GPU backend.
// Mapping entries use the FALLBACK/DIFFUSE/RASTER kinds in the shared layout.
// Fallback entries do not address the argument arena. Images are validated by
// the resource owner; this checks record/lookup bounds and numeric operands.
// Optional dependency output replaces its previous value only on success.
void validateCommonMaterialRecords(std::span<const std::byte> arguments,
                                   std::span<const std::byte> resources,
                                   std::span<const uint32_t> instanceArguments,
                                   std::span<const uint32_t> instanceKinds,
                                   CommonMaterialDependencies* dependencies = nullptr);
} // namespace ovr::detail
