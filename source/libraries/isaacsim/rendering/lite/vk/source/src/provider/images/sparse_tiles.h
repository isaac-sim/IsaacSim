// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "rgba8.h"
#include <functional>
#include <string>

namespace ovr::images {
struct TileSource {
    uint32_t u{}, v{};
    std::string asset;
};
// Local resolved filenames only. Missing tiles are absent entries, not errors.
// A missing/unreadable directory or unsupported resolver identifier is an error.
// Other resolvers can supply TileSource lists directly to acquireSparseTiles.
std::vector<TileSource> discoverLocalUdimTiles(const std::string& pattern);
struct SparseTile {
    uint32_t u{}, v{};
    std::shared_ptr<const Rgba8Image> image;
};
struct TileAcquisitionMetrics {
    size_t tiles{}, encodedBytes{}, retainedBytes{};
    double readMs{}, decodeMs{};
};
using TileReader = std::function<std::vector<uint8_t>(const std::string&, size_t limit)>;
// The caller selects profile dependencies and available source tiles first.
// Decode one source at a time with the ordinary capped image path. No dense
// layers, generated CPU mip chains, implicit missing-file fallback or GPU state.
// Failure discards the unpublished set; caller-owned prior results stay valid.
std::vector<SparseTile> acquireSparseTiles(std::span<const TileSource> sources,
    const TileReader& read, int cap, size_t encodedTileLimit, size_t retainedLimit,
    TileAcquisitionMetrics* metrics = nullptr);
} // namespace ovr::images
