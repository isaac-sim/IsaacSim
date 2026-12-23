// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <span>
#include <vector>

namespace ovr::provider::collection {
// Exact inputs into rigid mesh triangulation. Keys borrow one immutable,
// complete snapshot and must be discarded before that snapshot changes.
// Live read allocations and deformed points cannot use this identity.
struct GeometryInputKey {
    struct Range {
        const uint8_t* data{};
        size_t size{};
        static Range from(std::span<const uint8_t> bytes) {
            return {bytes.empty() ? nullptr : bytes.data(), bytes.size()};
        }
        bool operator==(const Range&) const = default;
    };
    // Points, face counts, face indices, normals, chosen UVs, UV indices.
    std::array<Range, 6> attributes;
    // Ordered material-subset face lists. Materials and logical subset paths
    // are resolved independently for each placement; only partitioning is shared.
    std::vector<Range> partitions;
    bool flat_normals{}; // MeshConversionInput::flat_normals
    bool operator==(const GeometryInputKey&) const = default;
};

struct GeometryInputHash {
    size_t operator()(const GeometryInputKey& input) const {
        size_t hash = 0;
        const auto mix = [&](size_t value) {
            hash ^= value + size_t(0x9e3779b9) + (hash << 6) + (hash >> 2);
        };
        const auto range = [&](const GeometryInputKey::Range& value) {
            mix(std::hash<const uint8_t*>{}(value.data));
            mix(value.size);
        };
        for (const auto& value : input.attributes) range(value);
        mix(input.partitions.size() * 2 + size_t(input.flat_normals));
        for (const auto& value : input.partitions) range(value);
        return hash;
    }
};
} // namespace ovr::provider::collection
