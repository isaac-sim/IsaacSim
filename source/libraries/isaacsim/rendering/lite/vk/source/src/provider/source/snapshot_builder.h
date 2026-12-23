// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
// Assemble a complete read without repeatedly relocating each prim's columns.
#pragma once
#include "attribute_snapshot.h"
#include <limits>
#include <unordered_map>

namespace ovr::source {
// Destinations are stable, initially empty prim nodes. Names borrow the read's
// token/name dictionary until finish(); payloads are owned before group release.
// Range reads keep their ordinary incremental insertion and ambiguity handling.
class SnapshotBuilder {
    static constexpr size_t none = std::numeric_limits<size_t>::max();
    struct Record {
        std::string_view name;
        PulledColumn value;
        size_t previous;
    };
    struct Prim {
        PulledColumns* destination;
        size_t tail = none;
        size_t count = 0;
    };
    // A complete industrial scene can emit millions of rows. Bounded blocks
    // avoid moving every previous payload whenever one monolithic vector grows.
    // Indices remain stable across blocks and preserve equal-ordinal ordering.
    static constexpr size_t block_size = 4096;
    std::vector<std::vector<Record>> records_;
    size_t record_count_ = 0;
    Record& record(size_t row) { return records_[row / block_size][row % block_size]; }

    std::vector<Prim> prims_;
    std::unordered_map<PulledColumns*, size_t> destinations_;
public:
    // Bind once per resolved path, including dictionaries with aliased names.
    size_t bind(PulledColumns& destination) {
        const auto [entry, added] = destinations_.try_emplace(&destination, prims_.size());
        if (added) prims_.push_back({&destination});
        return entry->second;
    }
    void append(size_t prim_index, std::string_view name, PulledColumn value) {
        auto& prim = prims_.at(prim_index);
        if (record_count_ % block_size == 0) {
            records_.emplace_back();
            records_.back().reserve(block_size);
        }
        records_.back().push_back({name, std::move(value), prim.tail});
        prim.tail = record_count_++;
        ++prim.count;
    }
    void finish() {
        std::vector<size_t> order;
        for (const auto& prim : prims_) {
            auto* destination = prim.destination;
            if (!destination->empty())
                throw std::logic_error("Snapshot builder requires empty destinations");
            order.clear();
            order.reserve(prim.count);
            for (size_t row = prim.tail; row != none; row = record(row).previous)
                order.push_back(row);
            std::sort(order.begin(), order.end(), [&](size_t a, size_t b) {
                const auto& left = record(a);
                const auto& right = record(b);
                if (left.name != right.name) return left.name < right.name;
                return a < b; // Preserve arrival precedence at an equal ordinal.
            });
            auto& columns = destination->columns_;
            columns.reserve(order.size());
            for (size_t row : order) {
                auto& record = this->record(row);
                if (columns.empty() || columns.back().first != record.name) {
                    columns.emplace_back(record.name, std::move(record.value));
                } else if (columns.back().second.ordinal <= record.value.ordinal) {
                    columns.back().second = std::move(record.value);
                }
            }
        }
        records_.clear();
        record_count_ = 0;
        prims_.clear();
        destinations_.clear();
    }
};
} // namespace ovr::source
