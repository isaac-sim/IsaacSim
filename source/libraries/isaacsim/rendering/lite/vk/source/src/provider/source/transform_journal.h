// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <span>
#include <type_traits>

namespace ovr::source {
// Producer transform journal, format version 1, as written by Isaac Sim's
// OVPhysX participant (isaacsim/common/ovstage/TransformJournal.hpp). One
// byte-array attribute on one prim carries every world pose the producer
// published at `ordinal`, keyed by public path identity. The layout below must
// stay byte-identical to that header; the static assertions pin it.
//
// The journal certifies only the producer's own authoritative world writes at
// `ordinal`. It is not a change stream for other writers: consumers must still
// prove that the remainder of their window carries no other relevant change.
inline constexpr char kTransformJournalPrimPath[] = "/_IsaacSimTransformJournal";
inline constexpr char kTransformJournalAttribute[] = "omni:isaac:transformJournal";
inline constexpr uint64_t kTransformJournalMagic = 0x4A4E525458465349ULL; // "ISFXTRNJ"
inline constexpr uint64_t kTransformJournalVersion = 1;

struct TransformJournalHeader {
    uint64_t magic{};
    uint64_t version{};
    uint64_t generation{};
    uint64_t baseOrdinal{};
    uint64_t ordinal{};
    uint64_t entryCount{};
};
struct TransformJournalEntry {
    uint64_t primPath{};
    double worldMatrix[16]{}; // Row-major, USD row-vector convention.
};
static_assert(std::is_trivially_copyable_v<TransformJournalHeader>);
static_assert(std::is_trivially_copyable_v<TransformJournalEntry>);
static_assert(sizeof(TransformJournalHeader) == 48);
static_assert(sizeof(TransformJournalEntry) == 136);
static_assert(offsetof(TransformJournalEntry, worldMatrix) == 8);

// Borrowed, validated view of one serialized journal. Entries are read with
// memcpy because the payload carries no alignment guarantee.
class TransformJournalView {
public:
    // Returns false for any malformed payload; never reads past `bytes`.
    bool parse(std::span<const uint8_t> bytes) {
        bytes_ = {};
        header_ = {};
        if (bytes.size() < sizeof(TransformJournalHeader)) return false;
        TransformJournalHeader header;
        std::memcpy(&header, bytes.data(), sizeof(header));
        if (header.magic != kTransformJournalMagic || header.version != kTransformJournalVersion ||
            header.baseOrdinal >= header.ordinal || header.entryCount == 0 ||
            header.entryCount > (std::numeric_limits<size_t>::max() - sizeof(header)) / sizeof(TransformJournalEntry) ||
            bytes.size() != sizeof(header) + header.entryCount * sizeof(TransformJournalEntry))
            return false;
        header_ = header;
        bytes_ = bytes;
        return true;
    }
    const TransformJournalHeader& header() const { return header_; }
    size_t size() const { return static_cast<size_t>(header_.entryCount); }
    uint64_t path(size_t index) const {
        uint64_t value;
        std::memcpy(&value, entry(index), sizeof(value));
        return value;
    }
    // Copies one finite world matrix; false for a non-finite payload.
    bool world(size_t index, double (&out)[16]) const {
        std::memcpy(out, entry(index) + offsetof(TransformJournalEntry, worldMatrix), sizeof(out));
        for (double value : out)
            if (!std::isfinite(value)) return false;
        return true;
    }
private:
    const uint8_t* entry(size_t index) const {
        return bytes_.data() + sizeof(TransformJournalHeader) + index * sizeof(TransformJournalEntry);
    }
    std::span<const uint8_t> bytes_;
    TransformJournalHeader header_{};
};
} // namespace ovr::source
