// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <ovr/geometry_regional_lod.h>

namespace ovr::geometry {
// One append-only GPU arena can back all six typed metadata descriptors. Each
// section starts at an absolute multiple of its record stride; shader offsets
// are record indices from the common descriptor start, not byte addresses.
struct RegionalUploadLayout {
  enum Section {
    Nodes,
    Groups,
    Clusters,
    Triangles,
    References,
    Positions,
    SourceIndices,
    Count
  };
  struct Span {
    size_t offset{}, bytes{};
  };
  std::array<Span, Count> sections{};
  size_t begin{}, end{};
  uint32_t sourceVertex{}, sourceVertexCount{};
  bool sourceIndices{};
  // Raster pages encode absolute cluster/local-vertex addresses instead of
  // original vertex indices. This also represents immutable derived positions.
  bool packedIndices{};
  // Encode triangle IDs in first-corner indices, reusing those vertices at other
  // corners. Cyclic corner rotation preserves triangle order and winding;
  // source/derived attributes are intact.
  // Requires packedIndices; consumes no additional arena storage.
  bool provokingIndices{};
};
// Plan publication of an intact prepareRegionalLod result without copying it.
// sourceVertex/count describe its original geometry in the shared vertex
// buffer. Capacity is a byte budget (also constrained by the device's
// descriptor limit). Throws length_error on exhaustion/address overflow,
// invalid_argument on an empty result or incompatible source span. Does not
// recursively validate the preparation hierarchy; retain its generation and
// original geometry lifetime.
RegionalUploadLayout planRegionalUpload(const RegionalLod &, size_t begin,
                                        size_t capacity, uint32_t sourceVertex,
                                        uint32_t sourceVertexCount,
                                        bool sourceIndices = false,
                                        bool packedIndices = false,
                                        bool provokingIndices = false);
// Optional immutable uint32 source-index pages use four indices per packed
// triangle word (padding is unused). They support ordinary indexed vertex
// fetching without expanding triangle indices per frame. Moved/derived
// positions are rejected: those need a corresponding vertex representation.
// Fill one bounded, four-byte-aligned staging window. Cursor is relative to
// layout.begin. The returned byte count advances the cursor ONLY after a
// successful upload submission. Retrying a window is safe; no input is mutated.
// Copy the returned bytes to GPU destination layout.begin+cursor, and publish
// the layout's offsets only after every window is submitted in queue order.
// Geometry reset must discard pending layouts and retire readers before reuse.
size_t copyRegionalUpload(const RegionalLod &, const RegionalUploadLayout &,
                          size_t cursor, std::span<std::byte> staging);
} // namespace ovr::geometry
