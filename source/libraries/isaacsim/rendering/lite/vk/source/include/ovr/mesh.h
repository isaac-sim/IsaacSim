// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <bit>
#include <cstring>
#include <limits>
#include <ovr/scene.h>
#include <stdexcept>
#include <vector>

namespace ovr {
namespace detail {
template<bool WideHash>
inline size_t compactMeshRange(std::span<Vertex> vertices,
                               std::span<uint32_t> indices, size_t first,
                               size_t count) {
  static_assert(sizeof(Vertex) == 44);
  if (first > vertices.size() || count > vertices.size() - first ||
      vertices.size() > UINT32_MAX)
    throw std::invalid_argument("Invalid mesh vertex range");
  for (uint32_t index : indices)
    if (index < first || index >= first + count)
      throw std::invalid_argument("Index outside compacted mesh");
  if (!count)
    return 0;
  if (count > std::numeric_limits<size_t>::max() / 4)
    throw std::invalid_argument("Mesh too large for vertex table");
  const size_t capacity = std::bit_ceil(count * 2);
  std::vector<uint32_t> table(capacity), remap(count);
  size_t unique = 0;
  for (size_t i = 0; i < count; ++i) {
    const Vertex vertex = vertices[first + i];
    uint64_t hash = 14695981039346656037ull;
    if constexpr (WideHash) {
      // Bounded copies permit unaligned input and avoid aliasing float storage.
      // The final four bytes remain a separate word; never read past Vertex.
      std::array<uint64_t, 5> words;
      uint32_t tail;
      constexpr size_t prefixBytes = 5 * sizeof(uint64_t);
      std::memcpy(words.data(), &vertex, prefixBytes);
      std::memcpy(&tail, reinterpret_cast<const char*>(&vertex) + prefixBytes,
                  sizeof(tail));
      for (uint64_t word : words) {
        hash ^= word;
        hash *= 1099511628211ull;
      }
      hash ^= tail;
      hash *= 1099511628211ull;
    } else {
      const auto words = std::bit_cast<std::array<uint32_t, 11>>(vertex);
      for (uint32_t word : words) {
        hash ^= word;
        hash *= 1099511628211ull;
      }
    }
    // Mix high bits into low bits before masking the power-of-two table.
    hash ^= hash >> 32;
    size_t slot = size_t(hash) & (capacity - 1);
    while (table[slot] && std::memcmp(&vertices[table[slot] - 1], &vertex,
                                      sizeof(Vertex)) != 0)
      slot = (slot + 1) & (capacity - 1);
    if (!table[slot]) {
      uint32_t index = uint32_t(first + unique++);
      vertices[index] = vertex;
      table[slot] = index + 1;
    }
    remap[i] = table[slot] - 1;
  }
  for (uint32_t &index : indices)
    index = remap[index - first];
  return count - unique;
}

} // namespace detail

// Compact one fixed range without resizing storage. Disjoint ranges and index
// spans may run concurrently. Exact equality preserves every attribute seam.
// Hash choice changes only table placement, not first-occurrence vertex order.
inline size_t compactMeshRange(std::span<Vertex> vertices,
                               std::span<uint32_t> indices, size_t first,
                               size_t count, bool wideHash = true) {
  return wideHash ? detail::compactMeshRange<true>(vertices, indices, first, count)
                  : detail::compactMeshRange<false>(vertices, indices, first, count);
}

// Compact the final mesh and discard its now-unused tail.
inline size_t compactMeshTail(std::vector<Vertex> &vertices,
                              std::span<uint32_t> indices, size_t first) {
  if (first > vertices.size())
    throw std::invalid_argument("Invalid mesh vertex range");
  const size_t removed = compactMeshRange(vertices, indices, first,
                                           vertices.size() - first);
  vertices.resize(vertices.size() - removed);
  return removed;
}
} // namespace ovr
