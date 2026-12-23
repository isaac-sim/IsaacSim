// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include <algorithm>
#include <cstring>
#include <meshoptimizer.h>
#include <optional>
#include <ovr/geometry_regional_upload.h>
#include <ovr/detail/regional_raster_layout.h>
#include <stdexcept>

namespace ovr::geometry {
namespace {
using Layout = RegionalUploadLayout;
constexpr size_t strides[]{sizeof(LodRegionNode),
                           sizeof(LodRegionGroup),
                           sizeof(LodRegionCluster),
                           4,
                           4,
                           sizeof(LodRegionPosition),
                           4};
std::array<std::span<const std::byte>, Layout::Count>
data(const RegionalLod &lod) {
  return {std::as_bytes(std::span(lod.nodes)),
          std::as_bytes(std::span(lod.groups)),
          std::as_bytes(std::span(lod.clusters)),
          std::as_bytes(std::span(lod.triangleWords)),
          std::as_bytes(std::span(lod.vertexReferences)),
          std::as_bytes(std::span(lod.derivedPositions)),
          {}};
}

// Retain triangle order and winding while choosing first corners that maximize
// shared vertex reuse. The packed triangle words themselves are the reorder
// table for provoking vertices; unassigned vertices retain direct local tokens.
// No extra published buffer or per-frame index generation is required.
struct ProvokingCluster {
  std::array<uint32_t, 384> indices{};
  std::array<uint32_t, 96> triangles{};
};
ProvokingCluster provokingCluster(const RegionalLod &lod, const LodRegionCluster &c) {
  if (!c.vertexCount || c.vertexCount > 128 || !c.triangleCount || c.triangleCount > 128 ||
      uint64_t(c.firstTriangleWord) + (uint64_t(c.triangleCount) * 3 + 3) / 4 >
          lod.triangleWords.size())
    throw std::invalid_argument("Invalid regional provoking cluster");
  std::array<uint32_t, 384> input;
  std::array<uint32_t, 256> reorder;
  const uint32_t count = c.triangleCount * 3;
  for (uint32_t i = 0; i < count; ++i) {
    input[i] = (lod.triangleWords[c.firstTriangleWord + i / 4] >> ((i % 4) * 8)) & 255u;
    if (input[i] >= c.vertexCount)
      throw std::invalid_argument("Invalid regional provoking corner");
  }
  ProvokingCluster result;
  meshopt_generateProvokingIndexBuffer(result.indices.data(), reorder.data(),
                                       input.data(), count, c.vertexCount);
  for (uint32_t i = 0; i < count; ++i) {
    const uint32_t index = result.indices[i], local = reorder[index];
    result.triangles[i / 4] |= local << ((i % 4) * 8);
    result.indices[i] = index < c.triangleCount
        ? index : OVR_REGIONAL_PROVOKING_VERTEX_BIT | local;
  }
  return result;
}
} // namespace
RegionalUploadLayout planRegionalUpload(const RegionalLod &lod, size_t begin,
                                        size_t capacity, uint32_t sourceVertex,
                                        uint32_t sourceVertexCount,
                                        bool sourceIndices, bool packedIndices,
                                        bool provokingIndices) {
  if (provokingIndices && !packedIndices)
    throw std::invalid_argument("Provoking regional indices require packed pages");
  if (packedIndices && !sourceIndices)
    throw std::invalid_argument("Packed regional indices require raster pages");
  if (sourceIndices && !packedIndices && !lod.derivedPositions.empty())
    throw std::invalid_argument(
        "Source indices cannot represent moved regional vertices");
  if (lod.triangleWords.size() > SIZE_MAX / 16)
    throw std::length_error("Regional source indices exceed host addressing");
  if (begin % 4 || !sourceVertexCount || !lod.levelCount ||
      lod.levelCount > lod.nodes.size() || lod.groups.empty() ||
      lod.clusters.empty() || lod.triangleWords.empty() ||
      lod.vertexReferences.empty() ||
      uint64_t(sourceVertex) + sourceVertexCount > regionalDerivedVertex)
    throw std::invalid_argument("Invalid regional publication source");
  Layout result;
  result.begin = begin;
  result.sourceVertex = sourceVertex;
  result.sourceVertexCount = sourceVertexCount;
  result.sourceIndices = sourceIndices;
  result.packedIndices = packedIndices;
  result.provokingIndices = provokingIndices;
  auto inputs = data(lod);
  size_t next = begin;
  for (size_t i = 0; i < Layout::Count; ++i) {
    const size_t bytes =
        i == Layout::SourceIndices
            ? (sourceIndices ? lod.triangleWords.size() * 16 : 0)
            : inputs[i].size();
    const size_t padding = (strides[i] - next % strides[i]) % strides[i];
    if (next > capacity || padding > capacity - next ||
        bytes > capacity - next - padding)
      throw std::length_error("Regional publication exceeds arena capacity");
    next += padding;
    const uint64_t first = next / strides[i], count = bytes / strides[i];
    const uint64_t limit = i == Layout::Clusters    ? 0x00ffffffu
                           : i == Layout::Positions ? regionalDerivedVertex
                                                    : uint64_t(UINT32_MAX) + 1;
    if (first >= limit || count > limit - first)
      throw std::length_error("Regional publication exceeds shader addressing");
    result.sections[i] = {next, bytes};
    next += bytes;
  }
  result.end = next;
  return result;
}
size_t copyRegionalUpload(const RegionalLod &lod, const Layout &layout,
                          size_t cursor, std::span<std::byte> staging) {
  if (layout.begin > layout.end || layout.begin % 4 || layout.end % 4 ||
      cursor > layout.end - layout.begin || cursor % 4 || staging.size() < 4 ||
      uint64_t(layout.sourceVertex) + layout.sourceVertexCount >
          regionalDerivedVertex)
    throw std::invalid_argument("Invalid regional staging window");
  const size_t count =
      std::min(staging.size() / 4 * 4, layout.end - layout.begin - cursor);
  if (!count)
    return 0;
  const size_t begin = layout.begin + cursor, end = begin + count;
  size_t copiedEnd = 0, previousSectionEnd = layout.begin;
  const auto inputs = data(lod);
  if (layout.packedIndices && !layout.sourceIndices)
    throw std::invalid_argument("Invalid packed regional index layout");
  if (layout.provokingIndices && !layout.packedIndices)
    throw std::invalid_argument("Invalid provoking regional index layout");
  if (layout.sourceIndices && ((!layout.packedIndices && !lod.derivedPositions.empty()) ||
                               lod.triangleWords.size() > SIZE_MAX / 16))
    throw std::invalid_argument("Invalid regional source-index representation");
  auto relocated = [&](size_t at, uint32_t value, uint64_t base,
                       uint64_t limit) {
    if (at < begin || at >= end)
      return;
    if (uint64_t(value) >= limit || base + value > UINT32_MAX)
      throw std::invalid_argument("Invalid regional relocation address");
    const uint32_t address = uint32_t(base + value);
    std::memcpy(staging.data() + at - begin, &address, 4);
  };
  for (size_t i = 0; i < Layout::Count; ++i) {
    const auto section = layout.sections[i];
    const size_t bytes =
        i == Layout::SourceIndices
            ? (layout.sourceIndices ? lod.triangleWords.size() * 16 : 0)
            : inputs[i].size();
    if (section.bytes != bytes || section.offset % strides[i] ||
        section.offset < previousSectionEnd || section.offset > layout.end ||
        section.bytes > layout.end - section.offset)
      throw std::invalid_argument("Regional publication source changed");
    previousSectionEnd = section.offset + section.bytes;
    const size_t first = std::max(begin, section.offset),
                 last = std::min(end, section.offset + section.bytes);
    if (first >= last)
      continue;
    // Only alignment padding needs zeroing; avoid a redundant full-window
    // write before copying the actual payload.
    std::fill(staging.begin() + copiedEnd, staging.begin() + first - begin,
              std::byte{});
    if (i == Layout::Triangles && layout.provokingIndices) {
      // Keep padding intact; rotate only the real triangle corners. Surface
      // reconstruction then reads exactly the same corner order as raster.
      std::memcpy(staging.data() + first - begin,
                  inputs[i].data() + first - section.offset, last - first);
      const size_t firstWord = (first - section.offset) / 4;
      auto cluster = std::lower_bound(lod.clusters.begin(), lod.clusters.end(), firstWord,
          [](const auto &c, size_t word) {
            return uint64_t(c.firstTriangleWord) + (uint64_t(c.triangleCount) * 3 + 3) / 4 <= word;
          });
      for (; cluster != lod.clusters.end(); ++cluster) {
        const size_t start = section.offset + size_t(cluster->firstTriangleWord) * 4;
        if (start >= last) break;
        const auto packed = provokingCluster(lod, *cluster);
        const size_t from = std::max(first, start);
        const size_t to = std::min(last, start + ((size_t(cluster->triangleCount) * 3 + 3) / 4) * 4);
        std::memcpy(staging.data() + from - begin,
                    reinterpret_cast<const std::byte *>(packed.triangles.data()) + from - start,
                    to - from);
      }
      copiedEnd = last - begin;
      continue;
    }
    if (i == Layout::SourceIndices) {
      std::fill(staging.begin() + first - begin, staging.begin() + last - begin,
                std::byte{});
      if (layout.packedIndices) {
        // Padding is rasterized as degenerate triples. Even those vertices
        // execute the shader, so point them at a valid published reference.
        const uint32_t firstCluster = uint32_t(
            layout.sections[Layout::Clusters].offset / sizeof(LodRegionCluster));
        const uint32_t padding = layout.provokingIndices
            ? (firstCluster << OVR_REGIONAL_PROVOKING_SHIFT) |
                  OVR_REGIONAL_PROVOKING_VERTEX_BIT
            : firstCluster << 7;
        for (size_t at = first; at < last; at += 4)
          std::memcpy(staging.data() + at - begin, &padding, 4);
      }
      const size_t firstWord = (first - section.offset) / 16;
      auto cluster = std::lower_bound(
          lod.clusters.begin(), lod.clusters.end(), firstWord,
          [](const auto &c, size_t word) {
            return uint64_t(c.firstTriangleWord) +
                       (uint64_t(c.triangleCount) * 3 + 3) / 4 <=
                   word;
          });
      for (; cluster != lod.clusters.end(); ++cluster) {
        const auto &c = *cluster;
        const size_t start = section.offset + size_t(c.firstTriangleWord) * 16;
        if (start >= last)
          break;
        if (!c.vertexCount || c.vertexCount > 128 || !c.triangleCount || c.triangleCount > 128 ||
            uint64_t(c.firstTriangleWord) +
                    (uint64_t(c.triangleCount) * 3 + 3) / 4 >
                lod.triangleWords.size() ||
            uint64_t(c.firstVertex) + c.vertexCount >
                lod.vertexReferences.size())
          throw std::invalid_argument("Invalid regional source-index cluster");
        const size_t from = std::max(first, start),
                     to = std::min(last, start + size_t(c.triangleCount) * 12);
        const auto provoking = layout.provokingIndices
            ? std::optional(provokingCluster(lod, c)) : std::nullopt;
        for (size_t at = from; at < to; at += 4) {
          const size_t corner = (at - start) / 4;
          const auto local =
              (lod.triangleWords[c.firstTriangleWord + corner / 4] >>
               ((corner % 4) * 8)) &
              255u;
          if (local >= c.vertexCount)
            throw std::invalid_argument("Invalid regional source-index corner");
          if (layout.packedIndices) {
            const uint32_t absoluteCluster = uint32_t(
                layout.sections[Layout::Clusters].offset / sizeof(LodRegionCluster) +
                size_t(cluster - lod.clusters.begin()));
            const uint32_t encoded = layout.provokingIndices
                ? (absoluteCluster << OVR_REGIONAL_PROVOKING_SHIFT) |
                      provoking->indices[corner]
                : (absoluteCluster << 7) | local;
            std::memcpy(staging.data() + at - begin, &encoded, 4);
          } else {
            relocated(at, lod.vertexReferences[c.firstVertex + local],
                      layout.sourceVertex, layout.sourceVertexCount);
          }
        }
      }
      copiedEnd = last - begin;
      continue;
    }
    std::memcpy(staging.data() + first - begin,
                inputs[i].data() + first - section.offset, last - first);
    copiedEnd = last - begin;
    if (i != Layout::Clusters && i != Layout::References &&
        i != Layout::Positions)
      continue;
    const size_t from = (first - section.offset) / strides[i],
                 to = (last - section.offset + strides[i] - 1) / strides[i];
    for (size_t n = from; n < to; ++n) {
      const size_t at = section.offset + n * strides[i];
      if (i == Layout::Clusters) {
        const auto &c = lod.clusters[n];
        if (layout.packedIndices) {
          const uint64_t rasterFirst =
              layout.sections[Layout::SourceIndices].offset / 4 +
              uint64_t(c.firstTriangleWord) * 4;
          if (rasterFirst > UINT32_MAX)
            throw std::length_error("Packed regional raster addressing limit");
          const size_t word = at + offsetof(LodRegionCluster, reserved0);
          if (word >= begin && word < end) {
            const uint32_t value = uint32_t(rasterFirst);
            std::memcpy(staging.data() + word - begin, &value, 4);
          }
        }
        relocated(at + offsetof(LodRegionCluster, firstVertex), c.firstVertex,
                  layout.sections[Layout::References].offset / 4,
                  lod.vertexReferences.size());
        relocated(at + offsetof(LodRegionCluster, firstTriangleWord),
                  c.firstTriangleWord,
                  layout.sections[Layout::Triangles].offset / 4,
                  lod.triangleWords.size());
      } else if (i == Layout::Positions) {
        relocated(at + offsetof(LodRegionPosition, sourceVertex),
                  lod.derivedPositions[n].sourceVertex, layout.sourceVertex,
                  layout.sourceVertexCount);
      } else {
        const uint32_t ref = lod.vertexReferences[n];
        if (ref & regionalDerivedVertex)
          relocated(at, ref & ~regionalDerivedVertex,
                    regionalDerivedVertex +
                        layout.sections[Layout::Positions].offset /
                            sizeof(LodRegionPosition),
                    lod.derivedPositions.size());
        else
          relocated(at, ref, layout.sourceVertex, layout.sourceVertexCount);
      }
    }
  }
  std::fill(staging.begin() + copiedEnd, staging.begin() + count, std::byte{});
  return count;
}
} // namespace ovr::geometry
