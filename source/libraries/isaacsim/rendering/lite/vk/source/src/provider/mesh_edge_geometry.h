// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <ovr/edges.h>
#include <algorithm>
#include <stdexcept>

namespace ovr::provider {
// Draw ranges and vertex indices address the concatenation of resident chunks.
// Copy only the selected indices; normally its vertices are a view into one
// chunk. Cross-chunk vertex ranges gather only the required contiguous window.
inline geometry::EdgeTopology prepareMeshEdgeTopology(
    std::span<const GeometryChunk> chunks, uint32_t first, uint32_t count, bool weld) {
  const uint64_t begin=first,end=begin+count;
  uint64_t offset=0;
  std::vector<uint32_t> indices;
  for (const auto &chunk:chunks) {
    const auto next=offset+chunk.indices.size();
    if (begin<next && end>offset) {
      const auto lo=std::max(begin,offset)-offset,hi=std::min(end,next)-offset;
      indices.insert(indices.end(),chunk.indices.begin()+lo,chunk.indices.begin()+hi);
    }
    offset=next;
  }
  if (end>offset || indices.size()!=count || count%3)
    throw std::invalid_argument("Invalid resident mesh edge range");
  if (indices.empty()) return {};
  const auto [lo,hi]=std::minmax_element(indices.begin(),indices.end());
  const uint32_t firstVertex=*lo;
  const uint64_t lastVertex=uint64_t(*hi)+1;
  for (auto &index:indices) index-=firstVertex;
  std::span<const Vertex> source;
  std::vector<Vertex> gathered;
  offset=0;
  for (const auto &chunk:chunks) {
    const auto next=offset+chunk.vertices.size();
    if (firstVertex>=offset && lastVertex<=next) {
      source=chunk.vertices.subspan(firstVertex-offset,lastVertex-firstVertex);
      break;
    }
    if (firstVertex<next && lastVertex>offset) {
      const auto lo=std::max(uint64_t(firstVertex),offset)-offset,hi=std::min(lastVertex,next)-offset;
      gathered.insert(gathered.end(),chunk.vertices.begin()+lo,chunk.vertices.begin()+hi);
    }
    offset=next;
  }
  if (source.empty()) source=gathered;
  if (source.size()!=lastVertex-firstVertex)
    throw std::invalid_argument("Resident mesh edges address missing vertices");
  return geometry::edgeTopology(source,indices,weld,firstVertex);
}
} // namespace ovr::provider
