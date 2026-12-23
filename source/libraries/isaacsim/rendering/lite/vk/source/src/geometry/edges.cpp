// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include <ovr/edges.h>
#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <numeric>
#include <stdexcept>
#include <tuple>

namespace ovr::geometry {
namespace {
using Normal = std::array<double, 3>;
Normal normal(const Vertex &a, const Vertex &b, const Vertex &c) {
  Normal u, v;
  for (unsigned i = 0; i < 3; ++i) {
    u[i] = double(b.position[i]) - a.position[i];
    v[i] = double(c.position[i]) - a.position[i];
  }
  Normal n{u[1]*v[2]-u[2]*v[1], u[2]*v[0]-u[0]*v[2],
           u[0]*v[1]-u[1]*v[0]};
  const double length = std::hypot(n[0], n[1], n[2]);
  if (length != 0) for (auto &x : n) x /= length;
  return n;
}
bool equalPosition(const Vertex &a, const Vertex &b) {
  return std::equal(a.position, a.position+3, b.position);
}
struct HalfEdge {
  Edge edge;
  // Index of the starting corner in the triangle index stream. The face and
  // opposite corner can be recovered without storing another word per edge.
  uint32_t corner;
  bool forward;
};
static_assert(sizeof(HalfEdge)==16);
}
EdgeTopology edgeTopology(std::span<const Vertex> vertices,
                          std::span<const uint32_t> indices, bool weldPositions, uint32_t vertexOffset) {
  if (vertices.size() > UINT32_MAX-vertexOffset || indices.size() > UINT32_MAX || indices.size()%3)
    throw std::invalid_argument("Expected 32-bit indexed triangles for edges");
  for (const auto &vertex : vertices)
    for (float x : vertex.position)
      if (!std::isfinite(x)) throw std::invalid_argument("Non-finite edge position");
  for (uint32_t index : indices)
    if (index >= vertices.size()) throw std::invalid_argument("Edge index outside vertices");
  if (indices.empty()) return {};

  std::vector<uint32_t> representative;
  if (weldPositions) {
    representative.resize(vertices.size());
    std::vector<uint32_t> order(vertices.size());
    std::iota(order.begin(), order.end(), 0u);
    std::sort(order.begin(), order.end(), [&](uint32_t a, uint32_t b) {
      for (unsigned c=0; c<3; ++c) {
        if (vertices[a].position[c] != vertices[b].position[c])
          return vertices[a].position[c] < vertices[b].position[c];
      }
      return a < b;
    });
    uint32_t first = order.front();
    for (uint32_t index : order) {
      if (!equalPosition(vertices[first], vertices[index])) first=index;
      representative[index]=first;
    }
  }
  std::vector<Normal> normals;
  {
    normals.reserve(indices.size()/3);
    for (size_t i=0; i<indices.size(); i+=3)
      normals.push_back(normal(vertices[indices[i]], vertices[indices[i+1]], vertices[indices[i+2]]));
  }
  std::vector<HalfEdge> halfEdges;
  halfEdges.reserve(indices.size());
  for (size_t i=0; i<indices.size(); i+=3) for (unsigned side=0; side<3; ++side) {
    uint32_t a=indices[i+side], b=indices[i+(side+1)%3];
    if (weldPositions) { a=representative[a]; b=representative[b]; }
    if (a==b || equalPosition(vertices[a],vertices[b])) continue;
    halfEdges.push_back({{std::min(a,b),std::max(a,b)},uint32_t(i+side),a<b});
  }
  std::sort(halfEdges.begin(),halfEdges.end(),[](const auto &a,const auto &b) {
    return std::tie(a.edge,a.corner,a.forward)<std::tie(b.edge,b.corner,b.forward);
  });
  const auto opposite = [&](const HalfEdge &edge) {
    const uint32_t face=edge.corner/3, side=edge.corner%3;
    const uint32_t index=indices[face*3+(side+2)%3];
    return weldPositions ? representative[index] : index;
  };
  EdgeTopology result;
  for (size_t begin=0; begin<halfEdges.size();) {
    size_t end=begin+1;
    while (end<halfEdges.size() && halfEdges[end].edge==halfEdges[begin].edge) ++end;
    // Duplicate same-winding triangles are redundant for feature adjacency,
    // even though the source geometry still renders them. Keep degenerate and
    // genuinely distinct incidences conservative. Within one edge group,
    // identical winding and opposite vertex identify the same oriented face.
    // Ordinary manifold pairs have opposite winding and need no extra work.
    if (end-begin>2)
      std::sort(halfEdges.begin()+begin,halfEdges.begin()+end,
                [&](const auto &a,const auto &b) {
        return std::tuple(a.forward,opposite(a),a.corner)<
               std::tuple(b.forward,opposite(b),b.corner);
      });
    const HalfEdge *first=nullptr, *second=nullptr, *previous=nullptr;
    size_t incidence=0;
    for (size_t i=begin; i<end; ++i) {
      const auto &edge=halfEdges[i];
      if (previous && edge.forward==previous->forward &&
          normals[edge.corner/3]!=Normal{} &&
          normals[previous->corner/3]!=Normal{} &&
          opposite(edge)==opposite(*previous)) continue;
      if (!first) first=&edge;
      else if (!second) second=&edge;
      ++incidence;
      previous=&edge;
    }
    EdgeRecord record{halfEdges[begin].edge, 1, uint32_t(incidence!=2)};
    if (!record.forced) {
      const auto &u=normals[first->corner/3], &v=normals[second->corner/3];
      record.creaseCosine=float(std::clamp(u[0]*v[0]+u[1]*v[1]+u[2]*v[2],-1.,1.));
      record.forced=first->forward==second->forward || u==Normal{} || v==Normal{};
    }
    for (auto &vertex:record.vertices) vertex+=vertexOffset;
    result.records_.push_back(record);
    result.vertexCountRequired_=std::max(result.vertexCountRequired_,uint64_t(record.vertices[1])+1);
    begin=end;
  }
  return result;
}
namespace {
float threshold(EdgeMode mode, float degrees) {
  if ((mode != EdgeMode::Unique && mode != EdgeMode::Feature) ||
      !std::isfinite(degrees) || degrees < 0 || degrees > 180)
    throw std::invalid_argument("Invalid edge extraction options");
  return float(std::cos(double(degrees)*std::numbers::pi/180));
}
}
std::vector<Edge> EdgeTopology::select(EdgeMode mode, float degrees) const {
  const float cosine=threshold(mode,degrees);
  std::vector<Edge> result;
  for (const auto &record:records_)
    if (mode==EdgeMode::Unique || record.forced || record.creaseCosine<=cosine)
      result.push_back(record.vertices);
  return result;
}
std::vector<Edge> edges(std::span<const Vertex> vertices,
                        std::span<const uint32_t> indices, EdgeOptions options) {
  threshold(options.mode,options.creaseDegrees);
  return edgeTopology(vertices,indices,options.weldPositions).select(options.mode,options.creaseDegrees);
}
} // namespace ovr::geometry
