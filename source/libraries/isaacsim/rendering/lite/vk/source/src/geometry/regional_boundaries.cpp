// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include "regional_boundaries.h"
#include <algorithm>
#include <cmath>
#include <limits>
#include <meshoptimizer.h>
#include <numeric>
#include <stdexcept>

namespace ovr::geometry::detail {
namespace {
struct Canceled {};
void checkStop(std::stop_token stop) {
  if (stop.stop_requested())
    throw Canceled{};
}
// Position-equivalent vertices share topology even across an attribute seam.
// Lock open and nonmanifold edges; independently prepared material ranges can
// then choose different detail levels without opening their common border.
std::vector<unsigned char> strictBoundaryLocks(const LodInput &input,
                                               std::stop_token stop) {
  std::vector<uint32_t> positions(input.vertices.size());
  meshopt_generatePositionRemap(positions.data(), input.vertices[0].position,
                                input.vertices.size(), sizeof(Vertex));
  struct Edge {
    uint32_t a, b;
    bool forward;
  };
  std::vector<Edge> edges;
  edges.reserve(input.indices.size());
  for (size_t i = 0; i < input.indices.size(); i += 3) {
    if ((i & 4095) == 0)
      checkStop(stop);
    for (unsigned j = 0; j < 3; ++j) {
      const auto a = positions[input.indices[i + j]],
                 b = positions[input.indices[i + (j + 1) % 3]];
      if (a != b)
        edges.push_back({std::min(a, b), std::max(a, b), a < b});
    }
  }
  std::sort(edges.begin(), edges.end(), [](const Edge &a, const Edge &b) {
    return a.a != b.a ? a.a < b.a : a.b < b.b;
  });
  checkStop(stop);
  std::vector<unsigned char> locks(input.vertices.size());
  for (size_t i = 0; i < input.protectedVertices.size(); ++i)
    if (input.protectedVertices[i])
      locks[positions[i]] = meshopt_SimplifyVertex_Lock;
  for (size_t first = 0; first < edges.size();) {
    size_t end = first + 1;
    while (end < edges.size() && edges[first].a == edges[end].a &&
           edges[first].b == edges[end].b)
      ++end;
    if (end - first != 2 || edges[first].forward == edges[first + 1].forward)
      locks[edges[first].a] = locks[edges[first].b] =
          meshopt_SimplifyVertex_Lock;
    first = end;
  }
  for (size_t i = 0; i < locks.size(); ++i)
    locks[i] = locks[positions[i]];
  return locks;
}
std::vector<unsigned char> contourBoundaryLocks(const LodInput &input,
                                                RegionalContourOptions options,
                                                std::stop_token stop) {
  struct Dsu {
    std::vector<uint32_t> parent, size;
    explicit Dsu(size_t count) : parent(count), size(count, 1) {
      std::iota(parent.begin(), parent.end(), 0u);
    }
    uint32_t find(uint32_t at) {
      while (parent[at] != at) {
        parent[at] = parent[parent[at]];
        at = parent[at];
      }
      return at;
    }
    void join(uint32_t a, uint32_t b) {
      a = find(a);
      b = find(b);
      if (a == b)
        return;
      if (size[a] < size[b])
        std::swap(a, b);
      parent[b] = a;
      size[a] += size[b];
    }
  };
  struct Edge {
    uint32_t a, b, corner;
    bool forward;
  };
  struct Component {
    uint32_t vertices{}, edges{}, triangles{}, loops{};
    uint32_t firstBoundary{UINT32_MAX};
    double area{};
    bool invalid{};
  };
  constexpr size_t perVertex = sizeof(Component) + 80;
  constexpr size_t perIndex = sizeof(Edge) + 2 * sizeof(uint32_t);
  // Includes fixed-capacity arrays and a conservative allowance for the pinned
  // position-remap hash table. Caller input and clusterlod scratch are
  // separate.
  if (input.indices.size() > UINT32_MAX || options.scratchBytes < 1024 ||
      input.vertices.size() > (options.scratchBytes - 1024) / perVertex ||
      input.indices.size() >
          (options.scratchBytes - 1024 - input.vertices.size() * perVertex) /
              perIndex ||
      !options.distanceTests)
    return strictBoundaryLocks(input, stop);
  std::vector<uint32_t> positions(input.vertices.size());
  meshopt_generatePositionRemap(positions.data(), input.vertices[0].position,
                                input.vertices.size(), sizeof(Vertex));
  checkStop(stop);
  Dsu components(input.vertices.size()), fans(input.indices.size()),
      boundary(input.vertices.size());
  std::vector<unsigned char> used(input.vertices.size());
  std::vector<Edge> edges;
  edges.reserve(input.indices.size());
  for (size_t i = 0; i < input.indices.size(); i += 3) {
    if ((i & 4095) == 0)
      checkStop(stop);
    std::array<uint32_t, 3> vertex;
    for (unsigned j = 0; j < 3; ++j) {
      vertex[j] = positions[input.indices[i + j]];
      used[vertex[j]] |= 1;
    }
    components.join(vertex[0], vertex[1]);
    components.join(vertex[1], vertex[2]);
    const auto *a = input.vertices[vertex[0]].position;
    const auto *b = input.vertices[vertex[1]].position;
    const auto *c = input.vertices[vertex[2]].position;
    double crossSquared = 0;
    for (unsigned axis = 0; axis < 3; ++axis) {
      const unsigned j = (axis + 1) % 3, k = (axis + 2) % 3;
      const double cross = (double(b[j]) - a[j]) * (double(c[k]) - a[k]) -
                           (double(b[k]) - a[k]) * (double(c[j]) - a[j]);
      crossSquared += cross * cross;
    }
    if (crossSquared == 0 || !std::isfinite(crossSquared))
      used[vertex[0]] |= 2;
    for (unsigned j = 0; j < 3; ++j) {
      const auto a = vertex[j], b = vertex[(j + 1) % 3];
      if (a != b)
        edges.push_back(
            {std::min(a, b), std::max(a, b), uint32_t(i + j), a < b});
    }
  }
  std::sort(edges.begin(), edges.end(), [](const Edge &a, const Edge &b) {
    return a.a != b.a ? a.a < b.a : a.b < b.b;
  });
  checkStop(stop);
  std::vector<Component> info(input.vertices.size());
  for (uint32_t vertex = 0; vertex < used.size(); ++vertex) {
    if ((vertex & 4095u) == 0)
      checkStop(stop);
    if (used[vertex] & 2)
      info[components.find(vertex)].invalid = true;
  }
  for (uint32_t i = 0; i < used.size(); ++i) {
    if ((i & 4095u) == 0)
      checkStop(stop);
    if (used[i])
      ++info[components.find(i)].vertices;
  }
  for (size_t t = 0; t < input.indices.size(); t += 3) {
    if ((t & 4095u) == 0)
      checkStop(stop);
    ++info[components.find(positions[input.indices[t]])].triangles;
    const auto *a = input.vertices[input.indices[t]].position;
    const auto *b = input.vertices[input.indices[t + 1]].position;
    const auto *c = input.vertices[input.indices[t + 2]].position;
    double squared = 0;
    for (unsigned k = 0; k < 3; ++k) {
      const unsigned j = (k + 1) % 3, l = (k + 2) % 3;
      const double q = (double(b[j]) - a[j]) * (double(c[l]) - a[l]) -
                       (double(b[l]) - a[l]) * (double(c[j]) - a[j]);
      squared += q * q;
    }
    info[components.find(positions[input.indices[t]])].area +=
        .5 * std::sqrt(squared);
  }
  std::vector<uint32_t> successor(input.vertices.size(), UINT32_MAX);
  std::vector<unsigned char> strict(input.vertices.size());
  std::vector<uint32_t> boundaryDegree(input.vertices.size());
  const auto cornerFor = [](const Edge &edge, bool endpointA) {
    return (edge.corner / 3) * 3 +
           (edge.corner % 3 + unsigned(endpointA != edge.forward)) % 3;
  };
  for (size_t first = 0; first < edges.size();) {
    size_t end = first + 1;
    checkStop(stop);
    while (end < edges.size() && edges[first].a == edges[end].a &&
           edges[first].b == edges[end].b) {
      if ((end & 4095u) == 0)
        checkStop(stop);
      ++end;
    }
    auto &component = info[components.find(edges[first].a)];
    ++component.edges;
    if (end - first != 2 || edges[first].forward == edges[first + 1].forward)
      strict[edges[first].a] = strict[edges[first].b] =
          meshopt_SimplifyVertex_Lock;
    if (end - first == 1) {
      const auto &edge = edges[first];
      const uint32_t from = edge.forward ? edge.a : edge.b;
      const uint32_t to = edge.forward ? edge.b : edge.a;
      if (successor[from] != UINT32_MAX)
        component.invalid = true;
      successor[from] = to;
      ++boundaryDegree[edges[first].a];
      ++boundaryDegree[edges[first].b];
      boundary.join(edges[first].a, edges[first].b);
    } else if (end - first == 2) {
      component.invalid |= edges[first].forward == edges[first + 1].forward;
      fans.join(cornerFor(edges[first], true),
                cornerFor(edges[first + 1], true));
      fans.join(cornerFor(edges[first], false),
                cornerFor(edges[first + 1], false));
    } else
      component.invalid = true;
    first = end;
  }
  // A valid edge count alone misses pinched vertices/multiple incident fans.
  std::vector<uint32_t> firstFan(input.vertices.size(), UINT32_MAX),
      nextBoundary(input.vertices.size(), UINT32_MAX);
  for (uint32_t i = 0; i < input.indices.size(); ++i) {
    if ((i & 4095) == 0)
      checkStop(stop);
    const auto vertex = positions[input.indices[i]], fan = fans.find(i);
    if (firstFan[vertex] == UINT32_MAX)
      firstFan[vertex] = fan;
    else if (firstFan[vertex] != fan)
      info[components.find(vertex)].invalid = true;
  }
  for (uint32_t i = 0; i < boundaryDegree.size(); ++i) {
    if ((i & 4095u) == 0)
      checkStop(stop);
    if (!boundaryDegree[i])
      continue;
    auto &component = info[components.find(i)];
    component.invalid |= boundaryDegree[i] != 2;
    if (boundary.find(i) == i)
      ++component.loops;
    nextBoundary[i] = component.firstBoundary;
    component.firstBoundary = i;
  }
  std::vector<uint8_t> required(input.vertices.size());
  for (size_t i = 0; i < input.protectedVertices.size(); ++i) {
    if ((i & 4095u) == 0)
      checkStop(stop);
    if (input.protectedVertices[i])
      required[positions[i]] = 1;
  }
  for (size_t i = 0; i < required.size(); ++i)
    if (required[i])
      strict[i] = meshopt_SimplifyVertex_Lock;
  auto locks = strict;
  std::vector<uint32_t> outline, anchors;
  std::vector<std::array<uint32_t, 2>> work;
  outline.reserve(input.vertices.size());
  anchors.reserve(input.vertices.size() + 1);
  work.reserve(input.vertices.size());
  size_t remaining = options.distanceTests;
  for (uint32_t id = 0; id < info.size(); ++id) {
    if ((id & 4095) == 0)
      checkStop(stop);
    auto &component = info[id];
    if (!component.vertices)
      continue;
    const int64_t euler =
        int64_t(component.vertices) - component.edges + component.triangles;
    if (component.invalid || component.loops != 1 || euler != 1)
      continue;
    const auto a = component.firstBoundary;
    if (a == UINT32_MAX)
      continue;
    const auto *pa = input.vertices[a].position;
    uint32_t b = a, c = a;
    double longest = 0, widest = 0;
    for (uint32_t at = a; at != UINT32_MAX; at = nextBoundary[at]) {
      checkStop(stop);
      const auto *p = input.vertices[at].position;
      double squared = 0;
      for (unsigned axis = 0; axis < 3; ++axis) {
        const double d = double(p[axis]) - pa[axis];
        squared += d * d;
      }
      if (squared > longest) {
        longest = squared;
        b = at;
      }
    }
    const auto *pb = input.vertices[b].position;
    for (uint32_t at = a; at != UINT32_MAX; at = nextBoundary[at]) {
      checkStop(stop);
      const auto *p = input.vertices[at].position;
      double squared = 0;
      for (unsigned axis = 0; axis < 3; ++axis) {
        const unsigned j = (axis + 1) % 3, k = (axis + 2) % 3;
        const double cross = (double(pb[j]) - pa[j]) * (double(p[k]) - pa[k]) -
                             (double(pb[k]) - pa[k]) * (double(p[j]) - pa[j]);
        squared += cross * cross;
      }
      if (squared > widest) {
        widest = squared;
        c = at;
      }
    }
    if (!(longest > 0 && widest > 0) || !std::isfinite(longest) ||
        !std::isfinite(widest))
      continue;
    for (uint32_t at = a; at != UINT32_MAX; at = nextBoundary[at]) {
      checkStop(stop);
      locks[at] = required[at] ? meshopt_SimplifyVertex_Lock : 0;
    }
    locks[a] = locks[b] = locks[c] = meshopt_SimplifyVertex_Lock;
    outline.clear();
    uint32_t at = a;
    double perimeter = 0;
    do {
      checkStop(stop);
      if (at == UINT32_MAX || outline.size() >= component.vertices)
        throw std::runtime_error("Invalid oriented contour cycle");
      outline.push_back(at);
      const uint32_t next = successor[at];
      if (next == UINT32_MAX)
        throw std::runtime_error("Missing boundary successor");
      double squared = 0;
      for (unsigned axis = 0; axis < 3; ++axis) {
        const double d = double(input.vertices[at].position[axis]) -
                         input.vertices[next].position[axis];
        squared += d * d;
      }
      perimeter += std::sqrt(squared);
      at = next;
    } while (at != a);
    if (!(perimeter > 0 && component.area > 0))
      throw std::runtime_error("Invalid contour scale");
    const double tolerance =
        options.widthFraction * 2 * component.area / perimeter;
    anchors.clear();
    for (size_t i = 0; i < outline.size(); ++i)
      if (locks[outline[i]])
        anchors.push_back(i);
    anchors.push_back(outline.size());
    work.clear();
    for (size_t i = 1; i < anchors.size(); ++i)
      work.push_back({anchors[i - 1], anchors[i]});
    bool exhausted = false;
    while (!work.empty()) {
      checkStop(stop);
      const auto [first, last] = work.back();
      work.pop_back();
      if (last <= first + 1)
        continue;
      const auto *p = input.vertices[outline[first % outline.size()]].position;
      const auto *q = input.vertices[outline[last % outline.size()]].position;
      double chord2 = 0;
      for (unsigned j = 0; j < 3; ++j) {
        const double d = double(q[j]) - p[j];
        chord2 += d * d;
      }
      double worst = -1;
      uint32_t split = first + 1;
      for (uint32_t i = first + 1; i < last; ++i) {
        if ((i & 4095u) == 0)
          checkStop(stop);
        if (!remaining) {
          exhausted = true;
          break;
        }
        --remaining;
        const auto *r = input.vertices[outline[i % outline.size()]].position;
        double t = 0;
        for (unsigned j = 0; j < 3; ++j)
          t += (double(r[j]) - p[j]) * (double(q[j]) - p[j]);
        t = chord2 > 0 ? std::clamp(t / chord2, 0., 1.) : 0;
        double squared = 0;
        for (unsigned j = 0; j < 3; ++j) {
          const double d = (double(r[j]) - p[j]) - t * (double(q[j]) - p[j]);
          squared += d * d;
        }
        if (squared > worst) {
          worst = squared;
          split = i;
        }
      }
      if (exhausted)
        break;
      if (worst > tolerance * tolerance) {
        locks[outline[split % outline.size()]] = meshopt_SimplifyVertex_Lock;
        work.push_back({first, split});
        work.push_back({split, last});
      }
    }
    if (exhausted) {
      for (auto vertex : outline)
        locks[vertex] = strict[vertex];
      break; // All unvisited components still have their strict masks.
    }
  }
  for (size_t i = 0; i < locks.size(); ++i) {
    if ((i & 4095u) == 0)
      checkStop(stop);
    locks[i] = locks[positions[i]];
  }
  return locks;
}
} // namespace
std::optional<std::vector<unsigned char>>
regionalBoundaryLocks(const LodInput &input, RegionalLodPolicy policy,
                      RegionalContourOptions options, std::stop_token stop) {
  try {
    checkStop(stop);
    if (policy == RegionalLodPolicy::Contour)
      return contourBoundaryLocks(input, options, stop);
    return strictBoundaryLocks(input, stop);
  } catch (const Canceled &) {
    return std::nullopt;
  }
}
} // namespace ovr::geometry::detail
