// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

namespace ovr::scene {
using Transform = std::array<double, 16>;
inline Transform identity() {
  Transform m{};
  m[0] = m[5] = m[10] = m[15] = 1;
  return m;
}
inline Transform product(const Transform &a, const Transform &b) {
  Transform out{};
  for (unsigned r = 0; r < 4; ++r)
    for (unsigned c = 0; c < 4; ++c)
      for (unsigned k = 0; k < 4; ++k)
        out[r * 4 + c] += a[r * 4 + k] * b[k * 4 + c];
  return out;
}
inline bool finiteMatrix(const Transform &m) {
  return std::all_of(m.begin(), m.end(),
                     [](double v) { return std::isfinite(v); });
}
inline Transform inverse(const Transform &m) {
  double rows[4][8]{};
  for (unsigned r = 0; r < 4; ++r) {
    for (unsigned c = 0; c < 4; ++c)
      rows[r][c] = m[r * 4 + c];
    rows[r][r + 4] = 1;
  }
  for (unsigned c = 0; c < 4; ++c) {
    unsigned pivot = c;
    for (unsigned r = c + 1; r < 4; ++r)
      if (std::abs(rows[r][c]) > std::abs(rows[pivot][c]))
        pivot = r;
    if (!std::isfinite(rows[pivot][c]) || rows[pivot][c] == 0)
      throw std::runtime_error("Singular parent transform");
    if (pivot != c)
      for (unsigned k = 0; k < 8; ++k)
        std::swap(rows[pivot][k], rows[c][k]);
    const double scale = rows[c][c];
    for (unsigned k = 0; k < 8; ++k)
      rows[c][k] /= scale;
    for (unsigned r = 0; r < 4; ++r)
      if (r != c) {
        const double factor = rows[r][c];
        for (unsigned k = 0; k < 8; ++k)
          rows[r][k] -= factor * rows[c][k];
      }
  }
  Transform result{};
  for (unsigned r = 0; r < 4; ++r)
    for (unsigned c = 0; c < 4; ++c)
      result[r * 4 + c] = rows[r][c + 4];
  if (!finiteMatrix(result))
    throw std::runtime_error("Invalid inverse transform");
  return result;
}

inline bool isIdentity(const Transform &m) {
  static const Transform unit = identity();
  return m == unit;
}
// Numerically equal to product(world, inverse(parent)); an identity parent
// needs no inversion. Only the sign of zero components may differ.
inline Transform localFromWorld(const Transform &world, const Transform &parent) {
  return isIdentity(parent) ? world : product(world, inverse(parent));
}

struct Bounds {
  std::array<float, 3> min{1e30f, 1e30f, 1e30f};
  std::array<float, 3> max{-1e30f, -1e30f, -1e30f};
};
inline Bounds transformedBounds(const float *lo, const float *hi,
                                const Transform &world) {
  Bounds result;
  for (unsigned corner = 0; corner < 8; ++corner) {
    const double p[3]{(corner & 1) ? hi[0] : lo[0],
                      (corner & 2) ? hi[1] : lo[1],
                      (corner & 4) ? hi[2] : lo[2]};
    for (unsigned c = 0; c < 3; ++c) {
      const float value =
          static_cast<float>(p[0] * world[c] + p[1] * world[4 + c] +
                             p[2] * world[8 + c] + world[12 + c]);
      result.min[c] = std::min(result.min[c], value);
      result.max[c] = std::max(result.max[c], value);
    }
  }
  return result;
}

enum class Authority { Identity, Local, World };
// A decoded source value, independent of source paths and owned column tables.
struct TransformValue {
  Transform value = identity();
  Authority authority = Authority::Identity;
  bool reset{};
};
struct TransformInput {
  std::string path, parent;
  Transform value = identity();
  Authority authority = Authority::Identity;
  bool reset{}, write{};
};

// Owned transform graph. Fresh membership/parent data enters at ingestion;
// this resolver neither queries a native stage nor claims topology coverage.
// IDs are stable within generation(), which changes on a full rebuild.
// Geometry, materials and native handles do not participate in this state.
class TransformWorkspace;
class TransformTransaction;
class TransformBuilder;
class TransformState {
public:
  using NodeId = uint32_t;
  static constexpr NodeId noParent = std::numeric_limits<NodeId>::max();

private:
  friend class TransformWorkspace;
  friend class TransformTransaction;
  friend class TransformBuilder;
  struct Pose {
    Transform local = identity(), world = identity();
    bool reset{};
    uint64_t localEpoch{};
  };
  struct Node : Pose {
    NodeId parent = noParent;
    std::vector<NodeId> children;
  };
  struct PathHash {
    using is_transparent = void;
    size_t operator()(std::string_view path) const { return std::hash<std::string_view>{}(path); }
  };
  std::unordered_map<std::string, NodeId, PathHash, std::equal_to<>> indices_;
  std::vector<Node> nodes_;
  uint64_t generation_{};
  size_t resolved_{};
  bool updating_{};
  bool worldOnly_{};
  uint64_t localEpoch_{};

public:
  TransformState() = default;
  TransformState(const TransformState &other) {
    if (other.updating_)
      throw std::logic_error("Cannot copy an active transform transaction");
    indices_ = other.indices_;
    nodes_ = other.nodes_;
    generation_ = other.generation_;
    resolved_ = other.resolved_;
    worldOnly_ = other.worldOnly_;
    localEpoch_ = other.localEpoch_;
  }
  TransformState(TransformState &&other) { *this = std::move(other); }
  TransformState &operator=(const TransformState &other) {
    if (updating_ || other.updating_)
      throw std::logic_error("Cannot assign an active transform transaction");
    if (this != &other) {
      TransformState copy(other);
      *this = std::move(copy);
    }
    return *this;
  }
  TransformState &operator=(TransformState &&other) {
    if (updating_ || other.updating_)
      throw std::logic_error("Cannot move an active transform transaction");
    if (this != &other) {
      indices_ = std::move(other.indices_);
      nodes_ = std::move(other.nodes_);
      generation_ = std::exchange(other.generation_, 0);
      resolved_ = std::exchange(other.resolved_, 0);
      worldOnly_ = std::exchange(other.worldOnly_, false);
      localEpoch_ = std::exchange(other.localEpoch_, 0);
    }
    return *this;
  }
  NodeId id(std::string_view path) const {
    const auto found = indices_.find(path);
    return found == indices_.end() ? noParent : found->second;
  }
  const Transform *world(const std::string &path) const {
    const auto index = id(path);
    return index == noParent ? nullptr : &nodes_[index].world;
  }
  const Transform &world(NodeId id) const { return nodes_.at(id).world; }
  const Transform *local(const std::string &path) const {
    const auto index = id(path);
    if(index==noParent || (worldOnly_ && nodes_[index].localEpoch!=localEpoch_)) return nullptr;
    return &nodes_[index].local;
  }
  NodeId parent(NodeId id) const { return nodes_.at(id).parent; }
  std::span<const NodeId> children(NodeId id) const {
    return nodes_.at(id).children;
  }
  bool reset(NodeId id) const { return nodes_.at(id).reset; }
  size_t size() const { return nodes_.size(); }
  size_t resolvedCount() const { return resolved_; }
  uint64_t generation() const { return generation_; }
  // In this mode only explicitly published consumer worlds are current.
  // local(path) exposes only the current transaction's supplied local set;
  // omitted locals are unavailable. Parent propagation requires a rebuild.
  bool worldOnly() const { return worldOnly_; }
  // Cold rebuild and independent-copy reference implementation. Warm provider
  // updates use TransformTransaction to retain bindings/topology and reuse an
  // affected-pose rollback buffer. A refused rebuild leaves *this unchanged.
  TransformState prepare(const std::vector<TransformInput> &inputs,
                         bool rebuild) const {
    if (updating_)
      throw std::logic_error("Cannot rebuild an active transform transaction");
    if (worldOnly_ && !rebuild)
      throw std::logic_error("World-only state requires hierarchy re-anchor");
    TransformState next = rebuild ? TransformState{} : *this;
    next.resolved_ = 0;
    if (rebuild) {
      if (generation_ == std::numeric_limits<uint64_t>::max() ||
          inputs.size() >= noParent)
        throw std::runtime_error("Transform identity space exhausted");
      next.generation_ = generation_ + 1;
      next.nodes_.resize(inputs.size());
      next.indices_.reserve(inputs.size());
      for (NodeId i = 0; i < inputs.size(); ++i)
        if (!next.indices_.emplace(inputs[i].path, i).second)
          throw std::runtime_error("Duplicate transform node");
    }
    if (inputs.size() != next.nodes_.size())
      throw std::runtime_error(
          "Transform membership changed; rebuild required");
    std::vector<const TransformInput *> byId(inputs.size());
    std::vector<uint8_t> dirty(inputs.size()), visited(inputs.size());
    std::vector<NodeId> affected;
    // Paths stop here. Propagation and evaluation below use provider-local IDs.
    for (const auto &input : inputs) {
      const NodeId i = next.id(input.path);
      if (i == noParent || byId[i])
        throw std::runtime_error("Transform membership changed");
      byId[i] = &input;
      NodeId parent = noParent;
      if (!input.parent.empty() && input.parent != "/") {
        parent = next.id(input.parent);
        if (parent == noParent)
          throw std::runtime_error("Missing parent: " + input.parent);
      }
      auto &node = next.nodes_[i];
      if (!rebuild && node.parent != parent)
        throw std::runtime_error("Parent changed; rebuild required");
      if (rebuild) {
        node.parent = parent;
        if (parent != noParent)
          next.nodes_[parent].children.push_back(i);
      }
      if (rebuild || input.write || node.reset != input.reset) {
        dirty[i] = 1;
        affected.push_back(i);
      }
      node.reset = input.reset;
    }
    for (size_t j = 0; j < affected.size(); ++j)
      for (NodeId child : next.nodes_[affected[j]].children)
        if (!dirty[child]) {
          dirty[child] = 1;
          affected.push_back(child);
        }
    std::function<void(NodeId)> resolve = [&](NodeId i) {
      if (!dirty[i] || visited[i] == 2)
        return;
      if (visited[i] == 1)
        throw std::runtime_error("Cyclic parent graph");
      visited[i] = 1;
      const auto &input = *byId[i];
      auto &node = next.nodes_[i];
      Transform parent = identity();
      if (node.parent != noParent) {
        resolve(node.parent);
        if (!node.reset)
          parent = next.nodes_[node.parent].world;
      }
      if (rebuild || input.write) {
        if (!finiteMatrix(input.value))
          throw std::runtime_error("Invalid input transform");
        if (input.authority == Authority::World) {
          node.world = input.value;
          node.local = localFromWorld(input.value, parent);
        } else {
          node.local =
              input.authority == Authority::Identity ? identity() : input.value;
          node.world = product(node.local, parent);
        }
      } else {
        node.world = product(node.local, parent);
      }
      if (!finiteMatrix(node.local) || !finiteMatrix(node.world))
        throw std::runtime_error("Invalid resolved transform");
      visited[i] = 2;
      ++next.resolved_;
    };
    for (NodeId i : affected)
      resolve(i);
    return next;
  }
};
} // namespace ovr::scene
