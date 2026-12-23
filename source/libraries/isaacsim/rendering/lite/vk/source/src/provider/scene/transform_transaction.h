// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include "transform_state.h"
#include <cstring>
#include <span>

namespace ovr::scene {

// A sparse edit addresses a node in one graph generation. Omitted nodes retain
// their local pose/reset; descendants still inherit changed parent transforms.
struct TransformEdit {
  TransformState::NodeId id = TransformState::noParent;
  Transform value = identity();
  Authority authority = Authority::Identity;
  bool reset{}, write{true};
};

// An already resolved local matrix, independent of the retained parent graph.
// Each absolute-world publication supplies its complete required local set.
struct ResolvedLocalEdit {
  TransformState::NodeId id = TransformState::noParent;
  Transform value = identity();
};

// Caller-owned scratch storage. Both it and the state must outlive a pending
// transaction. Provider calls are serialized; neither may be used concurrently.
class TransformWorkspace {
  friend class TransformTransaction;
  using NodeId = TransformState::NodeId;
  struct Undo {
    NodeId id;
    TransformState::Pose pose;
  };
  std::vector<const TransformEdit *> byId_;
  std::vector<TransformEdit> edits_;
  std::vector<uint8_t> dirty_, visited_;
  std::vector<NodeId> affected_;
  std::vector<Undo> undo_;
  // Entries of byId_/dirty_/visited_ set by the last edit transaction. When
  // clean_, all three are zero at size()==state size, so the next edit
  // transaction resets only what it touches instead of every node (DSX has
  // 1.09M nodes; a camera-only step edits one).
  std::vector<NodeId> touched_;
  bool clean_{}, sparse_{};
  bool active_{};

public:
  TransformWorkspace() = default;
  TransformWorkspace(const TransformWorkspace &) = delete;
  TransformWorkspace &operator=(const TransformWorkspace &) = delete;
};

// Applies a candidate to stable records under an exclusive transaction. Only
// affected poses are saved; topology, path bindings and unaffected poses stay
// resident. Every unsuccessful exit restores exact previous values. Commit
// requires no copying or allocation. Full rebuilds retain
// TransformBuilder (or TransformState::prepare for the reference resolver).
class TransformTransaction {
  using NodeId = TransformState::NodeId;
  TransformState *state_{};
  TransformWorkspace *work_{};
  size_t previousResolved_{};
  bool previousWorldOnly_{};
  uint64_t previousLocalEpoch_{};

  TransformTransaction(TransformState &state, TransformWorkspace &work)
      : state_(&state), work_(&work), previousResolved_(state.resolved_),
        previousWorldOnly_(state.worldOnly_), previousLocalEpoch_(state.localEpoch_) {
    state.updating_ = true;
    work.active_ = true;
    state.resolved_ = 0;
  }
  void release() noexcept {
    state_->updating_ = false;
    work_->active_ = false;
    if (work_->sparse_) {
      for (NodeId id : work_->touched_) {
        work_->byId_[id] = nullptr;
        work_->dirty_[id] = 0;
        work_->visited_[id] = 0;
      }
      work_->clean_ = true;
    } else {
      work_->byId_.clear();
      work_->clean_ = false;
    }
    work_->sparse_ = false;
    work_->touched_.clear();
    work_->undo_.clear();
    state_ = nullptr;
    work_ = nullptr;
  }
  void rollback() noexcept {
    if (!state_)
      return;
    for (const auto &undo : work_->undo_)
      static_cast<TransformState::Pose &>(state_->nodes_[undo.id]) = undo.pose;
    state_->resolved_ = previousResolved_;
    state_->worldOnly_ = previousWorldOnly_;
    state_->localEpoch_ = previousLocalEpoch_;
    release();
  }

public:
  TransformTransaction(const TransformTransaction &) = delete;
  TransformTransaction &operator=(const TransformTransaction &) = delete;
  TransformTransaction(TransformTransaction &&other) noexcept
      : state_(std::exchange(other.state_, nullptr)),
        work_(std::exchange(other.work_, nullptr)),
        previousResolved_(other.previousResolved_),
        previousWorldOnly_(other.previousWorldOnly_), previousLocalEpoch_(other.previousLocalEpoch_) {}
  TransformTransaction &operator=(TransformTransaction &&other) noexcept {
    if (this != &other) {
      rollback();
      state_ = std::exchange(other.state_, nullptr);
      work_ = std::exchange(other.work_, nullptr);
      previousResolved_ = other.previousResolved_;
      previousWorldOnly_ = other.previousWorldOnly_;
      previousLocalEpoch_ = other.previousLocalEpoch_;
    }
    return *this;
  }
  ~TransformTransaction() { rollback(); }

  const TransformState &view() const {
    if (!state_)
      throw std::logic_error("Inactive transform transaction");
    return *state_;
  }
  // Complete affected set for this pending update, including descendants of
  // local/ancestor edits. Borrowed until commit/rollback; it is not a source
  // change-tracking receipt. Absolute-world updates include only unequal worlds.
  std::span<const NodeId> affectedNodes() const {
    if (!state_)
      throw std::logic_error("Inactive transform transaction");
    return work_->affected_;
  }
  void commit() {
    if (!state_)
      throw std::logic_error("Inactive transform transaction");
    release();
  }

  static TransformTransaction
  prepare(TransformState &state, TransformWorkspace &work,
          const std::vector<TransformInput> &inputs) {
    if (state.updating_ || work.active_)
      throw std::logic_error("Transform transaction already active");
    if (state.worldOnly_)
      throw std::logic_error("World-only state requires hierarchy re-anchor");
    if (inputs.size() != state.size())
      throw std::runtime_error(
          "Transform membership changed; rebuild required");
    // String adapter retained for the independent source path and diagnostics.
    work.clean_ = false;
    work.edits_.clear();
    work.edits_.reserve(state.size());
    work.visited_.assign(state.size(), 0);
    for (const auto &input : inputs) {
      const NodeId id = state.id(input.path);
      if (id == TransformState::noParent || work.visited_[id]++)
        throw std::runtime_error("Transform membership changed");
      NodeId parent = TransformState::noParent;
      if (!input.parent.empty() && input.parent != "/") {
        parent = state.id(input.parent);
        if (parent == TransformState::noParent)
          throw std::runtime_error("Missing transform parent");
      }
      if (state.nodes_[id].parent != parent)
        throw std::runtime_error("Parent changed; rebuild required");
      if (input.write || state.nodes_[id].reset != input.reset)
        work.edits_.push_back(
            {id, input.value, input.authority, input.reset, input.write});
    }
    return prepare(state, work, state.generation(), work.edits_);
  }

  // Absolute values for a caller-proven complete affected set of consumers.
  // Omitted consumers require proof of unchanged world dependencies, otherwise
  // the caller must read the complete consumer set. Nonconsumer worlds/locals
  // may be stale; this mode never propagates poses through cached parents.
  static TransformTransaction prepareWorlds(TransformState &state,
      TransformWorkspace &work, uint64_t generation,
      const std::vector<TransformEdit> &edits) {
    return prepareWorldsAndLocals(state,work,generation,edits,{});
  }

  // Publish independent authoritative worlds and a complete selected set of
  // resolved locals. No hierarchy multiplication or parent inversion occurs.
  // Omitted locals become unavailable immediately, including on an empty
  // world update. An epoch retires their validity without walking all nodes.
  // affectedNodes()/resolvedCount() still count changed worlds only; supplied
  // locals are source inputs, not evidence of changed descendant worlds.
  static TransformTransaction prepareWorldsAndLocals(TransformState &state,
      TransformWorkspace &work, uint64_t generation,
      const std::vector<TransformEdit> &edits,
      std::span<const ResolvedLocalEdit> locals) {
    if (state.updating_ || work.active_)
      throw std::logic_error("Transform transaction already active");
    if (generation != state.generation())
      throw std::runtime_error("Stale world edit generation");
    if(state.localEpoch_==std::numeric_limits<uint64_t>::max())
      throw std::overflow_error("Resolved local epoch exhausted; rebuild required");
    if(locals.size()>std::numeric_limits<size_t>::max()-edits.size())
      throw std::length_error("Resolved transform edit count overflow");
    work.clean_ = false;
    work.visited_.assign(state.size(), 0);
    work.undo_.clear();
    work.undo_.reserve(std::min(state.size(),edits.size()+locals.size()));
    work.affected_.clear();
    work.affected_.reserve(edits.size());
    // All allocation precedes mutation. One undo captures both records when a
    // node appears in both inputs; duplicate IDs within either input reject.
    TransformTransaction transaction(state, work);
    state.worldOnly_ = true;
    ++state.localEpoch_;
    const auto save=[&](NodeId id) {
      if(!(work.visited_[id]&4)) {
        work.undo_.push_back({id,state.nodes_[id]});
        work.visited_[id]|=4;
      }
    };
    for (const auto &edit : edits) {
      if (edit.id >= state.size() || (work.visited_[edit.id]&1) ||
          edit.authority != Authority::World || !edit.write ||
          !finiteMatrix(edit.value))
        throw std::runtime_error("Invalid or duplicate absolute world edit");
      work.visited_[edit.id]|=1;
      if (std::memcmp(state.nodes_[edit.id].world.data(), edit.value.data(),
                      sizeof(edit.value)) != 0) {
        save(edit.id);
        work.affected_.push_back(edit.id);
        state.nodes_[edit.id].world = edit.value;
      }
    }
    for(const auto& edit:locals) {
      if(edit.id>=state.size() || (work.visited_[edit.id]&2) || !finiteMatrix(edit.value))
        throw std::runtime_error("Invalid or duplicate resolved local edit");
      work.visited_[edit.id]|=2;
      save(edit.id);
      state.nodes_[edit.id].local=edit.value;
      state.nodes_[edit.id].localEpoch=state.localEpoch_;
    }
    state.resolved_ = work.affected_.size();
    return transaction;
  }

  // The source adapter must validate current membership and parents before
  // calling this overload. Generation guards prevent reuse across rebuilds;
  // topology itself is immutable during a transaction.
  static TransformTransaction prepare(TransformState &state,
                                      TransformWorkspace &work,
                                      uint64_t generation,
                                      const std::vector<TransformEdit> &edits) {
    if (state.updating_ || work.active_)
      throw std::logic_error("Transform transaction already active");
    if (state.worldOnly_)
      throw std::logic_error("World-only state requires hierarchy re-anchor");
    if (generation != state.generation())
      throw std::runtime_error("Stale transform edit generation");
    const size_t n = state.size();
    if (!work.clean_ || work.byId_.size() != n || work.dirty_.size() != n ||
        work.visited_.size() != n) {
      work.byId_.assign(n, nullptr);
      work.dirty_.assign(n, 0);
      work.visited_.assign(n, 0);
    }
    // Until this transaction records what it touched, its release must not
    // assume the arrays are clean.
    work.clean_ = false;
    work.sparse_ = false;
    work.touched_.clear();
    work.affected_.clear();
    work.undo_.clear();
    // Reserve once for the complete generation, before mutating any pose.
    work.affected_.reserve(state.size());
    work.undo_.reserve(state.size());
    for (const auto &edit : edits) {
      if (edit.id >= state.size() || work.byId_[edit.id])
        throw std::runtime_error("Invalid or duplicate transform edit ID");
      work.byId_[edit.id] = &edit;
      if (edit.write || state.nodes_[edit.id].reset != edit.reset) {
        work.dirty_[edit.id] = 1;
        work.affected_.push_back(edit.id);
      }
    }
    for (size_t i = 0; i < work.affected_.size(); ++i)
      for (NodeId child : state.nodes_[work.affected_[i]].children)
        if (!work.dirty_[child]) {
          work.dirty_[child] = 1;
          work.affected_.push_back(child);
        }
    for (NodeId id : work.affected_)
      work.undo_.push_back({id, state.nodes_[id]});

    TransformTransaction transaction(state, work);
    for (NodeId id : work.affected_)
      if (work.byId_[id])
        state.nodes_[id].reset = work.byId_[id]->reset;
    const auto resolve = [&](auto &&self, NodeId id) -> void {
      if (!work.dirty_[id] || work.visited_[id] == 2)
        return;
      if (work.visited_[id] == 1)
        throw std::runtime_error("Cyclic parent graph");
      work.visited_[id] = 1;
      auto &node = state.nodes_[id];
      const auto *input = work.byId_[id];
      Transform parent = identity();
      if (node.parent != TransformState::noParent) {
        self(self, node.parent);
        if (!node.reset)
          parent = state.nodes_[node.parent].world;
      }
      if (input && input->write) {
        if (!finiteMatrix(input->value))
          throw std::runtime_error("Invalid input transform");
        if (input->authority == Authority::World) {
          node.world = input->value;
          node.local = localFromWorld(input->value, parent);
        } else {
          node.local = input->authority == Authority::Identity ? identity()
                                                               : input->value;
          node.world = product(node.local, parent);
        }
      } else {
        node.world = product(node.local, parent);
      }
      if (!finiteMatrix(node.local) || !finiteMatrix(node.world))
        throw std::runtime_error("Invalid resolved transform");
      work.visited_[id] = 2;
      ++state.resolved_;
    };
    for (NodeId id : work.affected_)
      resolve(resolve, id);
    // byId_ is set for every edit, dirty_/visited_ only within affected_.
    work.touched_.reserve(edits.size() + work.affected_.size());
    for (const auto &edit : edits) work.touched_.push_back(edit.id);
    work.touched_.insert(work.touched_.end(), work.affected_.begin(), work.affected_.end());
    work.sparse_ = true;
    return transaction;
  }
};
} // namespace ovr::scene
