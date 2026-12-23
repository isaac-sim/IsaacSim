// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "ovgl_scene.h"
#include "selection_identity.h"
#include <memory>
#include <span>
#include <string>
#include <vector>

namespace ovr { class InstanceFactors; }
namespace ovr::source {
class SceneReadContext;
// Committed factor ownership belongs to the collected scene, not the disposable
// read tracker below. Snapshot-only writers must invalidate it before publishing
// replacement world values. Borrowed shallow Scene views must not release it.
// Scene storage may also own a pending collection seed. These getters expose
// only committed factors; clear releases either form of ownership.
const ovr::InstanceFactors* pointInstanceFactors(const Scene&);
// Retained users keep the committed source alive across scene replacement;
// publication remains serialized by the renderer, as for the raw accessor.
std::shared_ptr<ovr::InstanceFactors> sharedPointInstanceFactors(const Scene&);
void clearPointInstanceFactors(Scene&) noexcept;
// Exact current doubles, cached in ScenePointInstance::world_xform itself.
// The returned view borrows that placement storage and remains valid until the
// collected scene is replaced/freed; later publication may change its values.
// Query/publication must be serialized. Resolving does not advance logical
// factor versions or discharge pending aggregate-bounds work.
std::span<const double, 16> pointInstanceWorld(const Scene&, uint32_t placement);
// Whole-cache proof for a serialized bulk read. Valid only until the next
// factor/scene mutation; avoids a per-row owner/version query on eager paths.
bool pointInstanceWorldsCurrent(const Scene&);
// Atomic full-cache recovery: stage all missing worlds before writing any.
// No temporary worlds are allocated when the complete cache is already current.
size_t resolvePointInstanceWorlds(const Scene&);
size_t pointInstanceWorldResolutions(const Scene&);

// Owned by one collected scene generation, used only for admitted transform
// refreshes with fixed selection/prototype membership. Reset on scene rebuild.
// No borrowed read groups survive refresh; the source pointer is identity only.
// Current input values are compared, never inferred from ordinals. A refused
// refresh leaves placement matrices unchanged and requires ordinary resync.
class PointInstanceTransforms {
public:
  struct Stats {
    size_t instancers{}, prototypes{}, composed{}, changed{}, decoded{}, reused{};
    // Source changes versus explicit reconstruction of retained typed locals.
    size_t localComposed{}, posesPrepared{}, localResolved{};
    size_t deferredWorlds{};
    size_t boundsPlacements{}, boundsBlocks{};
  };
  PointInstanceTransforms();
  ~PointInstanceTransforms();
  void reset();
  bool refresh(const SceneReadContext &, Scene &,
               const std::vector<ovr::scene::SelectionIdentity> &,
               bool &changed, std::string &error,
               std::vector<uint32_t> *changedPlacements = nullptr,
               bool deferBounds = false, bool deferWorlds = false,
               bool preferPacked = false, bool rawPoseInputs = false);
  // preferPacked retains immutable authored properties and static bindings for
  // eligible deferred worlds. It never overrides external local authority or
  // weakens finite-world validation; unsupported cases use the ordinary path.
  // Once adopted, packed authority survives profile changes and serves exact
  // CPU queries independently of whether that submission uses GPU composition.
  // rawPoseInputs is an internal GPU numerical-policy choice. Eligible raw
  // publications retain shape-checked bytes; CPU consumers must explicitly
  // validate before using them. It is independent of packed storage selection.
  // deferWorlds keeps admitted products in the committed factor source. The
  // changed-placement list remains empty; consumers use complete factor
  // coverage and pointInstanceWorld() for individual CPU queries. Cold seeding
  // and uncertified products retain exact finite validation before publication.
  // Resolves the current point envelope, including after tracker reset/failure.
  // Dirty state belongs to Scene so losing acceleration never loses correctness.
  void resolveBounds(Scene &);
  Stats stats() const;
  // Retained namespace membership, independent of current numerical pose
  // values. Available immediately from an unconsumed collection seed or from
  // a matching, ready refresh tracker; failure/reset cannot certify old data.
  // These queries require the same serialized scene ownership as refresh().
  bool prototypeLocalPathsReady(const Scene &) const noexcept;
  // Sorted unique mesh-to-prototype-root chains, inclusive. Missing namespace
  // intermediates are included (ordinary reads supply their default values),
  // as are ancestors above a current reset: reset edits must not change this
  // dependency set. No source reads or per-placement walks are performed.
  // Unavailable/invalid membership leaves output unchanged; allocation may
  // throw before publication. An empty point scene publishes an empty result.
  bool prototypeLocalPaths(const Scene &, std::vector<std::string> &output) const;
  // Absolute-world consumers for the retained point parents. These are source
  // instancer paths, not prototype or expanded placement identities.
  bool instancerWorldPaths(const Scene &, std::vector<std::string> &output) const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
} // namespace ovr::source
