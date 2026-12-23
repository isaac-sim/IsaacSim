// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "point_instance_transforms.h"
#include "point_instance_factors.h"
#include "point_instance_bounds.h"
#include "core/wall_profile.h"
#include "ovgl_point_instancer.h"
#include "source/point_instancer_context.h"
#include "source/point_instancer_data.h"
#include "source/point_instance_collection.h"
#include "source/point_instancer_update.h"
#include <algorithm>
#include <array>
#include <bit>
#include <cstring>
#include <limits>
#include <map>
#include <optional>
#include <stdexcept>
#include <tuple>
#include <type_traits>
#include <utility>

namespace ovr::source {
namespace {
struct FactorOwner {
  std::shared_ptr<ovr::InstanceFactors> factors;
  std::unique_ptr<PointInstanceCollection> collection;
  const SceneMesh* meshes{};
  ScenePointInstance* placements{};
  size_t meshCount{}, placementCount{};
  std::vector<ovr::InstanceFactors::WorldVersion> worlds;
  // Every raw world is valid through this version. Individual queries can
  // advance selected row stamps beyond it without another N-world allocation.
  ovr::InstanceFactors::Version allCurrent{};
  size_t resolved{};

  FactorOwner(std::shared_ptr<ovr::InstanceFactors> source, const Scene& scene)
      :factors(std::move(source)), meshes(scene.meshes), placements(scene.point_instances),
       meshCount(scene.nmeshes), placementCount(scene.npoint_instances),
       worlds(scene.npoint_instances) {}
  FactorOwner(std::unique_ptr<PointInstanceCollection> seed, const Scene& scene)
      :collection(std::move(seed)), meshes(scene.meshes), placements(scene.point_instances),
       meshCount(scene.nmeshes), placementCount(scene.npoint_instances) {}
  bool matches(const Scene& scene) const {
    return meshes==scene.meshes && placements==scene.point_instances &&
        meshCount==size_t(scene.nmeshes) && placementCount==scene.npoint_instances;
  }
  void validate(const Scene& scene) const {
    if (placements!=scene.point_instances || worlds.size()!=scene.npoint_instances ||
        factors->size()!=scene.npoint_instances)
      throw std::logic_error("Point-instance world cache membership changed");
  }
  bool current(size_t index, ovr::InstanceFactors::WorldVersion key) const {
    return worlds[index]==key ||
      (allCurrent.owner==key.owner && key.parentRevision<=allCurrent.revision &&
       key.localRevision<=allCurrent.revision && key.prototypeRevision<=allCurrent.revision &&
       key.sourceRevision<=allCurrent.revision);
  }
};
FactorOwner* factorOwner(const Scene& scene) {
  return static_cast<FactorOwner*>(scene.point_instance_factors);
}
}
void retainPointInstanceCollection(Scene& scene, std::unique_ptr<PointInstanceCollection> seed) {
  if (!seed || !seed->source || seed->inputs.size()!=seed->evidence.size() ||
      seed->localCount()!=scene.npoint_instances || seed->bindings.size()!=scene.npoint_instances ||
      (seed->storage==ovr::InstanceFactors::LocalStorage::Poses?!seed->locals.empty():!seed->poses.empty()))
    throw std::invalid_argument("Invalid collected point-instance seed");
  if (scene.point_instance_factors)
    throw std::logic_error("Point-instance collection already owns a transform source");
  auto next=std::make_unique<FactorOwner>(std::move(seed),scene);
  scene.point_instance_factors=next.release();
}
const ovr::InstanceFactors* pointInstanceFactors(const Scene& scene) {
  const auto* owner = factorOwner(scene);
  return owner ? owner->factors.get() : nullptr;
}
std::shared_ptr<ovr::InstanceFactors> sharedPointInstanceFactors(const Scene& scene) {
  const auto* owner = factorOwner(scene);
  return owner ? owner->factors : std::shared_ptr<ovr::InstanceFactors>{};
}
void clearPointInstanceFactors(Scene& scene) noexcept {
  delete factorOwner(scene);
  scene.point_instance_factors = nullptr;
}
std::span<const double, 16> pointInstanceWorld(const Scene& scene, uint32_t index) {
  if (index>=scene.npoint_instances || !scene.point_instances)
    throw std::out_of_range("Point-instance world outside scene");
  auto& placement=scene.point_instances[index];
  if (auto* owner=factorOwner(scene); owner && owner->factors) {
    owner->validate(scene);
    if (owner->allCurrent!=owner->factors->version()) {
      const auto key=owner->factors->worldVersion(index);
      if (!owner->current(index,key)) {
        const auto world=owner->factors->world(index);
        std::copy(world.begin(),world.end(),placement.world_xform);
        owner->worlds[index]=key;
        ++owner->resolved;
      }
    }
  }
  return placement.world_xform;
}
bool pointInstanceWorldsCurrent(const Scene& scene) {
  const auto* owner=factorOwner(scene);
  if (!owner || !owner->factors) return true;
  owner->validate(scene);
  return owner->allCurrent==owner->factors->version();
}
size_t resolvePointInstanceWorlds(const Scene& scene) {
  auto* owner=factorOwner(scene);
  if (!owner || !owner->factors) return 0;
  owner->validate(scene);
  const auto version=owner->factors->version();
  if (owner->allCurrent==version) return 0;
  struct Pending {
    uint32_t index;
    ovr::InstanceFactors::WorldVersion key;
    ovr::InstanceFactors::Transform world;
  };
  std::vector<Pending> pending;
  for (uint32_t i=0;i<scene.npoint_instances;++i) {
    const auto key=owner->factors->worldVersion(i);
    if (!owner->current(i,key))
      pending.push_back({i,key,owner->factors->world(i)});
  }
  // No allocation or arithmetic that can reject after publication starts.
  for (const auto& edit:pending) {
    std::copy(edit.world.begin(),edit.world.end(),scene.point_instances[edit.index].world_xform);
    owner->worlds[edit.index]=edit.key;
  }
  owner->resolved+=pending.size();
  owner->allCurrent=version;
  return pending.size();
}
size_t pointInstanceWorldResolutions(const Scene& scene) {
  const auto* owner=factorOwner(scene);
  return owner?owner->resolved:0;
}
namespace {
using Factors = ovr::scene::PointInstanceFactorState;
// A cheap sufficient certificate for the ordered four-term double products.
// For IEEE binary64, exponent bits E imply abs(x) < 2^(E-1022), including
// subnormals (E=0). P+L <= 3065 bounds the exact absolute four-term sum below
// 2^1023, leaving about 2x headroom for product/addition rounding in any mode.
// This proves only finiteness; GPU precision/orientation admission is separate.
unsigned maximumExponent(const double* matrix) {
  return pointInstanceFactorExponent(std::span<const double,16>(matrix,16));
}
bool finiteProduct(unsigned parent, unsigned local) {
  return std::numeric_limits<double>::is_iec559 &&
      std::numeric_limits<double>::digits==53 &&
      std::numeric_limits<double>::max_exponent==1024 &&
      parent<2047 && local<2047 && parent+local<=3065;
}
// Byte equality is a sufficient no-change proof for already validated inputs.
// Different encodings (including signed zero) still take the ordinary numeric
// per-row comparison below, preserving pose semantics without scalar walks of
// every unchanged float/quaternion component.
bool sameBytes(std::span<const std::byte> a, std::span<const std::byte> b) {
  return a.size() == b.size() && (a.data()==b.data() || a.empty() ||
      std::memcmp(a.data(), b.data(), a.size()) == 0);
}
bool sameBytes(ovr::PoseFloatView a, ovr::PoseFloatView b) {
  return sameBytes(a.bytes(),b.bytes());
}
bool sameBytes(ovr::PoseOrientationView a, ovr::PoseOrientationView b) {
  // Different packed encodings can represent equal values, but bytes cannot
  // prove that. The ordinary numeric comparison handles that case below.
  return (a.empty() && b.empty()) ||
      (a.storage()==b.storage() && sameBytes(a.bytes(),b.bytes()));
}
bool covers(const std::string &root, const char *path) {
  const std::string_view value(path);
  return value == root ||
         (value.starts_with(root) && value.size() > root.size() &&
          value[root.size()] == '/');
}
bool sameTopology(const PointInstancerData &a, const PointInstancerData &b) {
  return a.prototypes == b.prototypes &&
         a.prototype_indices == b.prototype_indices &&
         a.proto_indices == b.proto_indices && a.ids == b.ids &&
         a.masked_ids == b.masked_ids;
}
bool samePose(const PointInstancerPoseView& a, const PointInstancerPoseView& b,
              size_t i) {
  if (a.orientations.empty()!=b.orientations.empty()) return false;
  for (size_t c = 0; c < 3; ++c) {
    if (a.positions[i * 3 + c] != b.positions[i * 3 + c])
      return false;
    const float sa = a.scales.empty() ? 1 : a.scales[i * 3 + c];
    const float sb = b.scales.empty() ? 1 : b.scales[i * 3 + c];
    if (sa != sb)
      return false;
  }
  return (a.orientations.empty() ? PointOrientation{} : a.orientations[i]) ==
         (b.orientations.empty() ? PointOrientation{} : b.orientations[i]);
}
} // namespace

struct PointInstanceTransforms::Impl {
  using Group = PointInstanceCollection::Group;
  struct Edit {
    uint32_t placement;
    std::array<double, 16> world;
  };
  const SceneMesh *meshes{};
  const ScenePointInstance *placements{};
  ovstage_instance_t
      *source{}; // identity only; never dereferenced across refreshes
  size_t meshCount{}, placementCount{};
  bool ready{}, boundsTracked{};
  Factors::LocalStorage storage{Factors::LocalStorage::Matrices};
  Factors::Version factorVersion{};
  Stats stats;
  std::vector<PointInstancerData> inputs;
  std::vector<PointInstancerEvidence> evidence;
  std::vector<Group> groups;
  Factors::LocalStorage collectedStorage{Factors::LocalStorage::Matrices};
  std::vector<Factors::Transform> collectedLocals;
  std::vector<Factors::Pose> collectedPoses;
  std::vector<Factors::Binding> collectedBindings;
  std::vector<Edit> edits;
  std::vector<Factors::ParentEdit> parentEdits;
  std::vector<Factors::LocalEdit> localEdits;
  std::vector<Factors::PrototypeEdit> prototypeEdits;
  struct PoseBatch { size_t group{}, first{}; };
  std::vector<PoseBatch> poseBatches;
  std::vector<Factors::Range> poseRanges;
  ovr::scene::PointInstanceBounds bounds;
};

PointInstanceTransforms::PointInstanceTransforms() = default;
PointInstanceTransforms::~PointInstanceTransforms() = default;
void PointInstanceTransforms::reset() { impl_.reset(); }
PointInstanceTransforms::Stats PointInstanceTransforms::stats() const {
  return impl_ ? impl_->stats : Stats{};
}

bool PointInstanceTransforms::prototypeLocalPathsReady(const Scene& scene) const noexcept {
  if (!scene.npoint_instances) return true;
  if (impl_ && impl_->ready && impl_->source &&
      impl_->meshes==scene.meshes && impl_->placements==scene.point_instances &&
      impl_->meshCount==size_t(scene.nmeshes) && impl_->placementCount==scene.npoint_instances)
    return true;
  const auto* owner=factorOwner(scene);
  return owner && owner->matches(scene) && owner->collection && owner->collection->source;
}

namespace {
bool prototypeDependencyPaths(std::span<const PointInstancerData> inputs,
    std::span<const PointInstanceCollection::Group> groups, size_t placements,
    std::vector<std::string>& output) {
  std::vector<std::string> paths;
  size_t covered=0;
  for (const auto& group:groups) {
    if (group.instancer>=inputs.size() || group.localFirst!=covered ||
        group.rows.empty() || covered>placements || group.rows.size()>placements-covered)
      return false;
    const auto& input=inputs[group.instancer];
    if (group.target>=input.prototypes.size()) return false;
    const auto& root=input.prototypes[group.target];
    if (root.size()<2 || root.front()!='/' || root.back()=='/' ||
        root.find("//")!=std::string::npos || root.find_first_of(".[]{}")!=std::string::npos ||
        group.mesh.empty() || group.mesh.back()=='/' ||
        group.mesh.find("//")!=std::string::npos || group.mesh.find_first_of(".[]{}")!=std::string::npos ||
        (group.mesh!=root && !(group.mesh.size()>root.size() &&
            group.mesh.compare(0,root.size(),root)==0 && group.mesh[root.size()]=='/')))
      return false;
    // Exactly the namespace walk in prototype_relative_transform, but retain
    // the entire chain: a later reset edit may make an ancestor relevant.
    // Do not filter against collected mesh/prim membership. Missing namespace
    // intermediates still have observable default local/reset values.
    for (auto path=group.mesh;;) {
      paths.push_back(path);
      if (path==root) break;
      const auto slash=path.rfind('/');
      if (slash==std::string::npos || slash<root.size()) return false;
      path.resize(slash);
    }
    covered+=group.rows.size();
  }
  if (covered!=placements) return false;
  std::sort(paths.begin(),paths.end());
  paths.erase(std::unique(paths.begin(),paths.end()),paths.end());
  output.swap(paths);
  return true;
}
}

bool PointInstanceTransforms::prototypeLocalPaths(const Scene& scene,
    std::vector<std::string>& output) const {
  if (!prototypeLocalPathsReady(scene)) return false;
  if (!scene.npoint_instances) { output.clear();return true; }
  if (impl_ && impl_->ready && impl_->source &&
      impl_->meshes==scene.meshes && impl_->placements==scene.point_instances &&
      impl_->meshCount==size_t(scene.nmeshes) && impl_->placementCount==scene.npoint_instances)
    return prototypeDependencyPaths(impl_->inputs,impl_->groups,scene.npoint_instances,output);
  const auto& seed=*factorOwner(scene)->collection;
  return prototypeDependencyPaths(seed.inputs,seed.groups,scene.npoint_instances,output);
}

bool PointInstanceTransforms::instancerWorldPaths(const Scene& scene,
    std::vector<std::string>& output) const {
  if (!prototypeLocalPathsReady(scene)) return false;
  if (!scene.npoint_instances) { output.clear();return true; }
  const bool tracked=impl_ && impl_->ready && impl_->source &&
      impl_->meshes==scene.meshes && impl_->placements==scene.point_instances &&
      impl_->meshCount==size_t(scene.nmeshes) && impl_->placementCount==scene.npoint_instances;
  const auto& inputs=tracked?impl_->inputs:factorOwner(scene)->collection->inputs;
  std::vector<std::string> paths;
  paths.reserve(inputs.size());
  for (const auto& input:inputs) {
    if (input.path.size()<2 || input.path.front()!='/' || input.path.back()=='/' ||
        input.path.find("//")!=std::string::npos || input.path.find_first_of(".[]{}")!=std::string::npos)
      return false;
    paths.push_back(input.path);
  }
  if (paths.empty()) return false;
  std::sort(paths.begin(),paths.end());
  paths.erase(std::unique(paths.begin(),paths.end()),paths.end());
  output.swap(paths);
  return true;
}

void PointInstanceTransforms::resolveBounds(Scene &scene) {
  if (impl_) {
    impl_->stats.boundsPlacements = 0;
    impl_->stats.boundsBlocks = 0;
  }
  if (!scene.point_bounds_dirty) return;
  if (impl_ && impl_->boundsTracked && impl_->meshes == scene.meshes &&
      impl_->placements == scene.point_instances &&
      impl_->meshCount == size_t(scene.nmeshes) &&
      impl_->placementCount == scene.npoint_instances) {
    const auto work = impl_->bounds.refresh(scene);
    impl_->stats.boundsPlacements = work.placements;
    impl_->stats.boundsBlocks = work.blocks;
  } else {
    // Failed/reset trackers cannot use retained blocks, but the scene still
    // owns valid last-published matrices and the pending query obligation.
    ovr_refresh_point_instance_bounds(scene);
    if (impl_) impl_->stats.boundsPlacements = scene.npoint_instances;
  }
}

bool PointInstanceTransforms::refresh(
    const SceneReadContext &source, Scene &scene,
    const std::vector<ovr::scene::SelectionIdentity> &identities, bool &changed,
    std::string &error, std::vector<uint32_t> *changedPlacements, bool deferBounds,
    bool deferWorlds, bool preferPacked, bool rawPoseInputs) {
  ovr::detail::WallProfile profile("point-transform-refresh", source.readOrdinal());
  changed = false;
  if (changedPlacements) changedPlacements->clear();
  error.clear();
  auto fail = [&](const char *message) {
    error = message;
    reset();
    return false;
  };
  if (identities.size() != size_t(scene.nmeshes) + scene.npoint_instances ||
      scene.ngaussian_fields)
    return fail("Retained point-instance identities do not match the scene");
  if (!impl_ || impl_->meshes != scene.meshes ||
      impl_->placements != scene.point_instances ||
      impl_->meshCount != size_t(scene.nmeshes) ||
      impl_->placementCount != scene.npoint_instances ||
      impl_->source != source.sourceStage()) {
    impl_ = std::make_unique<Impl>();
    impl_->meshes = scene.meshes;
    impl_->placements = scene.point_instances;
    impl_->meshCount = scene.nmeshes;
    impl_->placementCount = scene.npoint_instances;
    impl_->source = source.sourceStage();
  }
  struct Guard {
    std::unique_ptr<Impl> &state;
    bool keep{};
    ~Guard() {
      if (!keep)
        state.reset();
    }
  } guard{impl_};
  auto &state = *impl_;
  state.stats = {};
  state.edits.clear();
  state.parentEdits.clear();
  state.localEdits.clear();
  state.prototypeEdits.clear();state.poseBatches.clear();state.poseRanges.clear();
  size_t remaining;
  if (!pointInstanceLimit(remaining))
    return fail(ovgl_point_instancer_last_error());
  if (!state.ready) {
    auto* owner=ovr::source::factorOwner(scene);
    if (owner && owner->collection && owner->matches(scene) &&
        owner->collection->source==source.sourceStage()) {
      const auto& seed=*owner->collection;
      // Validate the current collected identities before adopting acceleration.
      // The collector supplies the associations directly; no string maps or
      // prototype searches need to be reconstructed for every placement.
      size_t covered=0;
      for (const auto& group:seed.groups) {
        if (group.instancer>=seed.inputs.size() || group.localFirst!=covered ||
            covered>seed.localCount() || group.rows.size()>seed.localCount()-covered)
          return fail("Invalid collected point-instance group");
        const auto& input=seed.inputs[group.instancer];
        if (group.target>=input.prototypes.size())
          return fail("Invalid collected point-instance prototype");
        for (size_t rowIndex=0;rowIndex<group.rows.size();++rowIndex) {
          const auto& row=group.rows[rowIndex];
          if (row.placement>=scene.npoint_instances || row.input>=input.proto_indices.size())
            return fail("Invalid collected point-instance row");
          const auto& identity=identities[size_t(scene.nmeshes)+row.placement];
          const auto mesh=scene.point_instances[row.placement].prototype_mesh;
          const auto binding=seed.bindings[row.placement];
          if (!identity.pointInstance || identity.ownerPath!=input.path ||
              identity.instanceIndex!=row.input || identity.authoredInstanceId!=
                  (input.ids.empty()?int64_t(row.input):input.ids[row.input]) ||
              mesh>=uint32_t(scene.nmeshes) || !scene.meshes[mesh].path ||
              group.mesh!=scene.meshes[mesh].path || binding.parent!=group.instancer ||
              binding.local!=group.localFirst+rowIndex ||
              (seed.storage==Factors::LocalStorage::Poses &&
               seed.poses[binding.local].prototype!=size_t(&group-seed.groups.data())) ||
              (rowIndex && group.rows[rowIndex-1].input>=row.input))
            return fail("Collected point-instance identity changed");
        }
        covered+=group.rows.size();
      }
      if (covered!=scene.npoint_instances)
        return fail("Incomplete collected point-instance seed");
      auto seedOwner=std::move(owner->collection);
      state.inputs=std::move(seedOwner->inputs);
      state.evidence=std::move(seedOwner->evidence);
      state.groups=std::move(seedOwner->groups);
      state.collectedLocals=std::move(seedOwner->locals);
      state.collectedPoses=std::move(seedOwner->poses);state.collectedStorage=seedOwner->storage;
      state.collectedBindings=std::move(seedOwner->bindings);
      state.ready=true;
    }
  }
  // Decide numerical authority before reading any payload. External generic
  // edits remain authoritative and must never be replaced by raw source rows.
  const auto previousFactors=sharedPointInstanceFactors(scene);
  const bool existingRaw=previousFactors &&
      previousFactors->localStorage()==Factors::LocalStorage::RawAuthoredRows;
  bool sourceOwned=!previousFactors;
  if(previousFactors && state.ready && previousFactors->version().owner==state.factorVersion.owner &&
      previousFactors->size()==scene.npoint_instances && previousFactors->localCount()==scene.npoint_instances &&
      previousFactors->parentCount()==state.inputs.size() &&
      previousFactors->localStorage()!=Factors::LocalStorage::Matrices) {
    Factors::Changes edits;
    sourceOwned=previousFactors->version()==state.factorVersion ||
        (previousFactors->changesSince(state.factorVersion,edits) && edits.locals.empty() &&
         edits.prototypes.empty() && edits.sources.empty());
  }
  const bool captureRaw=rawPoseInputs && preferPacked && deferBounds && deferWorlds &&
      detail::instancePoseSourceSupported() && sourceOwned;
  const auto readPolicy=captureRaw?PointPoseReadPolicy::RawGpu:PointPoseReadPolicy::Validated;
  std::vector<PointInstancerData> next;
  std::vector<uint8_t> reused(state.inputs.size());
  std::vector<uint8_t> partial(state.inputs.size());
  std::vector<PointInstancerUpdate> poseUpdates(state.inputs.size());
  std::vector<std::optional<PointInstancerEvidence>> evidenceUpdates(state.inputs.size());
  if (!state.ready) {
    // Resolve string/prototype/identity associations once per scene generation.
    std::map<std::string, size_t> instancers;
    std::map<std::tuple<size_t, size_t, uint32_t>, size_t> groups;
    for (uint32_t i = 0; i < scene.npoint_instances; ++i) {
      const auto &identity = identities[size_t(scene.nmeshes) + i];
      const auto mesh = scene.point_instances[i].prototype_mesh;
      if (!identity.pointInstance || mesh >= uint32_t(scene.nmeshes) ||
          !scene.meshes[mesh].path)
        return fail("Invalid retained point-instance prototype");
      auto [entry, inserted] =
          instancers.try_emplace(identity.ownerPath, next.size());
      if (inserted) {
        next.emplace_back();
        state.evidence.emplace_back(source);
        if (!readPointInstancer(source, identity.ownerPath, next.back(),
                                remaining, &state.evidence.back(),readPolicy))
          return fail(ovgl_point_instancer_last_error());
        state.evidence.back().seal();
        ++state.stats.decoded;
      }
      const auto owner = entry->second;
      const auto &input = next[owner];
      const auto index = identity.instanceIndex;
      if (index >= input.proto_indices.size() ||
          identity.authoredInstanceId !=
              (input.ids.empty() ? int64_t(index) : input.ids[index]))
        return fail("Retained point-instance authored identity changed");
      size_t target = 0;
      for (; target < input.prototypes.size(); ++target)
        if (input.prototype_indices[target] == input.proto_indices[index] &&
            covers(input.prototypes[target], scene.meshes[mesh].path))
          break;
      if (target == input.prototypes.size())
        return fail("Retained point-instance prototype membership changed");
      auto [group, first] = groups.try_emplace(
          std::make_tuple(owner, target, mesh), state.groups.size());
      if (first) {
        Impl::Group value;
        value.instancer = owner;
        value.target = target;
        value.mesh = scene.meshes[mesh].path;
        state.groups.push_back(std::move(value));
      }
      state.groups[group->second].rows.push_back({index, i});
    }
    uint32_t localFirst = 0;
    for (auto &group : state.groups) {
      std::sort(group.rows.begin(), group.rows.end(),
                [](auto a, auto b) { return a.input < b.input; });
      // Source groups retain contiguous local-factor ranges. Placement identity
      // and storage order are independent; neither CPU nor GPU publication needs
      // to adopt the other's traversal order.
      group.localFirst = localFirst;
      localFirst += uint32_t(group.rows.size());
    }
  } else {
    next.resize(state.inputs.size());
    for (size_t i = 0; i < next.size(); ++i) {
      if (state.evidence[i].topology.matches(source)) {
        // Unchanged topology and pose properties stay in their current owner.
        // The overlay owns only newly decoded arrays until publication succeeds.
        if (!readPointInstancerPoseUpdate(source,state.inputs[i],state.evidence[i],
                                         poseUpdates[i],remaining,readPolicy))
          return fail(ovgl_point_instancer_last_error());
        partial[i]=true;
        reused[i]=!poseUpdates[i].decoded();
        if (reused[i]) ++state.stats.reused;
        else ++state.stats.decoded;
      } else {
        evidenceUpdates[i].emplace(source);
        if (!readPointInstancer(source, state.inputs[i].path, next[i], remaining, &*evidenceUpdates[i],readPolicy))
          return fail(ovgl_point_instancer_last_error());
        if (!sameTopology(next[i], state.inputs[i]))
          return fail("Point-instance topology changed during transform refresh");
        evidenceUpdates[i]->seal();
        ++state.stats.decoded;
      }
    }
  }
  const auto inputAt=[&](size_t index)->const PointInstancerData& {
    return state.ready && partial[index]?state.inputs[index]:next[index];
  };
  const auto poseAt=[&](size_t index) {
    return state.ready && partial[index]?poseUpdates[index].view(state.inputs[index])
        :pointInstancerPoseView(next[index]);
  };
  const auto worldAt=[&](size_t index)->const double* {
    return state.ready && partial[index]?poseUpdates[index].world.data():next[index].world;
  };
  const auto publishInputs=[&] {
    if (!state.ready) state.inputs = std::move(next);
    else for (size_t i = 0; i < next.size(); ++i) {
      if (partial[i]) poseUpdates[i].commit(state.inputs[i],state.evidence[i]);
      else {
        state.inputs[i]=std::move(next[i]);
        state.evidence[i]=std::move(*evidenceUpdates[i]);
      }
    }
  };
  profile.mark("inputs");
  state.stats.instancers = next.size();
  // Packed publication is property-sized work. Try it before the legacy
  // per-authored-row comparison and per-expanded-local pose construction.
  const auto publishPacked=[&]() -> std::optional<bool> {
    auto current=sharedPointInstanceFactors(scene);
    // Storage authority is independent of the current GPU profile. Exact CPU
    // consumers can retain packed rows across lit/strict/debug submissions.
    const bool existingPacked=current && (current->localStorage()==Factors::LocalStorage::AuthoredRows ||
        current->localStorage()==Factors::LocalStorage::RawAuthoredRows);
    if((!preferPacked && !existingPacked) || !deferWorlds || !detail::instancePoseSourceSupported()) return {};
    const bool fixed=state.ready && current && current->version().owner==state.factorVersion.owner &&
        current->size()==scene.npoint_instances && current->localCount()==scene.npoint_instances &&
        current->parentCount()==next.size();
    if(current && (!fixed || current->localStorage()==Factors::LocalStorage::Matrices)) return {};
    const bool external=fixed && current->version()!=state.factorVersion;
    Factors::Changes externalEdits;
    if(external && (!current->changesSince(state.factorVersion,externalEdits) ||
        !externalEdits.locals.empty() || !externalEdits.prototypes.empty() || !externalEdits.sources.empty()))
      return {}; // Ordinary recovery preserves independently published locals.
    const auto targetStorage=captureRaw?Factors::LocalStorage::RawAuthoredRows:Factors::LocalStorage::AuthoredRows;
    const bool retained=fixed && current->localStorage()==targetStorage;
    if(retained && (current->packedSourceCount()!=next.size() ||
                   current->prototypes().size()!=state.groups.size())) return {};
    std::vector<Factors::Transform> parents(next.size()),prototypes(state.groups.size());
    std::vector<Factors::ParentEdit> parentEdits;
    std::vector<Factors::PrototypeEdit> prototypeEdits;
    std::vector<unsigned> localExponents(state.groups.size());
    for(size_t i=0;i<next.size();++i) {
      const bool sourceChanged=!state.ready || std::memcmp(state.inputs[i].world,worldAt(i),16*sizeof(double));
      const auto* parent=fixed && !sourceChanged?current->parents()[i].data():worldAt(i);
      std::copy_n(parent,16,parents[i].begin());
      if(retained && sourceChanged) parentEdits.push_back({uint32_t(i),parents[i]});
    }
    for(size_t i=0;i<state.groups.size();++i) {
      const auto& group=state.groups[i];const auto& input=inputAt(group.instancer);
      if(!pointPrototypeTransform(source,input.prototypes[group.target],group.mesh,prototypes[i].data()))
        return fail(ovgl_point_instancer_last_error());
      if(!captureRaw && (!detail::instancePoseFloatEnvelopeExponent(maximumExponent(prototypes[i].data()),localExponents[i]) ||
         !finiteProduct(maximumExponent(parents[group.instancer].data()),localExponents[i])))
        return {}; // Extreme worlds retain exact per-row validation before publication.
      if(retained && std::memcmp(prototypes[i].data(),group.relative.data(),sizeof(group.relative)))
        prototypeEdits.push_back({uint32_t(i),prototypes[i]});
    }
    auto share=[](const PointFloatProperty& property)->Factors::PoseBytes {
      const auto& owner=property.attribute();
      return owner?owner->bytes.sharedOwner():Factors::PoseBytes{};
    };
    auto descriptor=[&](size_t i) {
      const auto& input=inputAt(i);
      const bool overlay=state.ready && partial[i];
      const auto& positions=overlay && poseUpdates[i].positions?*poseUpdates[i].positions:input.positions;
      const auto& scales=overlay && poseUpdates[i].scales?*poseUpdates[i].scales:input.scales;
      const auto& orientations=overlay && poseUpdates[i].orientations?*poseUpdates[i].orientations:input.orientations;
      Factors::PackedPoseSource result{share(positions),share(scales),{}};
      result.positionsAnalysis=positions.analysis();result.scalesAnalysis=scales.analysis();
      if(!orientations.empty()) {
        result.orientationStorage=orientations.view().storage();
        if(result.orientationStorage!=ovr::PoseOrientationView::Storage::Double) {
          const auto& owner=orientations.attribute();result.orientations=owner->bytes.sharedOwner();
          result.orientationsAnalysis=orientations.analysis();
        } else if(retained && sameBytes(orientations.view(),state.inputs[i].orientations.view()) &&
                  current->packedSourceBytes(i).orientationStorage==result.orientationStorage) {
          result.orientations=current->packedSourceBytes(i).orientations;
        } else {
          // Exceptional source-time conversions own frozen doubles. This rare
          // compatibility payload is packed once, not once per placement.
          auto bytes=std::make_shared<std::vector<uint8_t>>(orientations.bytes().size());
          std::memcpy(bytes->data(),orientations.bytes().data(),bytes->size());
          result.orientations=std::move(bytes);
        }
      }
      return result;
    };
    const auto rawDescriptor=[&](size_t i) {
      const auto value=descriptor(i);
      return Factors::RawPoseSource{value.positions,value.scales,value.orientations,value.orientationStorage};
    };
    std::unique_ptr<FactorOwner> replacement;
    Factors::Transaction update;
    try {
      if(!retained) {
        std::vector<Factors::PackedLocalBinding> locals(scene.npoint_instances);
        std::vector<Factors::Binding> placements(scene.npoint_instances);
        for(size_t i=0;i<state.groups.size();++i) {
          const auto& group=state.groups[i];
          for(size_t row=0;row<group.rows.size();++row) {
            const auto local=group.localFirst+uint32_t(row);
            locals[local]={uint32_t(group.instancer),group.rows[row].input,uint32_t(i)};
            placements[group.rows[row].placement]={uint32_t(group.instancer),local};
          }
        }
        auto factors=std::make_shared<Factors>();
        Factors::Transaction seed;
        if(captureRaw) {
          std::vector<Factors::RawPoseSource> sources;sources.reserve(next.size());
          for(size_t i=0;i<next.size();++i)sources.push_back(rawDescriptor(i));
          seed=factors->prepareRawPoseSeed(parents,prototypes,sources,locals,placements);
        } else {
          std::vector<Factors::PackedPoseSource> sources;sources.reserve(next.size());
          for(size_t i=0;i<next.size();++i)sources.push_back(descriptor(i));
          seed=factors->preparePackedPoseSeed(parents,prototypes,sources,locals,placements);
        }
        if(!factors->commit(std::move(seed))) return fail("Packed point-instance seed changed generation");
        replacement=std::make_unique<FactorOwner>(std::move(factors),scene);
      } else if(captureRaw) {
        std::vector<Factors::RawSourceEdit> sources;
        for(size_t i=0;i<next.size();++i) if(!reused[i]) sources.push_back({uint32_t(i),rawDescriptor(i)});
        update=current->prepareRawPoseUpdate(parentEdits,prototypeEdits,sources);
      } else {
        std::vector<Factors::PackedSourceEdit> sources;
        for(size_t i=0;i<next.size();++i) if(!reused[i]) sources.push_back({uint32_t(i),descriptor(i)});
        update=current->preparePackedPoseUpdate(parentEdits,prototypeEdits,sources);
      }
    } catch(const std::invalid_argument&) {
      return fail("Invalid retained packed point-instance transform");
    }
    const bool logicalChange=external || replacement || update.changed();
    if(replacement) {
      clearPointInstanceFactors(scene);scene.point_instance_factors=replacement.release();
      current=sharedPointInstanceFactors(scene);
    } else if(!current->commit(std::move(update)))
      return fail("Packed point-instance publication lost its generation");
    // All fallible preparation finished. The raw cache remains lazy and shares
    // the factor owner's source/prototype revisions, including initial adoption.
    state.factorVersion=current->version();state.storage=current->localStorage();
    std::vector<Factors::Transform>().swap(state.collectedLocals);
    std::vector<Factors::Pose>().swap(state.collectedPoses);
    std::vector<Factors::Binding>().swap(state.collectedBindings);
    publishInputs();
    for(size_t i=0;i<state.groups.size();++i) {
      state.groups[i].relative=prototypes[i];state.groups[i].localExponent=captureRaw?2047:localExponents[i];
      state.groups[i].maximumPosition=state.groups[i].maximumScale=std::numeric_limits<float>::max();
    }
    state.stats.prototypes=state.groups.size();
    state.stats.deferredWorlds=logicalChange?scene.npoint_instances:0;
    changed=logicalChange;
    if(changed) {
      scene.point_bounds_dirty=scene.bounds_dirty=1;
      state.bounds.invalidate();state.boundsTracked=false;
    }
    profile.mark("packed-source-publication");
    if(profile.enabled())
      std::fprintf(stderr,"OVRPOSE id=%llu storage=%s poses_prepared=0 authored_poses_prepared=0 "
          "locals_composed=0 locals_resolved=0 worlds_composed=0 worlds_deferred=%zu\n",
          static_cast<unsigned long long>(source.readOrdinal()),captureRaw?"raw_authored_rows":"authored_rows",state.stats.deferredWorlds);
    if(!deferBounds) resolveBounds(scene);
    state.ready=true;guard.keep=true;return true;
  };
  if(const auto packed=publishPacked();packed.has_value()) return *packed;
  // Raw capture may not fall through into CPU finite-envelope shortcuts. All
  // source ownership gates were checked before reads; a failed raw publication
  // requires ordinary resync instead of interpreting unchecked values here.
  if(captureRaw) return fail("Raw point-instance publication requires source resync");
  if(existingRaw && state.ready && previousFactors->version().owner==state.factorVersion.owner) {
    try { previousFactors->validateAuthoredSources(); }
    catch(const std::invalid_argument&) { return fail("Invalid raw point-instance CPU fallback"); }
  }
  std::vector<uint8_t> worldChanged(next.size(), !state.ready);
  std::vector<uint8_t> orientationsUnchanged(next.size());
  std::vector<std::vector<uint32_t>> poseChanges(next.size());
  if (state.ready)
    for (size_t i = 0; i < next.size(); ++i) {
      auto &old = state.inputs[i];
      const auto input=poseAt(i);
      const auto previous=pointInstancerPoseView(old);
      // Reuse normalization only when the complete orientation property is
      // unchanged. Retained overlays prove this by span identity; newly read
      // equal arrays use one byte comparison per instancer. Mixed-motion rows
      // then take ordinary construction without per-row orientation checks.
      orientationsUnchanged[i]=sameBytes(previous.orientations,input.orientations);
      worldChanged[i] =
          std::memcmp(old.world, worldAt(i), sizeof(old.world)) != 0;
      if (reused[i]) continue;
      if (!sameBytes(previous.positions, input.positions) ||
           !sameBytes(previous.scales, input.scales) ||
           !orientationsUnchanged[i])
        for (uint32_t row = 0; row < inputAt(i).proto_indices.size(); ++row)
          if (!samePose(previous, input, row))
            poseChanges[i].push_back(row);
    }
  profile.mark("pose-comparison");
  const auto factorOwner = sharedPointInstanceFactors(scene);
  auto* factors = factorOwner.get();
  const auto* worldCache=ovr::source::factorOwner(scene);
  const bool rawWorldsCurrent=!factors || !worldCache || worldCache->allCurrent==factors->version();
  const bool fixedOwner=state.ready && factors && factors->version().owner==state.factorVersion.owner &&
      factors->size()==scene.npoint_instances && factors->localCount()==scene.npoint_instances &&
      factors->parentCount()==next.size();
  const bool externalChange=fixedOwner && factors->version()!=state.factorVersion;
  Factors::Changes externalChanges;
  const bool externalHistory=!externalChange || factors->changesSince(state.factorVersion,externalChanges);
  const bool externalLocals=externalChange && (!externalHistory ||
      !externalChanges.locals.empty() || !externalChanges.prototypes.empty() || !externalChanges.sources.empty());
  if (externalChange && !externalHistory) {
    // Generic compatibility conversion preserves membership. An arbitrary
    // external reseed may not; do not apply authored row edits to a new map.
    const auto parents=factors->parentIndices(),locals=factors->localIndices();
    for (const auto& group:state.groups)
      for (size_t i=0;i<group.rows.size();++i) {
        const auto placement=group.rows[i].placement;
        if (parents[placement]!=group.instancer || locals[placement]!=group.localFirst+i)
          return fail("Externally changed point-instance membership requires resync");
      }
  }
  const size_t collectedCount=state.collectedStorage==Factors::LocalStorage::Poses
      ?state.collectedPoses.size():state.collectedLocals.size();
  const bool collected=!fixedOwner && collectedCount==scene.npoint_instances &&
      state.collectedBindings.size()==scene.npoint_instances && collectedCount;
  // A matrix owner may contain locals frozen in another FP environment or
  // explicit generic edits. Keep it matrix-backed until ordinary replacement.
  const bool typed=!externalLocals && detail::instancePoseSourceSupported() &&
      (!fixedOwner || factors->localStorage()==Factors::LocalStorage::Poses) &&
      (!collected || state.collectedStorage==Factors::LocalStorage::Poses);
  const auto storage=typed?Factors::LocalStorage::Poses:Factors::LocalStorage::Matrices;
  const bool replaceFactors=!fixedOwner || factors->localStorage()!=storage ||
      (typed && factors->prototypes().size()!=state.groups.size());
  const bool convertLocalTable=replaceFactors && !typed &&
      ((fixedOwner && factors->localStorage()!=Factors::LocalStorage::Matrices) ||
       (collected && state.collectedStorage==Factors::LocalStorage::Poses));
  const bool recoverMatrixEnvelope=fixedOwner && !typed && !convertLocalTable &&
      (state.storage!=Factors::LocalStorage::Matrices || externalLocals);
  const bool seedFromAuthored=replaceFactors && !collected && !convertLocalTable;
  // A failed raw publication may leave numerically invalid committed rows.
  // Full cold reconstruction owns every new world; the discarded authority is
  // neither a comparison oracle nor a prerequisite for publishing its repair.
  const bool replaceRawSnapshot=seedFromAuthored && existingRaw;
  const auto retainedLocals=factors?factors->locals():std::span<const Factors::Transform>{};
  const auto retainedPoses=factors?factors->poses():std::span<const Factors::Pose>{};
  std::vector<Factors::Transform> initialParents,initialLocals;
  std::vector<Factors::Pose> initialPoses;
  std::vector<Factors::Binding> initialBindings;
  if (replaceFactors) {
    initialParents.resize(next.size());
    if (collected) initialBindings=std::move(state.collectedBindings);
    else initialBindings.resize(scene.npoint_instances);
    if (typed) {
      if (collected) initialPoses=std::move(state.collectedPoses);
      else initialPoses.resize(scene.npoint_instances);
    } else {
      if (collected && !convertLocalTable) initialLocals=std::move(state.collectedLocals);
      else initialLocals.resize(scene.npoint_instances);
    }
  }
  const bool keepWorldsLazy=deferWorlds && (!replaceFactors || collected || convertLocalTable);
  std::vector<unsigned> parentExponents(next.size());
  std::vector<const double*> parentMatrices(next.size());
  for (size_t i=0;i<next.size();++i) {
    const auto* inputWorld=worldAt(i);
    // Retained parent edits remain authoritative until this source changes
    // that parent. Both finite bounds and exact fallback use the same record.
    const auto* parent=fixedOwner && !worldChanged[i]?factors->parents()[i].data():inputWorld;
    parentMatrices[i]=parent;
    if (keepWorldsLazy) parentExponents[i]=maximumExponent(parent);
    if (replaceFactors) std::copy_n(parent,16,initialParents[i].begin());
    else if (worldChanged[i]) {
      Factors::ParentEdit edit{uint32_t(i),{}};
      std::copy_n(inputWorld,16,edit.value.begin());state.parentEdits.push_back(edit);
    }
  }
  std::vector<std::array<double,16>> relatives(state.groups.size());
  std::vector<unsigned> localExponents(state.groups.size());
  bool prototypeSourceChanged=false;
  struct GroupWork {
    PointInstancerPoseView pose,previousPose;
    unsigned prototypeExponent{};
    bool prototypeChanged{},floatEnvelopeSafe{};
  };
  std::vector<GroupWork> work(state.groups.size());
  const auto compose=[&](size_t i,size_t index,bool poseChanged,Factors::Pose* generated=nullptr) {
      auto& group=state.groups[i];
      const auto& inputPose=work[i].pose;
      auto& relative=relatives[i];
      auto& localExponent=localExponents[i];
      const bool prototypeChanged=work[i].prototypeChanged;
      const bool floatEnvelopeSafe=work[i].floatEnvelopeSafe;
      const unsigned prototypeExponent=work[i].prototypeExponent;
      const auto& row=group.rows[index];
      const auto localIndex=group.localFirst+uint32_t(index);
      if (replaceFactors) initialBindings[row.placement]={uint32_t(group.instancer),localIndex};
      const bool localChanged=poseChanged || prototypeChanged;
      Factors::Transform changedLocal;
      const Factors::Transform* local=nullptr;
      Factors::Pose changedPose;
      unsigned exponent=group.localExponent;
      if (typed) {
        const Factors::Pose* pose=nullptr;
        if (poseChanged) {
          auto& prepared=generated?*generated:changedPose;
          // Only an unchanged source-owned typed table can supply normalized
          // orientation bytes. External local/prototype edits and unsupported
          // caller arithmetic already selected matrix recovery above.
          const bool valid=replaceFactors || !orientationsUnchanged[group.instancer]
              ?pointInstancePose(inputPose,uint32_t(i),row.input,prepared)
              :pointInstancePoseUpdate(inputPose,work[i].previousPose,uint32_t(i),row.input,
                                       retainedPoses[localIndex],prepared);
          if (!valid) return false;
          ++state.stats.posesPrepared;
          if (!floatEnvelopeSafe) includePointInstancePose(group,prepared);
          if (replaceFactors) initialPoses[localIndex]=prepared;
          pose=&prepared;
        } else pose=replaceFactors?&initialPoses[localIndex]:&retainedPoses[localIndex];
        if (floatEnvelopeSafe) {
          ++state.stats.deferredWorlds;return true;
        }
        const bool bounded=detail::instancePoseLocalExponent(prototypeExponent,*pose,exponent);
        if (bounded && keepWorldsLazy && finiteProduct(parentExponents[group.instancer],exponent)) {
          ++state.stats.deferredWorlds;return true;
        }
        if (!detail::composeInstancePose(relative,*pose,changedLocal)) return false;
        if (localChanged) ++state.stats.localComposed;
        else ++state.stats.localResolved;
        local=&changedLocal;exponent=maximumExponent(changedLocal.data());
      } else {
        if (localChanged) {
          ++state.stats.localComposed;
          if (!pointInstanceLocalTransform(inputPose,relative.data(),row.input,changedLocal.data())) return false;
          if (replaceFactors) initialLocals[localIndex]=changedLocal;
          else state.localEdits.push_back({localIndex,changedLocal});
          local=&changedLocal;
        } else if (convertLocalTable) {
          // Preserve frozen local bytes when only the caller FP mode changed.
          // Changed source poses/prototypes above still use ordinary caller math.
          if (fixedOwner) changedLocal=factors->localMatrix(localIndex);
          else if (!detail::composeSealedInstancePose(group.relative,state.collectedPoses[localIndex],changedLocal))
            return false;
          ++state.stats.localResolved;
          initialLocals[localIndex]=changedLocal;local=&changedLocal;
        } else local=replaceFactors?&initialLocals[localIndex]:&retainedLocals[localIndex];
        exponent=maximumExponent(local->data());localExponent=std::max(localExponent,exponent);
      }
      if (keepWorldsLazy && finiteProduct(parentExponents[group.instancer],exponent)) {
        ++state.stats.deferredWorlds;return true;
      }
      ++state.stats.composed;
      Impl::Edit edit{row.placement,{}};
      if (!pointInstanceWorldTransform(local->data(),parentMatrices[group.instancer],edit.world.data())) return false;
      if(replaceRawSnapshot) {
        state.edits.push_back(edit);return true;
      }
      Factors::Transform previousWorld;
      const double* previous=scene.point_instances[row.placement].world_xform;
      if (!rawWorldsCurrent) {
        previousWorld=factors->world(row.placement);previous=previousWorld.data();
      }
      if (std::memcmp(previous,edit.world.data(),sizeof(edit.world))!=0) state.edits.push_back(edit);
      return true;
    };
  for (size_t i=0;i<state.groups.size();++i) {
    auto& group=state.groups[i];
    const auto& input=inputAt(group.instancer);
    work[i].pose=poseAt(group.instancer);
    if(typed && !replaceFactors)
      work[i].previousPose=pointInstancerPoseView(state.inputs[group.instancer]);
    auto& relative=relatives[i];
    if (!pointPrototypeTransform(source,input.prototypes[group.target],group.mesh,relative.data()))
      return fail(ovgl_point_instancer_last_error());
    ++state.stats.prototypes;
    const bool prototypeChanged=work[i].prototypeChanged=relative!=group.relative;
    prototypeSourceChanged|=prototypeChanged;
    if (typed && !replaceFactors && prototypeChanged)
      state.prototypeEdits.push_back({uint32_t(i),relative});
    if (typed && seedFromAuthored) {group.maximumScale=1;group.maximumPosition=0;}
    const bool localAll=seedFromAuthored || (!typed && prototypeChanged);
    const bool all=worldChanged[group.instancer] || localAll || (typed && prototypeChanged) ||
        convertLocalTable || recoverMatrixEnvelope || externalChange;
    auto& localExponent=localExponents[i];
    localExponent=typed?pointInstanceGroupExponent(group,relative)
        :(localAll || convertLocalTable || recoverMatrixEnvelope)?0:group.localExponent;
    const unsigned prototypeExponent=work[i].prototypeExponent=maximumExponent(relative.data());
    unsigned floatEnvelopeExponent{};
    const bool floatEnvelopeSafe=work[i].floatEnvelopeSafe=typed && keepWorldsLazy &&
        detail::instancePoseFloatEnvelopeExponent(prototypeExponent,floatEnvelopeExponent) &&
        finiteProduct(parentExponents[group.instancer],floatEnvelopeExponent);
    if (floatEnvelopeSafe) {
      // Source normalization produces finite |q|<=2. This one proof covers all
      // finite source positions/scales, so changed rows need no exponent walk
      // or running maximum. Keep a conservative envelope for later motion of
      // this parent/prototype; an extreme future value takes the tight fallback.
      group.maximumScale=group.maximumPosition=std::numeric_limits<float>::max();
      localExponent=floatEnvelopeExponent;
    }
    const auto schedule=[&](size_t first,size_t count) {
      if(!count) return;
      const size_t local=group.localFirst+first;
      if(!state.poseBatches.empty() && state.poseBatches.back().group==i &&
         state.poseRanges.back().first+state.poseRanges.back().count==local)
        state.poseRanges.back().count+=count;
      else {
        state.poseBatches.push_back({i,first});state.poseRanges.push_back({local,count});
      }
    };
    const auto visit=[&](size_t index,bool poseChanged) {
      if(typed && !replaceFactors && poseChanged) {schedule(index,1);return true;}
      return compose(i,index,poseChanged);
    };
    const auto changedLocals=[&] {
      size_t visited=0;
      // The source comparison emits unique row IDs. Complete coverage means
      // every row in this mesh group changed, including repeated placements
      // and groups containing only a subset of the authored instance rows.
      // Visit those rows directly instead of rescanning the instancer's full
      // change list separately for every prototype mesh.
      if (poseChanges[group.instancer].size()==input.proto_indices.size()) {
        for (size_t index=0;index<group.rows.size();++index) {
          if (!visit(index,true)) return std::pair{false,visited};
          ++visited;
        }
        return std::pair{true,visited};
      }
      auto row=group.rows.begin();
      for (const auto inputIndex:poseChanges[group.instancer]) {
        if (row!=group.rows.end() && row->input<inputIndex)
          row=std::lower_bound(row,group.rows.end(),inputIndex,
              [](const auto& value,uint32_t index){return value.input<index;});
        for (;row!=group.rows.end() && row->input==inputIndex;++row) {
          if (!visit(size_t(row-group.rows.begin()),true)) return std::pair{false,visited};
          ++visited;
        }
      }
      return std::pair{true,visited};
    };
    if(typed && !replaceFactors && poseChanges[group.instancer].size()==input.proto_indices.size()) {
      // Dense source edits already prove complete membership. Enqueue a whole
      // mesh group without walking its rows just to manufacture work indices.
      schedule(0,group.rows.size());
    } else if (all && !localAll && !convertLocalTable && !recoverMatrixEnvelope && keepWorldsLazy &&
        finiteProduct(parentExponents[group.instancer],localExponent)) {
      // Parent/prototype motion reuses the group's pose envelope. Only actual
      // authored pose edits visit records, never all dependent CPU matrices.
      const auto [valid,visited]=changedLocals();
      if (!valid) return fail("Invalid retained point-instance world transform");
      state.stats.deferredWorlds+=group.rows.size()-visited;
    } else if (all) {
      const auto& poses=poseChanges[group.instancer];auto pose=poses.begin();
      for (size_t index=0;index<group.rows.size();++index) {
        const auto& row=group.rows[index];
        while (pose!=poses.end() && *pose<row.input) ++pose;
        if (!visit(index,seedFromAuthored || (pose!=poses.end() && *pose==row.input)))
          return fail("Invalid retained point-instance world transform");
      }
    } else if (!changedLocals().first) return fail("Invalid retained point-instance world transform");
    if (typed) localExponent=pointInstanceGroupExponent(group,relative);
  }
  profile.mark(typed?(replaceFactors?"pose-preparation":"pose-scheduling"):"prototype-composition");
  // Generated poses still need their numerical certificates. Complete every
  // callback, validation and allocation before publishing factors or raw worlds.
  std::unique_ptr<FactorOwner> replacement;
  Factors::Transaction factorUpdate;
  size_t authoredPosesPrepared=0;
  const bool hasUpdates=!state.parentEdits.empty() || (typed
      ?!state.prototypeEdits.empty() || !state.poseRanges.empty():!state.localEdits.empty());
  if (replaceFactors) {
    auto nextFactors = std::make_shared<Factors>();
    if (typed) nextFactors->seedPoses(initialParents,relatives,initialPoses,initialBindings);
    else nextFactors->seed(initialParents, initialLocals, initialBindings);
    replacement = std::make_unique<FactorOwner>(std::move(nextFactors),scene);
  } else if (hasUpdates) {
    if(typed) {
      // Core-owned authored construction combines normalization, validation and
      // staging. The source's group certificate already covers every finite
      // pose's complete world product. Eager/extreme worlds still need compose,
      // and unchanged authored orientations retain the existing reuse path.
      const bool authored=!state.poseBatches.empty() &&
          std::all_of(state.poseBatches.begin(),state.poseBatches.end(),[&](const auto& batch) {
            const auto& group=state.groups[batch.group];
            const auto& input=work[batch.group];
            return input.floatEnvelopeSafe &&
                (input.pose.orientations.empty() || !orientationsUnchanged[group.instancer]);
          });
      if(authored) {
        std::vector<Factors::AuthoredPoseBatch> batches;
        batches.reserve(state.poseBatches.size());
        for(size_t i=0;i<state.poseBatches.size();++i) {
          const auto scheduled=state.poseBatches[i];
          const auto& group=state.groups[scheduled.group];
          const auto& input=work[scheduled.group].pose;
          const auto range=state.poseRanges[i];
          using Row=typename std::remove_cvref_t<decltype(group.rows)>::value_type;
          static_assert(std::is_standard_layout_v<Row>);
          batches.push_back({range,uint32_t(scheduled.group),
              {input.positions,input.scales,input.orientations},
              std::as_bytes(std::span(group.rows).subspan(scheduled.first,range.count)),
              sizeof(Row),offsetof(Row,input)});
        }
        try {
          factorUpdate=factors->prepareAuthoredPoseUpdate(state.parentEdits,state.prototypeEdits,batches);
        } catch(const std::invalid_argument&) {
          return fail("Invalid retained point-instance world transform");
        }
        for(const auto& batch:batches) authoredPosesPrepared+=batch.locals.count;
        state.stats.posesPrepared+=authoredPosesPrepared;
        state.stats.deferredWorlds+=authoredPosesPrepared;
      } else {
        struct InvalidGeneratedPose {};
        auto generate=[&](size_t batchIndex,std::span<Factors::Pose> output) {
          const auto batch=state.poseBatches[batchIndex];
          for(size_t row=0;row<output.size();++row)
            if(!compose(batch.group,batch.first+row,true,&output[row]))
              throw InvalidGeneratedPose{};
        };
        try {
          factorUpdate=factors->preparePoseUpdate(state.parentEdits,state.prototypeEdits,state.poseRanges,
              Factors::PoseBatchGenerator{&generate,[](void* context,size_t batch,std::span<Factors::Pose> output) {
                (*static_cast<decltype(generate)*>(context))(batch,output);
              }});
        } catch(const InvalidGeneratedPose&) {
          return fail("Invalid retained point-instance world transform");
        }
      }
    } else factorUpdate=factors->prepareUpdate(state.parentEdits,state.localEdits);
  }
  // Generated batches finish their numerical certificates before any source,
  // factor or raw-world publication. Include their updated group envelopes.
  if(typed)
    for(size_t i=0;i<state.groups.size();++i)
      localExponents[i]=pointInstanceGroupExponent(state.groups[i],relatives[i]);
  if (profile.enabled())
    std::fprintf(stderr,"OVRPOSE id=%llu storage=%s poses_prepared=%zu authored_poses_prepared=%zu locals_composed=%zu "
        "locals_resolved=%zu worlds_composed=%zu worlds_deferred=%zu\n",
        static_cast<unsigned long long>(source.readOrdinal()),typed?"poses":"matrices",
        state.stats.posesPrepared,authoredPosesPrepared,state.stats.localComposed,state.stats.localResolved,
        state.stats.composed,state.stats.deferredWorlds);
  if (!keepWorldsLazy && !state.edits.empty()) {
    state.bounds.prepare(scene.npoint_instances);
    state.boundsTracked = true;
    // Every collected placement has one unique tracker row. Complete motion
    // can mark blocks directly instead of revisiting each block up to 64 times.
    if (state.edits.size() == scene.npoint_instances) state.bounds.markAll();
    else for (const auto& edit : state.edits) state.bounds.mark(edit.placement);
  }
  if (changedPlacements && !deferWorlds) {
    // An external revision already changed factor authority. Eager composition
    // compares against that current authority, so edits alone cannot describe
    // the delta from a snapshot consumer's previous frame. Stage a complete
    // placement delta for this exceptional recovery before publication.
    changedPlacements->reserve(externalChange?scene.npoint_instances:state.edits.size());
  }
  const bool factorsChanged=externalChange || factorUpdate.changed() || ((collected || convertLocalTable) &&
      (state.stats.localComposed || state.stats.posesPrepared || prototypeSourceChanged ||
       std::any_of(worldChanged.begin(),worldChanged.end(),
                                               [](uint8_t value){return value!=0;})));
  // An eager refresh also completes worlds deferred by an earlier publication,
  // even when this tick has no new point edits. Recovery is atomic and happens
  // before retiring or modifying the committed factor state.
  if (!keepWorldsLazy && !rawWorldsCurrent && !replaceRawSnapshot) resolvePointInstanceWorlds(scene);
  // No allocations or fallible source work between factor and world publication.
  if (replacement) {
    clearPointInstanceFactors(scene);
    scene.point_instance_factors = replacement.release();
    factors = static_cast<FactorOwner*>(scene.point_instance_factors)->factors.get();
  } else if (hasUpdates) {
    if (!factors->commit(std::move(factorUpdate)))
      return fail("Point-instance factor publication lost its generation");
  }
  state.factorVersion = factors->version();
  state.storage=factors->localStorage();
  state.collectedLocals.clear();state.collectedPoses.clear();
  if (changedPlacements && !deferWorlds) {
    if (externalChange)
      for (uint32_t i=0;i<scene.npoint_instances;++i) changedPlacements->push_back(i);
    else for (const auto &edit : state.edits) changedPlacements->push_back(edit.placement);
  }
  for (const auto &edit : state.edits)
    std::copy(edit.world.begin(), edit.world.end(),
              scene.point_instances[edit.placement].world_xform);
  // Eager refresh has established every current world, including unchanged
  // products. One watermark replaces an N-row stamp publication.
  if (!keepWorldsLazy || (collected && !state.stats.deferredWorlds))
    ovr::source::factorOwner(scene)->allCurrent=factors->version();
  state.stats.changed = state.edits.size();
  changed = externalChange || !state.edits.empty() || (keepWorldsLazy && factorsChanged);
  if (externalChange || (keepWorldsLazy && factorsChanged)) {
    state.bounds.invalidate();
    state.boundsTracked=false;
  }
  publishInputs();
  for (size_t i = 0; i < state.groups.size(); ++i) {
    state.groups[i].relative = relatives[i];
    state.groups[i].localExponent = localExponents[i];
  }
  profile.mark("publication");
  if (changed) scene.point_bounds_dirty = scene.bounds_dirty = 1;
  if (!deferBounds) resolveBounds(scene);
  profile.mark("aggregate-bounds");
  state.ready = true;
  guard.keep = true;
  return true;
}
} // namespace ovr::source
