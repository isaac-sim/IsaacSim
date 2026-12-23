// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "point_instancer_data.h"
#include "snapshot_read_evidence.h"
#include <algorithm>
#include <array>
#include <optional>
#include <string_view>
#include <type_traits>
#include <utility>

namespace ovr::source {
// Separate raw dependencies keep an array write from rebuilding unrelated
// topology or pose properties. Orientation selection records the preferred
// attribute and, only when needed, its fallback in one dependency group.
struct PointInstancerEvidence {
  SnapshotReadEvidence topology, positions, scales, orientation;
  explicit PointInstancerEvidence(const SceneReadContext& source)
      : topology(source),positions(source),scales(source),orientation(source) {}
  void record(std::string_view primary,const std::string& path,const std::string& name,
              SceneReadStatus status,const SceneAttributeView& value) {
    if(name=="omni:fabric:worldMatrix" || name=="worldMatrix") return;
    auto* target=&topology;
    if(path==primary) {
      if(name=="positions") target=&positions;
      else if(name=="scales") target=&scales;
      else if(name=="orientationsf" || name=="orientations") target=&orientation;
    }
    target->record(path,name,status,value);
  }
  void recordShared(std::string_view primary,const std::string& path,const std::string& name,
                    SceneReadStatus status,std::shared_ptr<const SceneAttribute> value) {
    if(name=="omni:fabric:worldMatrix" || name=="worldMatrix") return;
    auto* target=&topology;
    if(path==primary) {
      if(name=="positions") target=&positions;
      else if(name=="scales") target=&scales;
      else if(name=="orientationsf" || name=="orientations") target=&orientation;
    }
    target->recordShared(path,name,status,std::move(value));
  }
  void seal() { topology.seal();positions.seal();scales.seal();orientation.seal(); }
  bool matches(const SceneReadContext& source) const {
    return topology.matches(source) && positions.matches(source) &&
        scales.matches(source) && orientation.matches(source);
  }
};

// Fully owned pending pose properties. Unchanged payloads/evidence stay with
// the retained input; view() chooses a pending payload only when it was read.
// Commit follows successful factor publication and performs no allocation.
struct PointInstancerUpdate {
  std::optional<PointFloatProperty> positions, scales;
  std::optional<PointOrientationProperty> orientations;
  std::optional<SnapshotReadEvidence> positionsEvidence,scalesEvidence,orientationEvidence;
  std::array<double,16> world{};
  bool decoded() const { return positions.has_value() || scales.has_value() || orientations.has_value(); }
  PointInstancerPoseView view(const PointInstancerData& base) const {
    return {positions?positions->view():base.positions.view(),
            scales?scales->view():base.scales.view(),
            orientations?orientations->view():base.orientations.view()};
  }
  void commit(PointInstancerData& base,PointInstancerEvidence& evidence) noexcept {
    static_assert(std::is_nothrow_move_assignable_v<SnapshotReadEvidence>);
    if(positions) {
      base.positions.swap(*positions);evidence.positions=std::move(*positionsEvidence);
      positions.reset();positionsEvidence.reset();
    }
    if(scales) {
      base.scales.swap(*scales);evidence.scales=std::move(*scalesEvidence);
      scales.reset();scalesEvidence.reset();
    }
    if(orientations) {
      base.orientations.swap(*orientations);evidence.orientation=std::move(*orientationEvidence);
      orientations.reset();orientationEvidence.reset();
    }
    std::copy(world.begin(),world.end(),base.world);
  }
};

// The caller has already established evidence.topology.matches(source). Decode
// changed pose properties with full collection's validation and always read
// current world authority. No borrowed snapshot bytes escape. On failure output
// and remaining are unchanged; pending source state must not be committed.
bool readPointInstancerPoseUpdate(const SceneReadContext&,const PointInstancerData&,
    const PointInstancerEvidence&,PointInstancerUpdate&,size_t& remaining,
    PointPoseReadPolicy policy = PointPoseReadPolicy::Validated);
} // namespace ovr::source
