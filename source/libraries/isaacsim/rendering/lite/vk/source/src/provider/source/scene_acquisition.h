// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "acquisition_coverage.h"
#include "attribute_snapshot.h"
#include <optional>
#include <set>

namespace ovr::source {
struct SourcePathIds;
struct AcquiredSceneBatch {
    PulledScene values;
    AcquisitionCoverage coverage;
    // Reads must describe the same synchronized state. Overlapping cells are
    // identical source values; retain the first without copying its payload.
    void merge(AcquiredSceneBatch other) {
        coverage.merge(std::move(other.coverage));
        values.merge(other.values);
        for (auto& [path, columns] : other.values) values.at(path).merge(columns);
    }

};

struct SceneReadRequest {
    std::vector<std::string> paths;
    std::set<std::string> attributes;
};
// Union requirements per path, then group identical unions. No requested cell
// is widened to another path; each prim is read in just one attribute group.
// Optional identities must come from this live stage; callers keep source state
// synchronized across discovery and payload reads. Unknown IDs use string lookup.
// Builds a fresh result at one synchronized source ordinal; never merges into
// retained older values. Failure discards every completed group.
std::optional<AcquiredSceneBatch> acquireSceneBatches(
    ovstage_instance_t*, ovstage_ordinal_t, const std::vector<SceneReadRequest>&,
    const SourcePathIds* = nullptr);

// Exact latest-value path/attribute request. No implicit metadata columns,
// material graph expansion or whole-scene discovery. Missing cells are covered
// only after the read and all resource cleanup succeed. Failure publishes nothing.
std::optional<AcquiredSceneBatch> acquireSceneBatch(
    ovstage_instance_t*, ovstage_ordinal_t,
    const std::vector<std::string>& paths, const std::set<std::string>& attributes,
    const SourcePathIds* = nullptr);
// Read one column only on the namespace subset where it exists. This covers
// absence everywhere else at the same current structural state and ordinal.
std::optional<AcquiredSceneBatch> acquireAttributeDomain(
    ovstage_instance_t*, ovstage_ordinal_t, const std::string& attribute);
// Discover and read all attributes on exact prims, without expanding their
// material graph. Each graph frontier must be acquired explicitly.
std::optional<AcquiredSceneBatch> acquirePrimNamespaces(
    ovstage_instance_t*, ovstage_ordinal_t, const std::vector<std::string>& paths);
// Acquire matrix/reset aliases and authored operators where canonical matrices
// are incomplete. Coverage distinguishes skipped operators from queried absence.
// Supplies source inputs to normal world preparation, not resolved worlds.
std::optional<AcquiredSceneBatch> acquireTransformAttributes(ovstage_instance_t*, ovstage_ordinal_t);
// One namespace traversal for the independently known structural and transform
// domains. Optional source identities are reused by subsequent world preparation.
std::optional<AcquiredSceneBatch> acquireStructureAndTransforms(
    ovstage_instance_t*, ovstage_ordinal_t, SourcePathIds* = nullptr);
} // namespace ovr::source
