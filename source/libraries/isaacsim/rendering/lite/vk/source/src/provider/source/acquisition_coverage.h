// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <ovstage/ovstage.h>
#include <string>
#include <stdexcept>
#include <iterator>
#include <memory>
#include <unordered_set>
#include <utility>
#include <vector>

namespace ovr::source {

// Evidence that a successful latest-value read covered a path/attribute pair,
// including pairs for which the source returned no value. Commit a batch only
// after its read and cleanup succeed. Never carry coverage across ordinals.
// Store query domains once, not a path x attribute Cartesian product.
class AcquisitionCoverage {
public:
    using Names = std::unordered_set<std::string>;
    AcquisitionCoverage(ovstage_instance_t* source, ovstage_ordinal_t ordinal)
        : source_(source), ordinal_(ordinal) {}

    void includeBatch(Names paths, Names attributes) {
        if (!paths.empty() && !attributes.empty())
            batches_.push_back({std::make_shared<const Names>(std::move(paths)),
                                std::make_shared<const Names>(std::move(attributes))});
    }
    // Only a query covering the entire source namespace can establish this.
    void includeAllPrims(const Names& attributes) {
        all_prims_.insert(attributes.begin(), attributes.end());
    }
    // Complete attribute discovery and value acquisition for these exact
    // prims. This does not cover descendants or referenced graph nodes.
    void includeCompletePrims(const Names& paths) {
        complete_prims_.insert(paths.begin(), paths.end());
    }
    bool coversCompletePrim(const std::string& path) const {
        return complete_prims_.count(path) != 0;
    }
    bool covers(const std::string& path, const std::string& attribute) const {
        if (coversCompletePrim(path) || coversAllPrims(attribute)) return true;
        for (const auto& domain : domains_)
            if (domain.matches(attribute) && !domain.excluded->count(path)) return true;
        for (const auto& batch : batches_)
            if (batch.attributes->count(attribute) && batch.paths->count(path)) return true;
        return false;
    }
    // A complete attribute-domain read may intentionally skip known prims.
    // Share the immutable exclusion set across collection context copies.
    void includeAllPrimsExcept(Names attributes, Names prefixes, Names excluded) {
        for (const auto& prefix : prefixes)
            if (prefix.empty()) throw std::invalid_argument("Empty acquisition prefix");
        domains_.push_back({std::move(attributes), std::move(prefixes),
                           std::make_shared<const Names>(std::move(excluded))});
    }
    bool coversAllPrims(const std::string& attribute) const {
        if (all_prims_.count(attribute)) return true;
        for (const auto& domain : domains_)
            if (domain.excluded->empty() && domain.matches(attribute)) return true;
        return false;
    }
    // Union successful reads from one synchronized source state. Never turn
    // separate request domains into a broader Cartesian product.
    void merge(AcquisitionCoverage other) {
        if (!other.matches(source_, ordinal_))
            throw std::invalid_argument("Cannot merge acquisition from a different source or ordinal");
        all_prims_.merge(other.all_prims_);
        complete_prims_.merge(other.complete_prims_);
        domains_.insert(domains_.end(), std::make_move_iterator(other.domains_.begin()),
                        std::make_move_iterator(other.domains_.end()));
        batches_.insert(batches_.end(), std::make_move_iterator(other.batches_.begin()),
                        std::make_move_iterator(other.batches_.end()));
    }
    bool matches(ovstage_instance_t* source, ovstage_ordinal_t ordinal) const {
        return source && source == source_ && ordinal == ordinal_;
    }
private:
    // A successful query domain never changes. Copies of coverage (retained
    // readers, graph frontiers and assembly contexts) share its potentially
    // million-path membership instead of duplicating every path string.
    struct Batch { std::shared_ptr<const Names> paths, attributes; };
    struct Domain {
        Names attributes, prefixes;
        std::shared_ptr<const Names> excluded;
        bool matches(const std::string& attribute) const {
            if (attributes.count(attribute)) return true;
            for (const auto& prefix : prefixes) if (attribute.starts_with(prefix)) return true;
            return false;
        }
    };
    std::vector<Domain> domains_;
    ovstage_instance_t* source_;
    ovstage_ordinal_t ordinal_;
    Names all_prims_;
    Names complete_prims_;
    std::vector<Batch> batches_;
};
} // namespace ovr::source
