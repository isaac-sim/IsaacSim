// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <ovstage/ovstage.h>
#include <ovx/path_dictionary/path_dictionary.h>
#include <memory>
#include <string>
#include <vector>

namespace ovr::source {
// Private provider identity for one completed, immutable ordered path layout.
// Its owner must replace it before changing that layout. This says nothing
// about current stage membership, parents, values or change-stream coverage.
struct SourceQueryLayout final {};
using SourceQueryIdentity = std::shared_ptr<const SourceQueryLayout>;
inline SourceQueryIdentity makeSourceQueryIdentity() {
    return std::make_shared<const SourceQueryLayout>();
}

// One explicit path list/query owned by its recorded stage. Generic callers
// compare names; retained bindings can prove the same layout by shared identity.
struct SourcePathQuery {
    ovstage_instance_t* owner = nullptr;
    path_dictionary_instance_t* dictionary = nullptr;
    ovstage_query_handle_t query = OVSTAGE_INVALID_QUERY_HANDLE;
    ovx_primpath_list_t path_list = OVX_INVALID_PRIMPATH_LIST;
    std::vector<std::string> paths;
    SourceQueryIdentity identity;
    // Unproven retirement keeps handles/owner for diagnosis, never for reuse.
    bool unusable = false;

    bool matchesPaths(ovstage_instance_t* stage, path_dictionary_instance_t* dict,
                      const std::vector<std::string>& ordered,
                      const SourceQueryIdentity& retained = {}) const {
        return validList(stage, dict) && paths.size() == ordered.size() &&
            ((retained && identity == retained) || paths == ordered);
    }
    bool matchesQuery(ovstage_instance_t* stage, path_dictionary_instance_t* dict,
                      const SourceQueryIdentity& retained) const noexcept {
        return retained && identity == retained && validList(stage, dict) &&
            query != OVSTAGE_INVALID_QUERY_HANDLE;
    }
    void invalidateIdentity() noexcept { identity.reset(); }
private:
    bool validList(ovstage_instance_t* stage, path_dictionary_instance_t* dict) const noexcept {
        return stage && dict && !unusable && owner == stage && dictionary == dict &&
            path_list != OVX_INVALID_PRIMPATH_LIST;
    }
};
} // namespace ovr::source
