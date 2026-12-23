// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <ovx/path_dictionary/path_dictionary.h>
#include <string>
#include <unordered_map>
#include <vector>

namespace ovr {

// The enclosing BatchPathList owns the dictionary/list lifetime and clears this
// mapping before replacing either. Only dictionary-lifetime path IDs are saved.
class PathRowLookup {
    bool attempted_ = false;
    bool ready_ = false;
    std::unordered_map<ovx_primpath_t, std::vector<size_t>> rows_;

public:
    void clear() {
        attempted_ = ready_ = false;
        rows_.clear();
    }

    static bool readIds(path_dictionary_instance_t* dict, ovx_primpath_list_t list,
                        std::vector<ovx_primpath_t>& ids) {
        ids.clear();
        if (!dict || !dict->vtable || list == OVX_INVALID_PRIMPATH_LIST)
            return false;
        auto* vt = dict->vtable;
        const auto succeeded = [dict, vt](ovx_api_result_t result) {
            const bool ok = result.status == OVX_API_SUCCESS;
            if (!ok && result.error.ptr && vt->release_error)
                vt->release_error(dict->context, result.error);
            return ok;
        };
        size_t count = 0;
        if (!vt->get_num_paths_from_path_list || !vt->get_paths_from_path_list ||
            !succeeded(vt->get_num_paths_from_path_list(dict->context, list, &count)) ||
            count == 0 || count > ids.max_size())
            return false;
        ids.resize(count);
        for (size_t filled = 0; filled < count;) {
            size_t got = 0;
            if (!succeeded(vt->get_paths_from_path_list(dict->context, list, filled, count-filled,
                    ids.data()+filled, &got)) ||
                got == 0 || got > count-filled) {
                ids.clear();
                return false;
            }
            filled += got;
        }
        return true;
    }

    template<class Resolve>
    bool prepare(path_dictionary_instance_t* dict, ovx_primpath_list_t list,
                 const std::vector<std::string>& requested, Resolve resolve) {
        if (attempted_) return ready_;
        attempted_ = true;
        std::vector<ovx_primpath_t> ids;
        if (!readIds(dict, list, ids) || ids.size() != requested.size() ||
            resolve(dict, list) != requested)
            return false;
        for (auto id : ids)
            if (id == OVX_INVALID_PRIMPATH) return false;
        rows_.reserve(ids.size());
        for (size_t i = 0; i < ids.size(); ++i)
            rows_[ids[i]].push_back(i);
        ready_ = true;
        return true;
    }

    // Borrowed row vectors remain valid until clear(). Group IDs are read while
    // the native group owns its list. Unknown IDs request the old string path,
    // including its malformed-list checks, before any group row is assigned.
    bool match(path_dictionary_instance_t* dict, ovx_primpath_list_t list,
               std::vector<const std::vector<size_t>*>& output) const {
        output.clear();
        std::vector<ovx_primpath_t> ids;
        if (!ready_ || !readIds(dict, list, ids)) return false;
        output.reserve(ids.size());
        for (auto id : ids) {
            auto found = rows_.find(id);
            if (found == rows_.end()) {
                output.clear();
                return false;
            }
            output.push_back(&found->second);
        }
        return true;
    }
};

} // namespace ovr
