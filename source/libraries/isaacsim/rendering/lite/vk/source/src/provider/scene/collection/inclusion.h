// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace ovr::provider::collection {
// One synchronous collection owns this memo. The callback must read local
// properties from the same sealed source, including native-prototype fallback.
// No source/dictionary pointers or results survive into another collection.
class InclusionMemo {
public:
    struct Local {
        std::optional<bool> purpose;
        bool invisible = false;
    };
    struct Result {
        bool purpose = true;
        bool visible = true;
        bool included() const { return purpose && visible; }
    };

    template<class ReadLocal>
    Result resolve(const std::string& prim, ReadLocal read) {
        struct Pending { std::string path; Local local; };
        std::vector<Pending> pending;
        Result inherited;
        std::string path = prim;
        for (;;) {
            const auto found = resolved_.find(path);
            if (found != resolved_.end()) {
                inherited = found->second;
                break;
            }
            pending.push_back({path, read(path)});
            const auto slash = path.rfind('/');
            // Match the collector's namespace inheritance: /World has no
            // imageable parent. A direct request for / still reads / itself.
            if (slash == std::string::npos || slash == 0) break;
            path.resize(slash);
        }
        // Iterative resolution also handles deeply nested CAD without growing
        // the C++ stack. Commit only completely resolved ancestor results.
        for (auto it = pending.rbegin(); it != pending.rend(); ++it) {
            inherited.purpose = it->local.purpose.value_or(inherited.purpose);
            inherited.visible = inherited.visible && !it->local.invisible;
            resolved_.emplace(std::move(it->path), inherited);
        }
        return inherited;
    }

private:
    std::unordered_map<std::string, Result> resolved_;
};
} // namespace ovr::provider::collection
