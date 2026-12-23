// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
// One always-printed line per scene build saying how materials resolved:
//   OVR material-summary meshes=N resolved=N display-color=N unbound=N
//     mdl-approximated=N causes=[count reason; ...]
// "display-color" meshes are bound to a shader that served nothing readable
// and render with their displayColor; "unbound" meshes have no binding at
// all. Finding DSX's lost instance bindings took per-prim diagnostics because
// nothing in the ordinary output counted either. The harness parses the line
// into each run's report.
#include <algorithm>
#include <atomic>
#include <cstdio>
#include <map>
#include <mutex>
#include <string>
#include <vector>

namespace ovr::provider::collection {
class MaterialSummary {
public:
    void reset() {
        meshes_ = resolved_ = displayColor_ = unbound_ = 0;
        std::lock_guard lock(mutex_);
        causes_.clear();
    }
    void mesh(bool bound, bool resolved) {
        ++meshes_;
        if (resolved) ++resolved_;
        else if (bound) ++displayColor_;
        else ++unbound_;
    }
    // A shader that fell back to the general MDL approximation, by cause:
    // the reason up to its first detail (path, URL, usage mask).
    void approximated(const std::string& reason) {
        // "MDL <module>::<definition>: <reason>" names the module first.
        std::string text = reason;
        if (const auto scope = text.find("::"); scope != std::string::npos)
            if (const auto colon = text.find(": ", scope); colon != std::string::npos)
                text = text.substr(colon + 2);
        auto cause = text.substr(0, text.find_first_of(":([\n"));
        while (!cause.empty() && cause.back() == ' ') cause.pop_back();
        if (cause.size() > 96) cause.resize(96);
        std::lock_guard lock(mutex_);
        ++causes_[cause.empty() ? std::string("unknown") : cause];
    }
    void print() {
        std::vector<std::pair<size_t, std::string>> causes;
        size_t approximated = 0;
        {
            std::lock_guard lock(mutex_);
            for (const auto& [cause, count] : causes_) {
                causes.emplace_back(count, cause);
                approximated += count;
            }
        }
        std::sort(causes.rbegin(), causes.rend());
        std::string text;
        for (size_t i = 0; i < causes.size() && i < 4; ++i)
            text += (i ? "; " : "") + std::to_string(causes[i].first) + " " + causes[i].second;
        std::fprintf(stderr,
            "OVR material-summary meshes=%zu resolved=%zu display-color=%zu unbound=%zu "
            "mdl-approximated=%zu causes=[%s]\n",
            meshes_.load(), resolved_.load(), displayColor_.load(), unbound_.load(),
            approximated, text.c_str());
    }
private:
    std::atomic<size_t> meshes_{}, resolved_{}, displayColor_{}, unbound_{};
    std::mutex mutex_;
    std::map<std::string, size_t> causes_;
};
inline MaterialSummary& material_summary() {
    static MaterialSummary summary;
    return summary;
}
} // namespace ovr::provider::collection
