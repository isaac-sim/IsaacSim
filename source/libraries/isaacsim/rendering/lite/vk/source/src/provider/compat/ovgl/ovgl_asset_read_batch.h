// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "ovgl_asset_io.h"
#include <algorithm>
#include <cstdlib>
#include <functional>
#include <future>
#include <string>
#include <utility>
#include <vector>

namespace ovgl::detail {
// A small, scope-owned byte lookahead. The caller resolves a fixed material
// frontier and consumes it in semantic order. Workers never touch Stage, GL,
// texture registries, error globals, or material parameters.
class AssetReadBatch {
public:
    using Reader = std::function<bool(const std::string&, std::vector<uint8_t>&,
                                      std::string&, size_t, uint64_t)>;
    static constexpr size_t kAssetBytes = 512u * 1024u * 1024u;
    static constexpr uint64_t kTimeoutMs = 60000;
    static constexpr size_t kMaxRequests = 8;
    struct Result { bool ok = false; std::vector<uint8_t> bytes; std::string error; };
    static size_t configured_width() {
        static const size_t width = [] {
            const char* v = std::getenv("OVGL_ASSET_READ_CONCURRENCY");
            return v && std::string(v) == "1" ? size_t(1) : size_t(2);
        }();
        return width;
    }
    explicit AssetReadBatch(size_t width = configured_width(), Reader reader = {})
        : width_(std::max(size_t(1), std::min(size_t(2), width))),
          reader_(reader ? std::move(reader) : Reader(read_asset_bytes)) {}
    AssetReadBatch(const AssetReadBatch&) = delete;
    AssetReadBatch& operator=(const AssetReadBatch&) = delete;
    ~AssetReadBatch() { wait_started(); }

    static bool eligible(const std::string& path) {
        return path.find("://") != std::string::npos &&
               path.find('[') == std::string::npos &&
               path.find("<UDIM>") == std::string::npos;
    }
    void request(const std::string& path) {
        if (width_ == 1 || !eligible(path) || jobs_.size() == kMaxRequests) return;
        for (const auto& job : jobs_) if (job.path == path) return;
        jobs_.push_back(Job{path, {}, false});
        schedule();
    }
    // Unknown requests keep the original synchronous reader. Normal material
    // consumers follow the plan's order, so their future has already started.
    bool read(const std::string& path, std::vector<uint8_t>& bytes, std::string& error) {
        for (auto& job : jobs_) {
            if (job.path != path || job.consumed) continue;
            Result result;
            if (job.future.valid()) {
                try { result = job.future.get(); }
                catch (...) { result.error = "asset worker failed"; }
                --reserved_;
            } else {
                // A future caller may consume out of order. Wait for active
                // transfers before synchronous demand, preserving the worker
                // concurrency cap instead of deadlocking behind ready buffers.
                wait_started();
                result = invoke(reader_, path);
            }
            job.consumed = true;
            bytes = std::move(result.bytes); error = std::move(result.error);
            schedule();
            return result.ok;
        }
        // With unrelated demand, never exceed the acquisition concurrency cap.
        wait_started();
        Result result = invoke(reader_, path);
        bytes = std::move(result.bytes); error = std::move(result.error);
        return result.ok;
    }
private:
    struct Job { std::string path; std::future<Result> future; bool consumed; };
    static Result invoke(const Reader& reader, const std::string& path) {
        Result result;
        try {
            result.ok = reader(path, result.bytes, result.error, kAssetBytes, kTimeoutMs);
            if (result.ok && (result.bytes.empty() || result.bytes.size() > kAssetBytes)) {
                result.ok = false; result.error = "asset read returned an invalid bounded buffer";
            }
        } catch (...) { result.ok = false; result.error = "asset read worker could not allocate its bounded buffer"; }
        if (!result.ok) result.bytes.clear();
        return result;
    }
    void wait_started() const {
        for (const auto& job : jobs_) if (job.future.valid()) job.future.wait();
    }
    void schedule() {
        for (auto& job : jobs_) {
            if (reserved_ >= width_) break;
            if (job.consumed || job.future.valid()) continue;
            try {
                const auto reader = reader_; const auto path = job.path;
                job.future = std::async(std::launch::async,
                    [reader, path] { return invoke(reader, path); });
                ++reserved_;
            } catch (...) {
                // Thread/resource refusal retains synchronous demand behavior.
                break;
            }
        }
    }
    size_t width_, reserved_ = 0;
    Reader reader_;
    std::vector<Job> jobs_;
};
} // namespace ovgl::detail
