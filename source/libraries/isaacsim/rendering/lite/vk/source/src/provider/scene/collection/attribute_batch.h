// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <cstddef>
#include <string>
#include <vector>
namespace ovr::source { class SceneReadContext; }
namespace ovr::provider::collection {
// Live-source collection scratch, extended as new dependency paths are found.
// Coverage is published only after a successful read and prototype fallback.
// Retained snapshots bypass this cache.
void batch_clear();
void batch_prefetch_attributes(const ovr::source::SceneReadContext&,
                               const std::vector<std::string>& paths,
                               const char* const* attrs, size_t attr_count);
}
