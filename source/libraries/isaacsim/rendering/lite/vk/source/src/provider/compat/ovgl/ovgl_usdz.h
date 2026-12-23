// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#ifndef OVGL_USDZ_H
#define OVGL_USDZ_H

#include <cstddef>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

namespace ovgl::detail {

/* Build-local USDZ reader.  A package is snapshotted at most once, then each
 * texture entry is copied out of that immutable byte buffer for stb_image.
 * Instances are intentionally local to one scene build: archive bytes never
 * become renderer state and cannot leak across renderers or later rebuilds. */
class UsdzArchiveCache {
public:
    bool read_entry(const std::string& archive, const std::string& inner,
                    std::vector<uint8_t>& out, std::string& error,
                    size_t max_entry_bytes = size_t(-1), uint32_t timeout_ms = 60000,
                    size_t max_cache_bytes = size_t(-1));

    size_t archive_load_count() const { return m_archive_load_count; }
    size_t retained_bytes() const {
        size_t result=0;
        for (const auto& archive : m_archives) result+=archive.second.size();
        return result;
    }

private:
    bool load_archive(const std::string& archive, const std::vector<uint8_t>*& bytes,
                      std::string& error, uint32_t timeout_ms, size_t max_cache_bytes);

    std::unordered_map<std::string, std::vector<uint8_t>> m_archives;
    size_t m_archive_load_count = 0;
};

} // namespace ovgl::detail

#endif /* OVGL_USDZ_H */
