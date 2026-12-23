// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <cstddef>
#include <cstdint>
#include <limits>

namespace ovgl::detail {
constexpr size_t kDefaultTextureSceneBytes = size_t{2048} * 1024u * 1024u;
constexpr uint64_t kMaximumTextureSceneMiB = 16384;
constexpr size_t kDefaultUdimSetBytes = size_t{256} * 1024u * 1024u;
constexpr uint64_t kMaximumUdimSetMiB = 1024;
constexpr uint64_t kTextureMiB = 1024u * 1024u;

inline bool valid_texture_scene_budget(size_t bytes) {
    return bytes > 0 && uint64_t(bytes) <= kMaximumTextureSceneMiB * kTextureMiB;
}

// Configuration is captured once per renderer, not re-read midway through a
// build. Reject malformed/unbounded values; absence preserves the2GiB default.
inline bool parse_texture_memory_budget(const char* text, size_t default_bytes,
                                        uint64_t maximum_mib, size_t& bytes) {
    if (!text) { bytes = default_bytes; return true; }
    if (!*text) return false;
    uint64_t mib = 0;
    for (const char* p = text; *p; ++p) {
        if (*p < '0' || *p > '9') return false;
        const uint64_t digit = uint64_t(*p - '0');
        if (mib > (maximum_mib - digit) / 10) return false;
        mib = mib * 10 + digit;
    }
    if (mib == 0 || mib > uint64_t(std::numeric_limits<size_t>::max()) / kTextureMiB)
        return false;
    bytes = size_t(mib * kTextureMiB);
    return true;
}
inline bool parse_texture_scene_budget(const char* text, size_t& bytes) {
    return parse_texture_memory_budget(text, kDefaultTextureSceneBytes, kMaximumTextureSceneMiB, bytes);
}
inline bool valid_udim_set_budget(size_t bytes) {
    return bytes > 0 && uint64_t(bytes) <= kMaximumUdimSetMiB * kTextureMiB;
}
inline bool parse_udim_set_budget(const char* text, size_t& bytes) {
    return parse_texture_memory_budget(text, kDefaultUdimSetBytes, kMaximumUdimSetMiB, bytes);
}
} // namespace ovgl::detail
