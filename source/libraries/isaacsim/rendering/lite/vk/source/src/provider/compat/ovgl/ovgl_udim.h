// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "gl_core/udim_layout.h"
#include "ovgl_texture_budget.h"
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <set>
#include <string>
#include <vector>

namespace ovgl::detail {
enum class UdimRole { Color, Data, Normal };
constexpr size_t kUdimTileBytes = 64u * 1024u * 1024u;
constexpr size_t kUdimEncodedSetBytes = 512u * 1024u * 1024u;
constexpr size_t kUdimSetBytes = kDefaultUdimSetBytes;
constexpr size_t kUdimSceneBytes = kDefaultTextureSceneBytes;
constexpr uint32_t kUdimSetTimeoutMs = 60000;
constexpr uint32_t kUdimSceneTimeoutMs = 180000;
using UdimClock = std::chrono::steady_clock;
using UdimRead = std::function<bool(const std::string&, std::vector<uint8_t>&,
                                    std::string&, size_t, uint32_t)>;
struct UdimCoverage {
    std::set<int> tiles;
    bool add_triangle(const float uv[6], std::string& error, bool sparse = false);
    bool layout(GpuUdimLayout& result, std::string& error) const;
};
struct UdimTexture {
    std::vector<uint8_t> pixels, mips;
    int width = 0, height = 0, layers = 0, mip_levels = 0;
    GpuUdimLayout layout{};
};
bool expand_udim(const std::string& pattern, int tile, std::string& result, std::string& error);
bool udim_sample(const GpuUdimLayout& layout, float packed_u, float packed_v,
                 int extra_v_flip, int& layer, float local_uv[2]);
std::vector<uint8_t> udim_downsample(const std::vector<uint8_t>& pixels, int width,
                                    int height, UdimRole role, bool srgb);
bool load_udim(const std::string& pattern, const UdimCoverage& coverage, UdimRole role,
               bool srgb, int max_edge, const UdimRead& read, size_t scene_reserved,
               UdimClock::time_point scene_deadline, UdimTexture& result, std::string& error,
               size_t scene_budget = kUdimSceneBytes, size_t set_budget = kUdimSetBytes, bool sparse = false);
// Dedicated stb allocator accounts malformed compressed streams as well as the
// final image. Does not alter the ordinary texture decoder or global stb hooks.
bool decode_udim_image(const std::vector<uint8_t>& bytes, int width, int height,
                       size_t working_limit, std::vector<uint8_t>& pixels);
} // namespace ovgl::detail
