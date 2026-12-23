// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace ovgl::detail {

// Resolved asset identifiers belong to the population/resolver service. This
// reader never invents a layer base, opens another SDK, or owns client startup.
// Limits bound our copy; OmniClient owns its transfer buffer. Stat rejects a
// known oversized asset before transfer, and the callback rechecks its size.
bool read_asset_bytes(const std::string& path, std::vector<uint8_t>& out,
                      std::string& error, size_t max_bytes = 512u * 1024u * 1024u,
                      uint64_t timeout_ms = 60000);

} // namespace ovgl::detail
