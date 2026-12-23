// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// The default: no embedded data, so the provider reads fallback_environment.bin
// and brdf_lut.bin beside itself. A build that embeds them compiles its own
// definitions in place of this file.
#include "fallback_asset.h"

namespace ovr::lighting {
std::span<const uint8_t> embeddedFallbackAsset() { return {}; }
std::span<const uint8_t> embeddedBrdfLutAsset() { return {}; }
} // namespace ovr::lighting
