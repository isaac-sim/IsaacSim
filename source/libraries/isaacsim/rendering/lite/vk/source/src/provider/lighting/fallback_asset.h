// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include "environment.h"
#include <cstdint>
#include <filesystem>
#include <span>

namespace ovr::lighting {
// Versioned, little-endian data for the deterministic studio fallback and
// BRDF integration table. Each location is relative to the caller's module,
// so an installed provider remains relocatable on Linux, Windows and macOS.
std::filesystem::path fallbackAssetPath(const void *moduleSymbol);
std::filesystem::path brdfLutAssetPath(const void *moduleSymbol);
std::shared_ptr<const PackedEnvironment>
loadFallbackAsset(const std::filesystem::path &path);
std::shared_ptr<const PackedEnvironment>
loadBrdfLutAsset(const std::filesystem::path &path);
// The same data, already in memory.
std::shared_ptr<const PackedEnvironment>
loadFallbackAsset(std::span<const uint8_t> bytes);
std::shared_ptr<const PackedEnvironment>
loadBrdfLutAsset(std::span<const uint8_t> bytes);
// The fallback_environment.bin and brdf_lut.bin data a build embeds in the
// provider, or empty spans when it embeds none.
std::span<const uint8_t> embeddedFallbackAsset();
std::span<const uint8_t> embeddedBrdfLutAsset();
void writeFallbackAsset(const std::filesystem::path &path,
                        const PackedEnvironment &environment);
void writeBrdfLutAsset(const std::filesystem::path &path,
                       const PackedEnvironment &lut);
} // namespace ovr::lighting
