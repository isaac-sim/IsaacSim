// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <mi/mdl_sdk.h>
#include <ovr/mdl/program.h>

namespace ovr::mdl::detail {
struct Dependencies;
// Only file-backed, unmodified 8-bit RGBA PNGs with no ancillary chunks can
// bypass the SDK's full-resolution canvas. All other resources use the SDK.
bool streamPngEligible(const mi::neuraylib::IImage *, const char *databaseName,
                       const Dependencies &, uint32_t maxDimension);
// The destination is published only after the owning ProgramBatch has joined
// every image worker. The SDK's bottom-up row order and color filter are kept.
void streamPngInitialLevel(const std::string &filename, uint32_t width,
                           uint32_t height, float gamma, uint32_t maxDimension,
                           ProgramImage &destination);
} // namespace ovr::mdl::detail
