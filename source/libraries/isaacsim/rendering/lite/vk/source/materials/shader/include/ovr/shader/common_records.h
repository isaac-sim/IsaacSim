// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <string_view>

namespace ovr::shader {
// Renderer-neutral fixed common-material GLSL, including its wire schema and
// level-zero texture math. No MDL SDK, descriptors or shader-stage
// declarations. The consumer supplies ovrCommonWord, ovrCommonResourceWord and
// ovrCommonImageTexel. Root/property offsets are bytes, entry points take
// words. Image texels are raw stored RGBA; the evaluator applies declared
// gamma before filtering, so the callback must not apply sRGB decoding.
std::string_view commonRecordSource();
// The same evaluator plus a packed-arena adapter. The consumer supplies
// ovrMaterialArenaWord and ovrCommonImageTexel. ovrCommonMaterialAt resolves an
// original frame instance to its record/kind and UV transform; kind FALLBACK
// tells the caller to use its ordinary instance material.
std::string_view commonArenaSource();
} // namespace ovr::shader
