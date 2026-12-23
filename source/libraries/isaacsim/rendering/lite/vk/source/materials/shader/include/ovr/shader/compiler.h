// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>
namespace ovr::shader {
enum class Stage { Vertex, Fragment, Compute };
// Compile a complete GLSL module to owned Vulkan 1.1 / SPIR-V 1.3 words.
// Material arithmetic preserves contraction/reassociation boundaries. Input
// source is never rewritten. Calls may run concurrently. Successful modules
// may be reused from a validated, optional on-disk shader cache; compilation
// still works when the cache is unavailable. No subprocess, Vulkan device, or
// MDL SDK is required.
// Invalid source/stage raises std::runtime_error with compiler diagnostics.
std::vector<uint32_t> compileMaterial(std::string_view source, Stage stage);
struct IncludeSource {
  std::string_view name, source;
};
// Resolve includes only from this supplied virtual source tree. Local includes
// resolve relative to their includer; system includes resolve from its root.
// Names use forward slashes. Absolute paths, root escapes, duplicate normalized
// names and NULs are rejected. Missing files never fall back to the filesystem.
// sourceName supplies the root module's virtual directory. Inputs remain valid
// for this synchronous call; separate calls may use separate trees
// concurrently.
std::vector<uint32_t>
compileMaterial(std::string_view source, Stage stage,
                std::span<const IncludeSource> includes,
                std::string_view sourceName = "material.glsl");
// Compose an assembled diffuse shader with a renderer-owned pass and backend
// resource accessors. Material source (including its #version) is preserved
// verbatim. Only the renderer pass's first #version line is omitted; remaining
// pass bytes and includes are preserved. The material's GLSL version governs
// compilation. The pass must compile in that dialect. No SDK calls or GPU work.
// Bindings supply ovrMdlArgumentWord, ovrMdlResourceWord, ovrMdlImageTexel and
// ovrMaterialArgumentBase (word offset). Program coverage always evaluates
// opacity; the legacy opaque specialization cannot disable it.
std::string composeMaterialPass(std::string_view materialSource,
                                std::string_view passSource,
                                std::string_view bindings);
} // namespace ovr::shader
