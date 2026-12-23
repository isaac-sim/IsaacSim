// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <mi/mdl_sdk.h>
#include <ovr/mdl/material.h>
#include <unordered_map>
namespace ovr::mdl::detail {
struct BakePrograms;
struct BakeCache {
  struct Entry {
    BakedValue value;
    uint64_t used;
    size_t bytes;
  };
  std::unordered_map<std::string, Entry> values;
  size_t bytes{};
  uint64_t clock{}, nextId{};
  void clear() {
    values.clear();
    bytes = 0;
  }
};
// Same channel selection used by baking and direct program generation.
std::array<std::string, 2> minimalChannelPaths(
    mi::neuraylib::ITransaction *, const mi::neuraylib::ICompiled_material *);
// Conservative texture gate using the same minimal surface/channel traversal.
bool minimalNeedsTexturePixels(mi::neuraylib::ITransaction *,
                               const mi::neuraylib::ICompiled_material *);
// Probe only channels whose UV-bake state audit is unconditional. A true
// result proves that the normal bake would reject the same distilled material.
bool bakeHasUnsupportedLiveState(mi::neuraylib::INeuray *,
                                 mi::neuraylib::ITransaction *,
                                 const mi::neuraylib::ICompiled_material *,
                                 const BakeOptions &);
MaterialArtifact bake(mi::neuraylib::INeuray *, mi::neuraylib::ITransaction *,
                      const mi::neuraylib::ICompiled_material *,
                      const BakeOptions &, BakeCache &);
MaterialArtifact bakeDistilled(mi::neuraylib::INeuray *,
                               mi::neuraylib::ITransaction *,
                               const mi::neuraylib::ICompiled_material *,
                               const BakeOptions &, BakeCache &,
                               bool texturesPrepared = false,
                               const BakePrograms * = nullptr);
} // namespace ovr::mdl::detail
