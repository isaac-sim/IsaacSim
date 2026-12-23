// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <cstdint>
#include <functional>
#include <string>
#include <vector>
#include <ovstage/ovstage.h>
#include <unordered_map>
namespace ovr::mdl { struct MaterialSource; }
namespace ovr::materials {
class MaterialSystem;
// Reads the current sealed OVStage snapshot through the provider's public API
// reader. Its batch cache preserves each row's authored type and ID semantic.
struct StageMaterialAccess {
  std::function<std::string(const std::string &, const std::string &)> asset,
      string, connection;
  // Decode an already-read authored value without issuing a second stage read.
  std::function<std::string(const std::string &, const std::string &,
                            const std::vector<uint8_t> &,
                            ovstage_attribute_semantic_t)> assetValue, stringValue;
  std::function<bool(const std::string &, const std::string &,
                     std::vector<uint8_t> &, ovstage_attribute_semantic_t &,
                     DLDataType &)>
      raw;
};
// A stage-free copy of the shader input rows needed by background MDL
// preparation. Text/asset IDs are decoded while the source dictionary is
// still borrowed; the worker never reads OVStage or provider globals.
struct CapturedMaterialValue {
  std::vector<uint8_t> bytes;
  DLDataType type{};
  ovstage_attribute_semantic_t semantic = OVSTAGE_SEMANTIC_NONE;
  std::string stringValue, assetValue;
};
struct CapturedMaterialStage {
  using Attributes = std::unordered_map<std::string, CapturedMaterialValue>;
  std::unordered_map<std::string, Attributes> prims;
  const CapturedMaterialValue* find(const std::string&, const std::string&) const;
  StageMaterialAccess access() const;
};
mdl::MaterialSource readMaterialSource(MaterialSystem &,
                                       const StageMaterialAccess &,
                                       const std::string &shader);
// The decoding gamma of an authored MDL texture argument ("inputs:<parameter>") by its role: 1 for
// data textures (normal, ORM, roughness, metallic, occlusion, opacity, mask, height), else 0 (the
// module's or SDK's default).
float mdl_texture_role_gamma(const std::string &attr);
} // namespace ovr::materials
