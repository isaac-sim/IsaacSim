// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <ovr/mdl/diffuse_batch.h>
#include <ovr/scene.h>
#include <ovr/normal_texture.h>
#include <ovr/detail/material_record_layout.h>
#include <array>
#include <functional>
#include <optional>
#include <string>
namespace ovr::materials {
// A translated material can reuse images already uploaded by the scene owner.
// Resources use absolute GPU image indices below MaterialScene's imageBase;
// arguments use the same common-record schema with a zero resource-table base.
// The scene owner retains these images through every submitted frame. This
// packet contains no pixel storage and schedules no decode or upload.
struct ResidentMaterialRecord {
  std::vector<uint8_t> arguments;
  std::vector<mdl::DiffuseResource> resources;
  uint32_t kind{};
};
// Collection-time packet: resources still name scene image registry entries.
// Resolve them to resident GPU images before constructing MaterialScene.
struct CollectedMaterialImage {
  int32_t sceneImage{-1};
  std::optional<NormalTextureConversion> normal;
  bool operator==(const CollectedMaterialImage&) const = default;
};
struct CollectedMaterialRecord {
  std::vector<uint8_t> arguments;
  std::vector<CollectedMaterialImage> images; // resource zero is invalid
  uint32_t kind{OVR_MATERIAL_INSTANCE_DIFFUSE};
};
struct MaterialInstanceRecords {
  std::vector<uint32_t> argumentWords, shaderClasses;
  std::vector<uint8_t> blending;
  std::vector<std::array<float,4>> uvTransforms;
  // A binary cutout needs coverage evaluation even when it does not blend.
  std::vector<uint8_t> needsCoverage;
};
// A slot without a program or packet selects the ordinary instance/texture
// material. Exactly one of the program, common packet or resident packet owns
// material evaluation. Raster slots add PBR records to diffuse coverage.
struct MaterialSlot {
  std::shared_ptr<const mdl::DiffuseProgram> program;
  bool blending{}; // Used by common slots; program opacity is classified here.
  std::shared_ptr<const mdl::RasterProgram> rasterProgram;
  std::array<float,4> uvTransform{1,1,0,0};
  mdl::CommonMaterialSlot common;
  std::shared_ptr<const ResidentMaterialRecord> resident;
  std::shared_ptr<const CollectedMaterialRecord> collected;
};
// Resolve collection image identities after ordinary texture registration.
// Image views may already decode sRGB; the common sampler must not decode twice.
void resolveCollectedMaterialRecords(std::span<MaterialSlot>,
    std::span<const int32_t> textureRemap, std::span<const Texture> images);
using CollectedImageResolver = std::function<mdl::DiffuseResource(const CollectedMaterialImage&)>;
void resolveCollectedMaterialRecords(std::span<MaterialSlot>, const CollectedImageResolver&);
// Translate supported diffuse programs into the same fixed packets used by
// ordinary raster materials. Unsupported expressions return no candidate;
// the input slots remain usable by the generated-expression path.
std::optional<std::vector<MaterialSlot>> commonDiffuseSlots(std::span<const MaterialSlot>);
enum class MaterialEvaluation { SpecializedPrograms, CommonRecords };
// Scene-side upload owner. No SDK or GPU handles; prepared images are shared,
// shader classes and argument/resource records are owned. Frame-instance order
// is independent of material order and can change without retranslation.
class MaterialScene {
public:
  explicit MaterialScene(std::span<const std::shared_ptr<const mdl::DiffuseProgram>>);
  MaterialScene(std::span<const MaterialSlot>, uint32_t imageBase,
                bool rasterLit=false,
                MaterialEvaluation=MaterialEvaluation::SpecializedPrograms);
  bool commonRecords() const { return commonRecords_; }
  const mdl::DiffuseBatch &batch() const {return batch_;}
  bool hasProgram(uint32_t materialIndex) const {return programmed_.at(materialIndex)!=0;}
  // Empty when no compact raster class is present unless rasterLit was
  // requested; the all-common Lit dispatch still provides fallback functions.
  // Class indices match the retained batch records.
  const std::string &rasterDispatchSource() const {return rasterDispatchSource_;}
  // Texture views borrow this scene's images and use linear native storage;
  // program samplers apply gamma before filtering. Upload order is fixed.
  std::vector<Texture> textures() const;
  bool blends(uint32_t materialIndex) const { return blending_.at(materialIndex)!=0; }
  // Preparation demand only: positive cutoffs use depth-writing coverage.
  // Keep per-instance blending metadata intact for later threshold edits.
  std::vector<uint8_t> blendPipelineClasses(std::span<const float> opacityThresholds) const;
  // Use actual emitted frame instances, including point instances and subsets.
  // Transform-only updates can retain this mapping unchanged. Instance opacity
  // factors and cutout thresholds remain in ordinary Instance records.
  MaterialInstanceRecords instances(std::span<const uint32_t> materialIndices) const;
private:
  void appendResidentRecords(std::span<const MaterialSlot>, uint32_t imageBase);
  void classifyCoverage();
  mdl::DiffuseBatch batch_;
  std::string rasterDispatchSource_;
  std::vector<uint8_t> blending_;
  std::vector<uint8_t> needsCoverage_;
  std::vector<uint8_t> programmed_;
  std::vector<std::array<float,4>> uvTransforms_;
  bool commonRecords_{};
};
} // namespace ovr::materials
