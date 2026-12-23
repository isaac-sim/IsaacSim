// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
#include <ovr/mdl/material.h>
#include <ovr/mdl/program.h>
#include <span>
#include <stdexcept>
#include <string>
#include <vector>

namespace ovr::mdl {
// The UV baker has proved that a material reads unsupported live shading
// state. Retrying the same recipe with the same bake options cannot succeed.
struct UnsupportedBakeState : std::runtime_error {
  using std::runtime_error::runtime_error;
};

struct RuntimeOptions {
  std::filesystem::path library;
  std::vector<std::filesystem::path> modulePaths;
  std::vector<std::filesystem::path> resourcePaths;
  // Explicit, matching SDK plugins, loaded before SDK startup.
  std::vector<std::filesystem::path> plugins;
};

struct MaterialInfo {
  std::string definition;
  std::size_t parameterCount{};
  std::string compiledHash;
  std::string distilledHash;
  std::vector<std::string> diagnostics;
};

struct RasterProgramResult {
  std::optional<RasterProgram> program;
  // Nonempty only for an expression outside the supported raster model.
  std::string unsupportedReason;
  // True only when the same distilled material also fails the UV baker's
  // unconditional live-state audit. Other raster rejections may still bake.
  bool uvBakeImpossible{};
};
struct DiffuseProgramResult {
  std::optional<DiffuseProgram> program;
  // Nonempty only when base color or opacity needs unsupported live state.
  std::string unsupportedReason;
};
enum class ImageCompletion {
  Complete,
  // File-backed PNG work may finish after the SDK transaction. Call
  // drainDeferredImages() before reading returned image pixels.
  DeferFileCopies,
};

// Standalone SDK owner. Public headers have no SDK, USD, OVStage or GPU types.
// One instance per SDK library/process; not a borrower of Kit's MDL service.
// Inspection calls are serialized; destruction requires callers to have joined.
class Runtime {
public:
  explicit Runtime(const RuntimeOptions &);
  ~Runtime();
  Runtime(const Runtime &) = delete;
  Runtime &operator=(const Runtime &) = delete;
  const std::string &sdkVersion() const noexcept;
  std::vector<std::string> distillationTargets() const;

  // Bootstrap diagnostic: load, instantiate using MDL defaults, compile, and
  // optionally distill. The simple material name must be unambiguous.
  // Returns owned metadata, not a GPU material or a retained SDK object.
  MaterialInfo inspectDefaultMaterial(const std::string &module,
                                      const std::string &material,
                                      const std::string &target = {});
  // Check module/import/default-resource files during preparation, never per
  // frame. Returns true when callers must invalidate their reflected types and
  // artifacts. Reloads are deferred until a material uses the dependency.
  bool refresh();
  // Evict decoded SDK canvases after owned program images have been copied.
  // A subsequent material compile reloads the original files on demand.
  void releaseDecodedImages();
  // Keep small source sets reusable between baking batches. Evict when the
  // source level-zero byte estimate exceeds the retained budget;
  // zero evicts unconditionally. Returns whether any images were retired.
  // Metadata-only estimation can count images not yet decoded and does not
  // bound decoder scratch, generated mipmaps or total process memory.
  bool releaseDecodedImages(size_t retainedBudgetBytes);
  bool hasResidentImages() const;
  // Partial program preparation can leave only file-backed PNG copies in
  // flight. Consumers must join before reading program image pixels.
  void drainDeferredImages();
  std::vector<Parameter> parameters(const MaterialSource &);
  MaterialArtifact compile(const MaterialSource &, const BakeOptions & = {});
  // Synchronous, atomic preparation of at most 64 materials in input order.
  // All SDK interfaces stay inside the transaction. On failure no artifacts
  // are returned and dependency/template updates are rolled back. Owned
  // artifacts returned by earlier successful calls remain valid.
  std::vector<MaterialArtifact> compileBatch(std::span<const MaterialSource>,
                                             const BakeOptions & = {});

  // Direct UV-only base-color/opacity programs. No channel baking or Vulkan
  // work occurs. A nonzero maximum image dimension selects an initial filtered
  // level for static 2D textures; zero retains original resolution. Constants
  // remain constants. The same original-material validation and atomic batch
  // rules apply. Unsupported state/resources throw; callers may explicitly
  // fall back to compileBatch. Returned data survive refresh and Runtime destruction.
  std::vector<DiffuseProgram>
  compileDiffusePrograms(std::span<const MaterialSource>,
                         float metersPerSceneUnit = 1,
                         ProgramTranslation = ProgramTranslation::CompactPreferred,
                         uint32_t maxImageDimension = 0);

  // Prepare valid diffuse programs beside explicitly unsupported UV-state
  // expressions. SDK/module/resource failures remain atomic batch failures.
  std::vector<DiffuseProgramResult>
  compileDiffuseProgramsPartial(std::span<const MaterialSource>,
                                float metersPerSceneUnit = 1,
                                uint32_t maxImageDimension = 0,
                                ImageCompletion = ImageCompletion::Complete);

  // General-raster expressions use the same owned source images and compact
  // evaluator as Fast Diffuse. A batch is atomic: any unsupported required
  // expression throws, so consumers can use their explicit baked fallback.
  std::vector<RasterProgram>
  compileRasterPrograms(std::span<const MaterialSource>,
                        float metersPerSceneUnit = 1,
                        uint32_t maxImageDimension = 0);

  // Bounded preparation in one transaction. Explicitly unsupported raster
  // expressions return a reason at their source index while valid programs
  // retain their owned images and class data. SDK/module/resource failures
  // still throw and roll back the entire batch. No partial result escapes on
  // those failures; callers may use smaller atomic batches to isolate them.
  std::vector<RasterProgramResult>
  compileRasterProgramsPartial(std::span<const MaterialSource>,
                               float metersPerSceneUnit = 1,
                               uint32_t maxImageDimension = 0,
                               ImageCompletion = ImageCompletion::Complete);

private:
  struct PreparedOutput;
  std::vector<PreparedOutput>
  compileBatchImpl(std::span<const MaterialSource>, const BakeOptions &,
                   bool programs, bool compact = false,
                   uint32_t maxImageDimension = 0, bool raster = false,
                   bool isolateUnsupportedProgram = false,
                   bool deferStreamPng = false);
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
} // namespace ovr::mdl
