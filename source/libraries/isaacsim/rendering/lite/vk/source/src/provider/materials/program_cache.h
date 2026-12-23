// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
// Persistent cache of compiled MDL compact programs (Phase 4).
//
// A program is a deterministic function of its recipe (programKey: module,
// definition, arguments, texture file stamps and image size), the MDL SDK,
// distiller and image plugin, the MDL modules it resolves and this renderer
// binary. The disk key hashes all of these; module files are fingerprinted by
// the stamps of every file under their directory (module-relative textures
// and imports) and under each MDL search path, as the runtime's own refresh
// compares stamps. Entries are written at the end of a scene, after deferred image
// copies have filled every program image. Loads are validated, and any
// failure is a miss. OVR_MDL_PROGRAM_CACHE=0 disables it;
// OVR_MDL_PROGRAM_CACHE_DIR and OVR_MDL_PROGRAM_CACHE_BYTES control storage.
#include <ovr/mdl/material.h>
#include <ovr/mdl/program.h>
#include <ovr/mdl/runtime.h>
#include <optional>
#include "core/content_cache.h"
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>

namespace ovr::materials {
// The SDK libraries and search paths this provider's MDL runtime uses.
mdl::RuntimeOptions materialRuntimeOptions();
class ProgramDiskCache {
public:
  static ProgramDiskCache *instance();
  ProgramDiskCache(std::filesystem::path directory, uint64_t budget);

  // metersPerSceneUnit and every compile option that changes programs belong
  // in the key; texture files are identified by content, not by stamp.
  // Empty when a dependency directory is too large to fingerprint.
  std::optional<content::Key> key(const mdl::MaterialSource &, const std::string &programKey,
                                  bool raster, float metersPerSceneUnit);
  std::shared_ptr<const mdl::DiffuseProgram> loadDiffuse(const content::Key &);
  std::shared_ptr<const mdl::RasterProgram> loadRaster(const content::Key &);
  void store(const content::Key &, const mdl::DiffuseProgram &);
  void store(const content::Key &, const mdl::RasterProgram &);
  // Re-stat dependencies from here on, as Runtime::refresh() does per scene.
  void beginScene();

private:
  std::optional<uint64_t> environment();
  std::optional<uint64_t> directoryStamp(const std::filesystem::path &);
  uint64_t fileContent(const std::string &path);
  template <class Program> std::shared_ptr<const Program> load(const content::Key &, bool raster);
  template <class Program> void storeProgram(const content::Key &, const Program &, bool raster);

  std::filesystem::path directory_;
  uint64_t budget_;
  std::mutex mutex_;
  std::optional<std::optional<uint64_t>> environment_;
  std::unordered_map<std::string, std::optional<uint64_t>> directories_;
  std::unordered_map<std::string, uint64_t> files_; // path + stamp -> content hash
  // Loaded images and modules are shared by content, as the SDK path shares
  // live snapshots within one runtime.
  std::unordered_map<uint64_t, std::weak_ptr<const mdl::ProgramImage>> images_;
  std::unordered_map<uint64_t, std::weak_ptr<const mdl::GlslModule>> modules_;
  uint64_t stored_{};
};
} // namespace ovr::materials
