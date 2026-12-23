// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <algorithm>
#include <deque>
#include <exception>
#include <future>
#include <mi/mdl_sdk.h>
#include <ovr/mdl/program.h>
#include <stdexcept>
#include <thread>
#include <unordered_map>
#include <utility>
namespace ovr::mdl::detail {
// The direct raster model intentionally approximates materials outside its
// supported expression set. Only this exception may become a per-source
// fallback; SDK, resource and transaction failures remain batch failures.
struct UnsupportedRasterProgram : std::runtime_error {
  using std::runtime_error::runtime_error;
};
// A UV-only diffuse program cannot represent this material's live shading
// state. This is an explicit renderer-model fallback, not an SDK failure.
struct UnsupportedUvProgramState : std::runtime_error {
  using std::runtime_error::runtime_error;
};
using ProgramTextures =
    std::unordered_map<std::string, std::shared_ptr<const ProgramTexture>>;
struct Dependencies;
// These tables never own payloads. Transaction-local copies are published only
// after commit; numeric shader keys avoid retaining expired source strings.
struct ProgramResources {
  std::unordered_map<std::string, std::weak_ptr<const ProgramImage>> images;
  std::unordered_map<std::string, std::weak_ptr<const ProgramTexture>> textures;
  std::unordered_multimap<size_t, std::weak_ptr<const GlslModule>> modules;
  void prune() {
    std::erase_if(images, [](const auto &entry) { return entry.second.expired(); });
    std::erase_if(textures,
                  [](const auto &entry) { return entry.second.expired(); });
    std::erase_if(modules,
                  [](const auto &entry) { return entry.second.expired(); });
  }
};
struct ProgramBatch {
  ProgramResources &resources;
  const Dependencies &dependencies;
  bool preferCompact{};
  uint32_t maxImageDimension{};
  ProgramTextures textures;
  std::unordered_map<std::string, std::shared_ptr<const ProgramImage>> images;
  std::unordered_map<std::string, DiffuseProgram> programs;
  // Source tiles remain owned until all pixel-only workers finish. No worker
  // calls the SDK, and no program is returned before drainImageCopies().
  std::vector<mi::base::Handle<const mi::neuraylib::ICanvas>> sourceCanvases;
  std::vector<mi::base::Handle<const mi::neuraylib::ITile>> sourceTiles;
  std::deque<std::future<void>> imageCopies;
  // File-only PNG jobs own their destination and path. Scene preparation may
  // transfer these beyond the SDK transaction and join before GPU upload.
  std::deque<std::future<void>> deferredPngCopies;
  bool deferStreamPng{};
  size_t imageWorkerLimit() const {
    return std::min<size_t>(16, std::max(1u, std::thread::hardware_concurrency()));
  }
  template <class Work> void submitImageCopy(Work &&work,
                                             size_t workerLimit = 16) {
    workerLimit = std::min(workerLimit,
                           size_t(std::max(1u, std::thread::hardware_concurrency())));
    if (imageCopies.size() >= workerLimit) {
      auto oldest = std::move(imageCopies.front());
      imageCopies.pop_front();
      oldest.get();
    }
    imageCopies.push_back(std::async(std::launch::async, std::forward<Work>(work)));
  }
  template <class Work> void submitStreamPngCopy(Work &&work) {
    if (!deferStreamPng) {
      submitImageCopy(std::forward<Work>(work), 32);
      return;
    }
    const size_t limit = std::min<size_t>(
        32, std::max(1u, std::thread::hardware_concurrency()));
    if (deferredPngCopies.size() >= limit) {
      auto oldest = std::move(deferredPngCopies.front());
      deferredPngCopies.pop_front();
      oldest.get();
    }
    deferredPngCopies.push_back(
        std::async(std::launch::async, std::forward<Work>(work)));
  }
  void drainImageCopies() {
    std::exception_ptr failure;
    while (!imageCopies.empty()) {
      auto next = std::move(imageCopies.front());
      imageCopies.pop_front();
      try { next.get(); }
      catch (...) { if (!failure) failure = std::current_exception(); }
    }
    if (failure) std::rethrow_exception(failure);
  }
  ~ProgramBatch() {
    for (auto &copy : imageCopies)
      if (copy.valid()) copy.wait();
    for (auto &copy : deferredPngCopies)
      if (copy.valid()) copy.wait();
  }
};
DiffuseProgram diffuseProgram(mi::neuraylib::INeuray *,
                              mi::neuraylib::ITransaction *,
                              const mi::neuraylib::ICompiled_material *,
                              ProgramBatch &,
                              const std::unordered_map<std::string, std::string> &);
RasterProgram rasterProgram(mi::neuraylib::INeuray *,
                            mi::neuraylib::ITransaction *,
                            const mi::neuraylib::ICompiled_material *,
                            ProgramBatch &,
                            const std::unordered_map<std::string, std::string> &);
} // namespace ovr::mdl::detail
