// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "material_system.h"
#include "program_cache.h"
#include "mdl_config.h"
#include "ovgl_asset_io.h"
#include <algorithm>
#include <array>
#include <atomic>
#include <bit>
#include <cctype>
#include <chrono>
#include <condition_variable>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <mutex>
#include <regex>
#if defined(__linux__)
#include <dlfcn.h>
#endif
#include <limits>
#if defined(__GLIBC__)
#include <malloc.h>
// __GLIBC_PREREQ exists only with glibc, so test it inside this block.
#if __GLIBC_PREREQ(2, 33)
#define OVR_HAVE_MALLINFO2 1
#endif
#endif
#include <new>
#include <optional>
#include <ovr/half.h>
#include <ovr/mdl/diffuse_shader.h>
#include <ovr/mdl/raster_shader.h>
#include <sstream>
#include <stdexcept>
#include <type_traits>
#include <unordered_map>
#include <unordered_set>
namespace ovr::materials {
std::mutex &materialPreparationMutex() {
  static std::mutex mutex;
  return mutex;
}
std::shared_ptr<MaterialSystem> acquireSharedMaterialSystem() {
  struct Lifetime {
    std::mutex mutex;
    std::condition_variable retired;
    std::weak_ptr<MaterialSystem> shared;
    bool occupied{};
  };
  struct Owner {
    std::shared_ptr<Lifetime> lifetime;
    std::unique_ptr<MaterialSystem> material;
    explicit Owner(std::shared_ptr<Lifetime> value)
        : lifetime(std::move(value)), material(std::make_unique<MaterialSystem>()) {}
    ~Owner() {
      // A weak pointer expires before its object's destructor finishes. Keep
      // the SDK occupied until worker cleanup and SDK shutdown have completed.
      material.reset();
      {
        std::lock_guard lock(lifetime->mutex);
        lifetime->occupied = false;
      }
      lifetime->retired.notify_all();
    }
  };
  static const auto lifetime = std::make_shared<Lifetime>();
  std::unique_lock lock(lifetime->mutex);
  for (;;) {
    if (auto session = lifetime->shared.lock()) return session;
    if (!lifetime->occupied) break;
    lifetime->retired.wait(lock);
  }
  // Allocate the owner/control block before publishing occupied. The aliasing
  // pointer needs no allocation and the owner keeps synchronization alive even
  // if the last session is released during static destruction.
  auto owner = std::make_shared<Owner>(lifetime);
  std::shared_ptr<MaterialSystem> session(owner, owner->material.get());
  lifetime->occupied = true;
  lifetime->shared = session;
  return session;
}
namespace {
struct MdlSourceProfile {
  size_t resolves{}, metadataMisses{};
  double moduleMs{}, keyMs{}, lookupMs{}, queryMs{}, argumentMs{};
};
thread_local MdlSourceProfile sourceProfile;
double elapsedMs(std::chrono::steady_clock::time_point start,
                 std::chrono::steady_clock::time_point end) {
  return std::chrono::duration<double, std::milli>(end - start).count();
}
// The MDL runtime accepts up to 64 sources per transaction. A full wave lets
// image-copy workers overlap evaluation of later material classes.
constexpr size_t kProgramAnchorBatchSize = 64;
std::string setting(const char *name, const char *fallback) {
  const char *value = std::getenv(name);
  return value && *value ? value : fallback;
}
std::string mdlLibrary(const char *settingName, const char *filename,
                       const char *fallback) {
  if (const char *configured = std::getenv(settingName); configured && *configured)
    return configured;
#if defined(__linux__)
  Dl_info module{};
  if (dladdr(reinterpret_cast<void *>(&mdlLibrary), &module) && module.dli_fname) {
    const auto modulePath = std::filesystem::absolute(module.dli_fname);
    const auto bundled = modulePath.parent_path() / "mdl" / filename;
    if (std::filesystem::is_regular_file(bundled)) return bundled.string();
    // The build tree may use its configured SDK. A relocated copy must not
    // silently depend on an absolute path from the machine that built it.
    std::error_code moduleError, buildError;
    const auto resolvedModule = std::filesystem::weakly_canonical(modulePath, moduleError);
    const auto resolvedBuild =
        std::filesystem::weakly_canonical(OVR_MDL_BUILD_PROVIDER_PATH, buildError);
    if (!moduleError && !buildError && resolvedModule == resolvedBuild)
      return fallback;
    return bundled.string();
  }
  return filename;
#endif
  return fallback;
}
mdl::RuntimeOptions runtimeOptions() {
  mdl::RuntimeOptions result;
  result.library = mdlLibrary("OVR_MDL_LIBRARY", "libmdl_sdk.so", OVR_MDL_LIBRARY);
  result.plugins.emplace_back(
      mdlLibrary("OVR_MDL_DISTILLER", "mdl_distiller.so", OVR_MDL_DISTILLER));
  result.plugins.emplace_back(mdlLibrary("OVR_MDL_IMAGE_PLUGIN",
                                         "nv_openimageio.so", OVR_MDL_IMAGE_PLUGIN));
  // Semicolon-separated on all platforms; does not split drive letters or URIs.
  std::istringstream paths(setting("OVR_MDL_PATHS", ""));
  for (std::string path; std::getline(paths, path, ';');)
    if (!path.empty()) {
      result.modulePaths.emplace_back(path);
      result.resourcePaths.emplace_back(path);
    }
  return result;
}
void append(std::string &key, const std::string &value) {
  key += std::to_string(value.size()) + ":" + value;
}
using FileStampCache = std::unordered_map<std::string, std::string>;
std::string sourceKey(const mdl::MaterialSource &source, unsigned depth = 0,
                      FileStampCache *fileStamps = nullptr) {
  if (depth > 64)
    throw std::runtime_error("MDL connection graph exceeds depth limit");
  std::string result;
  append(result, source.module);
  append(result, source.definition);
  for (const auto &[name, argument] : source.arguments) {
    append(result, name);
    result += argument.call ? "call:" : "value:";
    if (argument.call) {
      append(result, sourceKey(*argument.call, depth + 1, fileStamps));
      continue;
    }
    result += std::to_string(unsigned(argument.kind)) + ":";
    append(result, argument.text);
    if (argument.kind == mdl::ValueKind::Texture && !argument.text.empty()) {
      // UDIM patterns ("<UDIM>") and unresolved paths have no single file:
      // fingerprint them as missing instead of aborting the frame (DSX's
      // roof materials threw "cannot get file size" here).
      auto stamp = [&] {
        std::error_code timeError, sizeError;
        const auto time = std::filesystem::last_write_time(argument.text, timeError);
        const auto size = std::filesystem::file_size(argument.text, sizeError);
        if (timeError || sizeError) return std::string("missing:");
        return std::to_string(time.time_since_epoch().count()) + ":" +
               std::to_string(size) + ":";
      };
      if (!fileStamps) result += stamp();
      else if (auto found = fileStamps->find(argument.text);
               found != fileStamps->end()) result += found->second;
      else {
        // Scope this cache to one preparation call. A later scene rebuild
        // rechecks source dependencies, while repeated material instances in
        // this transaction share the same filesystem fingerprint.
        auto value = stamp();
        result += fileStamps->emplace(argument.text, std::move(value)).first->second;
      }
    }
    result += std::to_string(std::bit_cast<uint32_t>(argument.gamma)) + ":";
    result += std::to_string(argument.numbers.size()) + ":";
    for (double value : argument.numbers)
      result += std::to_string(std::bit_cast<uint64_t>(value)) + ":";
  }
  return result;
}
std::string programKey(const mdl::MaterialSource &source,
                       uint32_t initialImageDimension,
                       FileStampCache *fileStamps = nullptr) {
  return std::to_string(initialImageDimension) + ":" +
         sourceKey(source, 0, fileStamps);
}
bool rebindableNumber(const mdl::Argument &argument) {
  if (argument.call || argument.numbers.empty() || argument.numbers.size() > 4 ||
      (argument.kind != mdl::ValueKind::Float &&
       argument.kind != mdl::ValueKind::Color &&
       argument.kind != mdl::ValueKind::Vector))
    return false;
  for (const double value : argument.numbers)
    if (!std::isfinite(value) ||
        std::abs(value) > std::numeric_limits<float>::max())
      return false;
  return true;
}
std::string classKey(const mdl::MaterialSource &source,
                     FileStampCache *fileStamps = nullptr) {
  auto shape = source;
  for (auto &[name, argument] : shape.arguments)
    if (rebindableNumber(argument))
      std::fill(argument.numbers.begin(), argument.numbers.end(), 0.);
  return sourceKey(shape, 0, fileStamps);
}
bool sameNumbers(const mdl::Argument &a, const mdl::Argument &b) {
  if (a.numbers.size() != b.numbers.size()) return false;
  for (size_t i = 0; i < a.numbers.size(); ++i)
    if (std::bit_cast<uint64_t>(a.numbers[i]) !=
        std::bit_cast<uint64_t>(b.numbers[i])) return false;
  return true;
}
std::string recipeDigest(const std::string &key) {
  uint64_t hash = 14695981039346656037ull;
  for (unsigned char byte : key)
    hash = (hash ^ byte) * 1099511628211ull;
  char digits[16];
  constexpr char hex[] = "0123456789abcdef";
  for (unsigned i = 0; i < 16; ++i)
    digits[15-i] = hex[(hash >> (i*4)) & 15];
  return "parametric:" + std::string(digits, sizeof(digits));
}
unsigned compactArity(const mdl::CompactNode &node) {
  using Op = mdl::CompactOp;
  switch (node.op) {
  case Op::Constant:
  case Op::Coordinate:
    return 0;
  case Op::Construct:
    return node.auxiliary;
  case Op::Component:
  case Op::Saturate:
  case Op::Texture:
  case Op::Normalize3:
  case Op::SquareRoot:
    return 1;
  case Op::Lerp:
  case Op::Select:
    return 3;
  case Op::NormalizedAverage:
    return 4;
  case Op::Add:
  case Op::Subtract:
  case Op::Multiply:
  case Op::Divide:
  case Op::Dot:
  case Op::Minimum:
  case Op::Maximum:
  case Op::Less:
  case Op::LessEqual:
  case Op::Greater:
  case Op::GreaterEqual:
  case Op::Equal:
  case Op::NotEqual:
    return 2;
  }
  return 5; // Unknown future operators cannot prove independence.
}
bool compactDependsOn(const mdl::CompactExpression &graph, uint32_t root,
                      uint32_t parameter) {
  if (root >= graph.nodes.size())
    return true;
  std::vector<uint8_t> seen(graph.nodes.size());
  std::vector<uint32_t> pending{root};
  while (!pending.empty()) {
    const auto index = pending.back();
    pending.pop_back();
    if (index == parameter)
      return true;
    if (index >= graph.nodes.size() || seen[index])
      continue;
    seen[index] = 1;
    const auto &node = graph.nodes[index];
    const auto count = compactArity(node);
    if (count > 4)
      return true;
    for (unsigned i = 0; i < count; ++i)
      pending.push_back(node.inputs[i]);
  }
  return false;
}
bool compactTintVector(const mdl::CompactExpression &graph, uint32_t root,
                       uint32_t parameter) {
  if (root >= graph.nodes.size() || parameter >= graph.nodes.size())
    return false;
  const auto &node = graph.nodes[root];
  if (root == parameter)
    return node.components == 3;
  if (node.op != mdl::CompactOp::Construct || node.components != 3 ||
      node.auxiliary != 3)
    return false;
  for (unsigned c = 0; c < 3; ++c) {
    if (node.inputs[c] >= graph.nodes.size())
      return false;
    const auto &component = graph.nodes[node.inputs[c]];
    if (component.op != mdl::CompactOp::Component ||
        component.inputs[0] != parameter || component.auxiliary != c)
      return false;
  }
  return true;
}
bool compactFactorableTint(const mdl::CompactExpression &graph,
                           uint32_t parameter) {
  using Op = mdl::CompactOp;
  if (graph.output >= graph.nodes.size() || parameter >= graph.nodes.size())
    return false;
  auto color = graph.output;
  const auto &output = graph.nodes[color];
  if (output.op == Op::NormalizedAverage) {
    const auto w1 = output.inputs[0], w2 = output.inputs[2];
    if (output.inputs[1] != output.inputs[3] || w1 >= graph.nodes.size() ||
        w2 >= graph.nodes.size() || graph.nodes[w1].op != Op::Saturate ||
        graph.nodes[w2].op != Op::Subtract || graph.nodes[w2].inputs[1] != w1 ||
        graph.nodes[w2].inputs[0] >= graph.nodes.size())
      return false;
    const auto &one = graph.nodes[graph.nodes[w2].inputs[0]];
    if (one.op != Op::Constant || one.components != 1 || one.value[0] != 1.f ||
        compactDependsOn(graph, w1, parameter))
      return false;
    color = output.inputs[1];
  }
  if (color >= graph.nodes.size())
    return false;
  if (graph.nodes[color].op == Op::Construct &&
      graph.nodes[color].auxiliary == 1)
    color = graph.nodes[color].inputs[0];
  if (color >= graph.nodes.size() || graph.nodes[color].op != Op::Saturate)
    return false;
  const auto multiply = graph.nodes[color].inputs[0];
  if (multiply >= graph.nodes.size() ||
      graph.nodes[multiply].op != Op::Multiply ||
      graph.nodes[multiply].components != 3)
    return false;
  const auto &product = graph.nodes[multiply];
  for (unsigned side = 0; side < 2; ++side)
    if (compactTintVector(graph, product.inputs[side], parameter) &&
        !compactDependsOn(graph, product.inputs[1 - side], parameter))
      return true;
  return false;
}
std::optional<std::string>
factorableTintParameter(const mdl::RasterProgram &program,
                        const mdl::MaterialSource &source) {
  if (!program.parameterizationSafe || !program.baseColor.compact ||
      program.baseColor.expression)
    return {};
  for (const auto &binding : program.parameters) {
    if (binding.channel != 0 || binding.node == UINT32_MAX)
      continue;
    const auto argument = source.arguments.find(binding.name);
    if (argument == source.arguments.end() ||
        !rebindableNumber(argument->second) ||
        (argument->second.kind != mdl::ValueKind::Vector &&
         argument->second.kind != mdl::ValueKind::Color) ||
        argument->second.numbers.size() < 3 ||
        std::find(program.staticParameters.begin(),
                  program.staticParameters.end(),
                  binding.name) != program.staticParameters.end())
      continue;
    const auto bindings = std::count_if(
        program.parameters.begin(), program.parameters.end(),
        [&](const auto &other) { return other.name == binding.name; });
    if (bindings != 1)
      continue;
    if (compactFactorableTint(*program.baseColor.compact, binding.node))
      return binding.name;
  }
  return {};
}
bool tintWithinUnitRange(const mdl::BakedValue &value,
                         const mdl::Argument &argument) {
  for (unsigned c = 0; c < 3; ++c) {
    if (value.scale[c] != 1.f)
      return false;
    const auto low =
        value.pixels().empty() ? value.constant[c] : value.pixelMin[c];
    const auto high =
        value.pixels().empty() ? value.constant[c] : value.pixelMax[c];
    if (!value.pixels().empty() && !value.pixelBoundsValid)
      return false;
    const auto tint = float(argument.numbers[c]);
    if (!std::isfinite(low) || !std::isfinite(high) || !std::isfinite(tint) ||
        std::min(low * tint, high * tint) < 0.f ||
        std::max(low * tint, high * tint) > 1.f)
      return false;
  }
  return true;
}
bool equivalentBakedMaterial(const mdl::MaterialArtifact &left,
                             const mdl::MaterialArtifact &right) {
  auto close = [](float a, float b) {
    return std::isfinite(a) && std::isfinite(b) && std::abs(a - b) <= 2e-6f;
  };
  for (unsigned channel = 0; channel < unsigned(mdl::Channel::Count);
       ++channel) {
    const auto &a = left.values[channel], &b = right.values[channel];
    if (a.width != b.width || a.height != b.height ||
        a.pixels().size() != b.pixels().size())
      return false;
    for (unsigned c = 0; c < 4; ++c)
      if (!close(a.constant[c], b.constant[c]) ||
          !close(a.scale[c], b.scale[c]))
        return false;
    for (size_t i = 0; i < a.pixels().size(); ++i)
      if (!close(a.pixels()[i], b.pixels()[i]))
        return false;
  }
  return true;
}
template<class Program>
std::conditional_t<std::is_const_v<Program>, const mdl::ProgramValue,
                   mdl::ProgramValue> *
programChannel(Program &program, uint32_t channel) {
  if (channel == 0) return &program.baseColor;
  if (channel == 1) return &program.opacity;
  if constexpr (std::is_same_v<std::remove_const_t<Program>, mdl::RasterProgram>) {
    if (channel >= 2 && channel < 2 + uint32_t(mdl::Channel::Count) &&
        channel != 2 + uint32_t(mdl::Channel::BaseColor) &&
        channel != 2 + uint32_t(mdl::Channel::Opacity))
      return &program.channel(mdl::Channel(channel - 2));
  }
  return nullptr;
}
template<class Program>
std::shared_ptr<const Program> rebindCompact(
    const Program &prototype,
    const mdl::MaterialSource &anchor, const mdl::MaterialSource &source,
    const std::string &sourceIdentity) {
  if (!prototype.parameterizationSafe ||
      prototype.baseColor.expression || prototype.opacity.expression ||
      anchor.arguments.size() != source.arguments.size())
    return {};
  auto result = std::make_shared<Program>(prototype);
  std::array<std::shared_ptr<mdl::CompactExpression>,
             2 + uint32_t(mdl::Channel::Count)> graphs{};
  for (const auto &[name, argument] : source.arguments) {
    const auto old = anchor.arguments.find(name);
    if (old == anchor.arguments.end() ||
        old->second.kind != argument.kind || old->second.text != argument.text ||
        old->second.gamma != argument.gamma ||
        bool(old->second.call) != bool(argument.call)) return {};
    if (sameNumbers(old->second, argument)) continue;
    if (!rebindableNumber(old->second) || !rebindableNumber(argument) ||
        std::find(prototype.staticParameters.begin(),
                  prototype.staticParameters.end(), name) !=
            prototype.staticParameters.end()) return {};
    bool found = false;
    for (const auto &binding : prototype.parameters) {
      if (binding.name != name) continue;
      auto *value = programChannel(*result, binding.channel);
      const auto *original = programChannel(prototype, binding.channel);
      if (!value || !original) return {};
      std::array<float, 4> *destination = nullptr;
      const std::array<float, 4> *before = nullptr;
      unsigned width = 0;
      if (binding.node == UINT32_MAX) {
        if (original->compact) return {};
        destination = &value->constant;
        before = &original->constant;
        width = original->components;
      } else {
        if (!original->compact || binding.node >= original->compact->nodes.size())
          return {};
        if (!graphs[binding.channel])
          graphs[binding.channel] =
              std::make_shared<mdl::CompactExpression>(*original->compact);
        auto &node = graphs[binding.channel]->nodes[binding.node];
        const auto &oldNode = original->compact->nodes[binding.node];
        if (node.op != mdl::CompactOp::Constant) return {};
        destination = &node.value;
        before = &oldNode.value;
        width = node.components;
      }
      if (argument.numbers.size() != width) return {};
      // The SDK class graph must contain the original authored value itself.
      // A conversion or folded expression is not safe for direct replacement.
      for (unsigned i = 0; i < width; ++i)
        if (std::bit_cast<uint32_t>((*before)[i]) !=
            std::bit_cast<uint32_t>(float(old->second.numbers[i]))) return {};
      for (unsigned i = 0; i < width; ++i)
        (*destination)[i] = float(argument.numbers[i]);
      found = true;
    }
    if (!found) return {};
  }
  for (uint32_t channel = 0; channel < graphs.size(); ++channel)
    if (graphs[channel]) programChannel(*result,channel)->compact = graphs[channel];
  static std::atomic<uint64_t> nextGeneration{0};
  result->compiledHash = recipeDigest(sourceIdentity);
  result->generation = (uint64_t(1) << 63) | ++nextGeneration;
  return result;
}
} // namespace
void reportMdlSourceProfile() {
  if (!std::getenv("OVR_PROFILE_MDL_SOURCE")) return;
  std::fprintf(stderr,
      "OVR MDL source resolves=%zu metadata-misses=%zu module=%.3f key=%.3f lookup=%.3f query=%.3f arguments=%.3f ms\n",
      sourceProfile.resolves, sourceProfile.metadataMisses,
      sourceProfile.moduleMs, sourceProfile.keyMs,
      sourceProfile.lookupMs, sourceProfile.queryMs,
      sourceProfile.argumentMs);
  sourceProfile = {};
}
MaterialSystem::MaterialSystem() : runtime_(runtimeOptions()) {
  auto resolution = setting("OVR_MDL_BAKE_RESOLUTION", "256");
  size_t count{};
  auto value = std::stoul(resolution, &count);
  if (count != resolution.size() || !value || value > 4096)
    throw std::runtime_error("OVR_MDL_BAKE_RESOLUTION must be in [1,4096]");
  bake_.resolution = uint32_t(value);
  // Expressions that read only normal, tangent frame or animation time bake
  // in the canonical tangent frame at the evaluation time (baker.cpp). DSX:
  // 1,478 materials otherwise fall back to the general approximation.
  // Position and transform state stays rejected. OVR_MDL_STATIC_STATE=0 restores
  // the strict audit.
  bake_.allowStaticState = setting("OVR_MDL_STATIC_STATE", "1") != "0";
}
MaterialSystem::~MaterialSystem() { finishImageEviction(); }
void MaterialSystem::releaseDecodedImages() {
#if defined(OVR_HAVE_MALLINFO2)
  const size_t before = size_t(mallinfo2().fordblks);
#endif
  runtime_.releaseDecodedImages();
#if defined(OVR_HAVE_MALLINFO2)
  // The SDK releases large decoded canvases after a scene build, but glibc
  // can retain their pages in arenas indefinitely. Reclaim only after a
  // substantial increase in free arena space, on the existing cleanup worker.
  constexpr size_t kMinimumFree = size_t(512) << 20;
  constexpr size_t kMinimumGrowth = size_t(128) << 20;
  const size_t free = size_t(mallinfo2().fordblks);
  const size_t released = free > before ? free - before : 0;
  if (free < lastTrimFreeBytes_ && released < kMinimumGrowth) {
    lastTrimFreeBytes_ = free;
    return;
  }
  if (free < kMinimumFree ||
      (released < kMinimumGrowth &&
       free - std::min(free, lastTrimFreeBytes_) < kMinimumGrowth))
    return;
  lastTrimFreeBytes_ = free;
  const auto began = std::chrono::steady_clock::now();
  const int trimmed = malloc_trim(0);
  if (std::getenv("OVR_PROFILE_LOAD"))
    std::fprintf(stderr, "OVR MDL image-cleanup trim=%d free-arena-bytes=%zu elapsed=%.3f ms\n",
                 trimmed, free,
                 std::chrono::duration<double, std::milli>(
                     std::chrono::steady_clock::now() - began).count());
#endif
}
void MaterialSystem::finishImageEviction() noexcept {
  if (!imageEviction_.valid()) return;
  try { imageEviction_.get(); }
  catch (const std::exception &error) {
    std::fprintf(stderr, "OVR MDL image eviction failed: %s\n", error.what());
  }
}
void MaterialSystem::setSceneUnits(float units) {
  if (bake_.metersPerSceneUnit != units) {
    bake_.metersPerSceneUnit = units;
    unbakeableRasterRecipes_.clear();
    active_.clear();
    previous_.clear();
    activePrograms_.clear();
    previousPrograms_.clear();
    activeRasterPrograms_.clear();
    previousRasterPrograms_.clear();
    artifacts_.clear();
    images_.clear();
    textures_.clear();
    bytes_ = 0;
  }
}
mdl::RuntimeOptions materialRuntimeOptions() { return runtimeOptions(); }
void MaterialSystem::storeCompiledPrograms() {
  auto *disk = ProgramDiskCache::instance();
  if (disk) {
    for (const auto &[recipe, key] : pendingProgramStores_)
      if (const auto found = activePrograms_.find(recipe);
          found != activePrograms_.end() && found->second)
        disk->store(key, *found->second);
    for (const auto &[recipe, key] : pendingRasterStores_)
      if (const auto found = activeRasterPrograms_.find(recipe);
          found != activeRasterPrograms_.end() && found->second)
        disk->store(key, *found->second);
  }
  pendingProgramStores_.clear();
  pendingRasterStores_.clear();
}
void MaterialSystem::beginScene() {
  pendingProgramStores_.clear();
  pendingRasterStores_.clear();
  if (auto *disk = ProgramDiskCache::instance()) disk->beginScene();
  finishImageEviction();
  runtime_.drainDeferredImages();
  sceneImageBatchActive_ = true;
  normalizedModules_.clear();
  unbakeableRasterRecipes_.clear();
  previous_ = std::move(active_);
  active_.clear();
  previousPrograms_ = std::move(activePrograms_);
  activePrograms_.clear();
  previousRasterPrograms_ = std::move(activeRasterPrograms_);
  activeRasterPrograms_.clear();
  if (runtime_.refresh()) {
    parameters_.clear();
    active_.clear();
    previous_.clear();
    activePrograms_.clear();
    previousPrograms_.clear();
    activeRasterPrograms_.clear();
    previousRasterPrograms_.clear();
    artifacts_.clear();
    images_.clear();
    textures_.clear();
    bytes_ = 0;
  }
}
void MaterialSystem::endScene() {
  bool imagesComplete = false;
  try { finishPendingImageCopies(); imagesComplete = true; }
  catch (const std::exception &error) {
    std::fprintf(stderr, "OVR MDL deferred image preparation failed: %s\n", error.what());
  }
  catch (...) {
    std::fprintf(stderr, "OVR MDL deferred image preparation failed\n");
  }
  // Program images are complete only after the deferred copies finished.
  if (imagesComplete) storeCompiledPrograms();
  pendingProgramStores_.clear();
  pendingRasterStores_.clear();
  sceneImageBatchActive_ = false;
  finishImageEviction();
  previous_.clear();
  previousPrograms_.clear();
  previousRasterPrograms_.clear();
  for (auto it = textures_.begin(); it != textures_.end();) {
    if (it->second.expired())
      it = textures_.erase(it);
    else
      ++it;
  }
  if (std::getenv("OVR_PROFILE_LOAD"))
    try {
      std::unordered_set<const void *> activeImages, allImages;
      size_t activeBytes = 0, allBytes = 0;
      auto visit = [&](const auto &artifact, auto &seen, size_t &bytes) {
        for (const auto &texture : artifact->textures)
          if (seen.insert(texture->pixels.get()).second)
            bytes += texture->pixels->capacity();
      };
      for (const auto &[key, artifact] : active_)
        visit(artifact, activeImages, activeBytes);
      allImages = activeImages;
      allBytes = activeBytes;
      for (const auto &[key, entry] : artifacts_)
        visit(entry.value, allImages, allBytes);
      std::fprintf(
          stderr,
          "OVR MDL retained active-materials=%zu cache-materials=%zu "
          "active-images=%zu active-encoded-capacity-bytes=%zu "
          "union-images=%zu "
          "union-encoded-capacity-bytes=%zu cache-accounted-bytes=%zu\n",
          active_.size(), artifacts_.size(), activeImages.size(), activeBytes,
          allImages.size(), allBytes, bytes_);
      std::unordered_set<const mdl::ProgramImage *> programImages;
      size_t programImageBytes = 0;
      for (const auto &[key, program] : activePrograms_)
        for (const auto &texture : program->bindings.textures)
          if (texture && texture->image && programImages.insert(texture->image.get()).second)
            programImageBytes += texture->image->pixels.capacity();
      for (const auto &[key, program] : activeRasterPrograms_)
        for (const auto &texture : program->bindings.textures)
          if (texture && texture->image && programImages.insert(texture->image.get()).second)
            programImageBytes += texture->image->pixels.capacity();
      std::fprintf(stderr,
          "OVR MDL programs diffuse-materials=%zu raster-materials=%zu original-images=%zu "
          "original-capacity-bytes=%zu\n",
          activePrograms_.size(), activeRasterPrograms_.size(),
          programImages.size(), programImageBytes);
    } catch (const std::exception &) {
      std::fprintf(stderr, "OVR MDL retained unavailable\n");
    }
  if (runtime_.hasResidentImages() || imagesRetiredDuringPrepare_) {
    // Early batch retirement must still reach the ordinary background
    // reclamation policy after scene preparation has finished.
    imagesRetiredDuringPrepare_ = false;
    try {
      imageEviction_ = std::async(std::launch::async,
                                  [this] { releaseDecodedImages(); });
    } catch (const std::exception &) {
      try { releaseDecodedImages(); }
      catch (const std::exception &error) {
        std::fprintf(stderr, "OVR MDL image eviction failed: %s\n", error.what());
      }
    }
  }
}
void MaterialSystem::finishPendingImageCopies() {
  try { runtime_.drainDeferredImages(); }
  catch (...) {
    // No later scene may reuse a program whose owned image failed to fill.
    activePrograms_.clear();
    previousPrograms_.clear();
    activeRasterPrograms_.clear();
    previousRasterPrograms_.clear();
    throw;
  }
}
namespace {
bool remoteModule(const std::string &module) {
  const auto scheme = module.find("://");
  return scheme != std::string::npos && scheme > 0 && scheme < 16 &&
         module.rfind("file://", 0) != 0;
}
// A release directory such as "2023_2_1": collected libraries often omit it.
bool versionComponent(const std::string &name) {
  bool separator = false;
  for (const unsigned char c : name) {
    if (c == '_' || c == '.') separator = true;
    else if (!std::isdigit(c)) return false;
  }
  return separator && std::isdigit(static_cast<unsigned char>(name.front()));
}
// "<root>/<host>/<url path>" for an http(s)/omniverse URL; empty if the
// URL escapes its host.
std::filesystem::path cachePath(const std::filesystem::path &root,
                                const std::string &url) {
  std::string rest = url.substr(url.find("://") + 3);
  rest.resize(std::min(rest.size(), rest.find_first_of("?#")));
  std::filesystem::path out = root;
  std::istringstream stream(rest);
  for (std::string part; std::getline(stream, part, '/');) {
    if (part.empty() || part == ".") continue;
    if (part == "..") return {};
    out /= part;
  }
  return out;
}
// The URL of `reference` relative to the directory of `base`.
std::string relativeUrl(const std::string &base, std::string reference) {
  std::string directory = base.substr(0, base.rfind('/'));
  while (reference.rfind("../", 0) == 0 || reference.rfind("./", 0) == 0) {
    if (reference[1] == '/') { reference.erase(0, 2); continue; }
    const auto slash = directory.rfind('/');
    if (slash == std::string::npos || slash < directory.find("://") + 3) return {};
    directory.resize(slash);
    reference.erase(0, 3);
  }
  return directory + "/" + reference;
}
// S3 treats "//" as a path component; collected stages mean "/".
std::string collapseSlashes(const std::string &url) {
  const auto scheme = url.find("://");
  std::string out = url.substr(0, scheme + 3);
  for (size_t i = scheme + 3; i < url.size(); ++i)
    if (!(url[i] == '/' && out.back() == '/')) out += url[i];
  return out;
}
// Plain http(s) through libcurl, loaded on first use: OmniClient may be
// absent or a different version than the headers this build selected
// ("loaded OmniClient version differs"). Easy-interface option numbers are
// part of libcurl's stable ABI.
bool curlRead(const std::string &url, std::vector<uint8_t> &out, std::string &error) {
  using Easy = void *;
  struct Api {
    Easy (*init)();
    int (*setopt)(Easy, int, ...);
    int (*perform)(Easy);
    void (*cleanup)(Easy);
    const char *(*strerror)(int);
  };
  // libcurl is loaded on Linux only.
#if defined(__linux__)
  static const Api *api = [] () -> const Api * {
    void *library = dlopen("libcurl.so.4", RTLD_NOW | RTLD_LOCAL);
    if (!library) library = dlopen("libcurl.so", RTLD_NOW | RTLD_LOCAL);
    if (!library) return nullptr;
    static Api loaded{
        reinterpret_cast<Easy (*)()>(dlsym(library, "curl_easy_init")),
        reinterpret_cast<int (*)(Easy, int, ...)>(dlsym(library, "curl_easy_setopt")),
        reinterpret_cast<int (*)(Easy)>(dlsym(library, "curl_easy_perform")),
        reinterpret_cast<void (*)(Easy)>(dlsym(library, "curl_easy_cleanup")),
        reinterpret_cast<const char *(*)(int)>(dlsym(library, "curl_easy_strerror"))};
    return loaded.init && loaded.setopt && loaded.perform && loaded.cleanup ? &loaded : nullptr;
  }();
#else
  static const Api *api = nullptr;
#endif
  if (!api) { error += "; libcurl is not available"; return false; }
  Easy easy = api->init();
  if (!easy) { error += "; curl_easy_init failed"; return false; }
  out.clear();
  using Write = size_t (*)(char *, size_t, size_t, void *);
  const Write write = [](char *data, size_t size, size_t count, void *user) -> size_t {
    auto &bytes = *static_cast<std::vector<uint8_t> *>(user);
    if (bytes.size() + size * count > (size_t(256) << 20)) return 0;
    bytes.insert(bytes.end(), data, data + size * count);
    return size * count;
  };
  constexpr int kUrl = 10002, kWriteFunction = 20011, kWriteData = 10001, kFollow = 52,
                kTimeout = 13, kFailOnError = 45, kUserAgent = 10018;
  api->setopt(easy, kUrl, url.c_str());
  api->setopt(easy, kWriteFunction, write);
  api->setopt(easy, kWriteData, static_cast<void *>(&out));
  api->setopt(easy, kFollow, 1L);
  api->setopt(easy, kTimeout, 60L);
  api->setopt(easy, kFailOnError, 1L);
  api->setopt(easy, kUserAgent, "ovr-mdl-fetch");
  const int code = api->perform(easy);
  api->cleanup(easy);
  if (code != 0) {
    error += std::string("; curl: ") + (api->strerror ? api->strerror(code) : std::to_string(code));
    return false;
  }
  return !out.empty() || (error += "; empty response", false);
}
bool fetchToCache(const std::string &url, const std::filesystem::path &target,
                  std::string &error) {
  std::error_code ec;
  if (std::filesystem::is_regular_file(target, ec) &&
      std::filesystem::file_size(target, ec) > 0)
    return true;
  std::vector<uint8_t> bytes;
  // OmniClient first (omniverse:// and authenticated servers), then libcurl
  // for plain http(s).
  if (!ovgl::detail::read_asset_bytes(url, bytes, error, 256u << 20, 60000) &&
      !((url.rfind("http://", 0) == 0 || url.rfind("https://", 0) == 0) &&
        curlRead(url, bytes, error)))
    return false;
  error.clear();
  std::filesystem::create_directories(target.parent_path(), ec);
  auto temporary = target;
  temporary += ".part";
  {
    std::ofstream out(temporary, std::ios::binary | std::ios::trunc);
    out.write(reinterpret_cast<const char *>(bytes.data()),
              std::streamsize(bytes.size()));
    if (!out) { error = "cannot write " + temporary.string(); return false; }
  }
  std::filesystem::rename(temporary, target, ec);
  if (ec) { error = ec.message(); return false; }
  return true;
}
// Fetch a module, the modules it imports by relative name and the resources
// it names relatively, as tools/fetch_mdl_mirror.py in the harness does.
// Absolute imports (::nvidia::...) resolve through OVR_MDL_PATHS as for any
// module. Returns the module's cache path, or empty with `error` set.
std::filesystem::path fetchModuleTree(const std::string &url,
                                      const std::filesystem::path &root,
                                      std::unordered_set<std::string> &seen,
                                      std::string &error) {
  const auto clean = collapseSlashes(url);
  const auto target = cachePath(root, clean);
  if (target.empty()) { error = "URL escapes its host"; return {}; }
  if (!seen.insert(clean).second) return target;
  if (!fetchToCache(clean, target, error)) return {};
  std::ifstream input(target, std::ios::binary);
  const std::string text((std::istreambuf_iterator<char>(input)),
                         std::istreambuf_iterator<char>());
  static const std::regex resource(
      R"re("([^"\n]+\.(png|jpe?g|exr|tiff?|hdr|tga|bmp|dds|ies|bsdf|mbsdf|vdb))")re",
      std::regex::icase);
  for (std::sregex_iterator it(text.begin(), text.end(), resource), end; it != end; ++it) {
    const std::string name = (*it)[1];
    if (name.find("://") != std::string::npos || name.front() == '/') continue;
    const auto resourceUrl = relativeUrl(clean, name);
    if (resourceUrl.empty() || !seen.insert(resourceUrl).second) continue;
    std::string ignored; // a missing thumbnail must not fail the material
    fetchToCache(resourceUrl, cachePath(root, resourceUrl), ignored);
  }
  static const std::regex import(
      R"re((?:^|\n)\s*(?:export\s+)?(?:import|using)\s+((?:\.\.?::)+[\w:]+?)(?:::\*|::\w+)?\s*(?:import\s+[^;]*)?;)re");
  for (std::sregex_iterator it(text.begin(), text.end(), import), end; it != end; ++it) {
    std::string name = (*it)[1];
    std::string prefix;
    while (name.rfind("..::", 0) == 0 || name.rfind(".::", 0) == 0) {
      if (name[1] == '.') prefix += "../";
      name.erase(0, name.find("::") + 2);
    }
    std::vector<std::string> segments;
    for (size_t start = 0;;) {
      const auto next = name.find("::", start);
      segments.push_back(name.substr(start, next - start));
      if (next == std::string::npos) break;
      start = next + 2;
    }
    // The tail may name a definition rather than a module: try longest first.
    for (size_t count = segments.size(); count > 0; --count) {
      std::string relative = prefix;
      for (size_t i = 0; i < count; ++i) relative += (i ? "/" : "") + segments[i];
      const auto moduleUrl = relativeUrl(clean, relative + ".mdl");
      if (moduleUrl.empty()) break;
      if (seen.count(moduleUrl)) break;
      std::string ignored;
      if (!fetchModuleTree(moduleUrl, root, seen, ignored).empty()) break;
      seen.erase(moduleUrl);
    }
  }
  return target;
}
std::filesystem::path urlCacheRoot() {
  if (const char *root = std::getenv("OVR_MDL_URL_CACHE"); root && *root)
    return root;
  if (const char *xdg = std::getenv("XDG_CACHE_HOME"); xdg && *xdg)
    return std::filesystem::path(xdg) / "ovr" / "mdl-url";
  if (const char *home = std::getenv("HOME"); home && *home)
    return std::filesystem::path(home) / ".cache" / "ovr" / "mdl-url";
  return {};
}
} // namespace
void MaterialSystem::setModuleMirrorHints(
    std::span<const std::string> directories) {
  // Every ancestor of a hinted directory is a candidate root: a collect keeps
  // "<root>/<host>/<url path>" or "<root>/Library/<url path>" beside the
  // layers that reference them.
  std::unordered_set<std::string> seen;
  std::vector<std::string> ancestors;
  for (const auto &directory : directories) {
    std::filesystem::path path(directory);
    for (int depth = 0; depth < 48 && !path.empty() && path != path.root_path();
         ++depth, path = path.parent_path())
      if (seen.insert(path.string()).second) ancestors.push_back(path.string());
      else break; // its ancestors are already present
  }
  const auto components = [](const std::string &path) {
    return std::count(path.begin(), path.end(), '/');
  };
  std::sort(ancestors.begin(), ancestors.end(),
            [&](const std::string &a, const std::string &b) {
              const auto da = components(a), db = components(b);
              return da != db ? da > db : a < b;
            });
  mirrorRoots_.clear();
  std::istringstream roots(setting("OVR_MDL_URL_ROOTS", ""));
  for (std::string root; std::getline(roots, root, ';');)
    if (!root.empty()) mirrorRoots_.push_back(std::move(root));
  mirrorRoots_.insert(mirrorRoots_.end(), ancestors.begin(), ancestors.end());
  // Modules fetched by an earlier load (OVR_MDL_URL_FETCH) are a mirror too.
  if (const auto cache = urlCacheRoot(); !cache.empty())
    mirrorRoots_.push_back(cache.string());
}
std::string MaterialSystem::fetchedModule(const std::string &url) {
  // Network access at load is opt-in: OVR_MDL_URL_FETCH=1 reads URL-named
  // modules through OmniClient (as RTX does) into OVR_MDL_URL_CACHE, default
  // ~/.cache/ovr/mdl-url, laid out as <host>/<url path> so later loads find
  // them as a mirror without the network.
  if (setting("OVR_MDL_URL_FETCH", "0") != "1") return {};
  const auto root = urlCacheRoot();
  if (root.empty()) return {};
  static std::mutex fetching;
  std::lock_guard lock(fetching);
  std::unordered_set<std::string> seen;
  std::string error;
  const auto started = std::chrono::steady_clock::now();
  const auto path = fetchModuleTree(url, root, seen, error);
  if (path.empty()) {
    std::fprintf(stderr, "OVR MDL fetch failed url=%s: %s\n", url.c_str(), error.c_str());
    return {};
  }
  std::fprintf(stderr, "OVR MDL fetched url=%s files=%zu %.0f ms cache=%s\n", url.c_str(),
               seen.size(), std::chrono::duration<double, std::milli>(
                   std::chrono::steady_clock::now() - started).count(), path.c_str());
  std::error_code ec;
  const auto canonical = std::filesystem::canonical(path, ec);
  return ec ? path.string() : canonical.string();
}
std::string MaterialSystem::mirroredModule(const std::string &url) const {
  std::string rest = url.substr(url.find("://") + 3);
  rest.resize(std::min(rest.size(), rest.find_first_of("?#")));
  std::vector<std::string> parts; // host, then the path's components
  std::istringstream stream(rest);
  for (std::string part; std::getline(stream, part, '/');) {
    if (part.empty() || part == ".") continue;
    if (part == "..") return {};
    parts.push_back(std::move(part));
  }
  if (parts.size() < 2) return {};
  // Candidate relative paths, most specific first: host and path, the path,
  // then shorter suffixes down to "directory/file"; each also without release
  // directories. A bare file name is never matched: names repeat across
  // libraries.
  std::vector<std::vector<std::string>> forms{parts};
  std::vector<std::string> unversioned;
  for (size_t i = 0; i < parts.size(); ++i)
    if (i == 0 || i + 1 == parts.size() || !versionComponent(parts[i]))
      unversioned.push_back(parts[i]);
  if (unversioned.size() != parts.size()) forms.push_back(std::move(unversioned));
  std::vector<std::pair<size_t, std::string>> candidates;
  for (const auto &form : forms)
    for (size_t first = 0; first + 2 <= form.size(); ++first) {
      std::string joined;
      for (size_t i = first; i < form.size(); ++i)
        joined += (i == first ? "" : "/") + form[i];
      if (std::none_of(candidates.begin(), candidates.end(),
                       [&](const auto &c) { return c.second == joined; }))
        candidates.emplace_back(form.size() - first, std::move(joined));
    }
  std::stable_sort(candidates.begin(), candidates.end(),
                   [](const auto &a, const auto &b) { return a.first > b.first; });
  for (const auto &[length, candidate] : candidates)
    for (const auto &root : mirrorRoots_) {
      std::error_code error;
      const auto path = std::filesystem::path(root) / candidate;
      if (!std::filesystem::is_regular_file(path, error)) continue;
      const auto canonical = std::filesystem::canonical(path, error);
      if (!error) return canonical.string();
    }
  return {};
}
mdl::MaterialSource MaterialSystem::resolve(mdl::MaterialSource source,
                                            const ReadArgument &read) {
  const bool profile = std::getenv("OVR_PROFILE_MDL_SOURCE") != nullptr;
  const auto began = profile ? std::chrono::steady_clock::now()
                             : std::chrono::steady_clock::time_point{};
  if (source.module.rfind("::", 0) != 0) {
    const auto cached = normalizedModules_.find(source.module);
    if (cached != normalizedModules_.end()) {
      source.module = cached->second;
    } else {
      const std::string original = source.module;
      std::filesystem::path path(original);
      if (remoteModule(original) && setting("OVR_MDL_URL_MIRROR", "1") != "0") {
        // The SDK compiles files. A collected stage usually carries the
        // library it names by URL; use that copy, and fetch only on request.
        auto local = mirroredModule(original);
        if (local.empty()) local = fetchedModule(original);
        if (local.empty())
          throw std::runtime_error(
              "MDL module URL has no local copy (searched the scene's asset "
              "directories, OVR_MDL_URL_ROOTS and the fetch cache; "
              "OVR_MDL_URL_FETCH=1 downloads it) [" + original + "]");
        if (std::getenv("OVR_PROFILE_LOAD"))
          std::fprintf(stderr, "OVR MDL module mirror url=%s local=%s\n",
                       original.c_str(), local.c_str());
        source.module = std::move(local);
      } else if (path.parent_path().empty() && path.extension() == ".mdl" &&
          !std::filesystem::exists(path))
        source.module = "::" + path.stem().string();
      else
        source.module = std::filesystem::canonical(path).string();
      normalizedModules_.emplace(original, source.module);
    }
  }
  const auto normalized = profile ? std::chrono::steady_clock::now()
                                  : std::chrono::steady_clock::time_point{};
  const auto definitionKey = sourceKey(source);
  const auto keyed = profile ? std::chrono::steady_clock::now()
                             : std::chrono::steady_clock::time_point{};
  auto params = parameters_.find(definitionKey);
  const auto lookedUp = profile ? std::chrono::steady_clock::now()
                                : std::chrono::steady_clock::time_point{};
  const bool metadataMiss = params == parameters_.end();
  if (metadataMiss)
    params =
        parameters_.emplace(definitionKey, runtime_.parameters(source)).first;
  const auto metadataReady = profile ? std::chrono::steady_clock::now()
                                     : std::chrono::steady_clock::time_point{};
  if (profile && metadataMiss)
    std::fprintf(stderr,
        "OVR MDL source metadata module=%s definition=%s params=%zu query=%.3f ms\n",
        source.module.c_str(), source.definition.c_str(), params->second.size(),
        elapsedMs(lookedUp, metadataReady));
  for (const auto &parameter : params->second)
    if (auto argument = read(parameter))
      source.arguments[parameter.name] = std::move(*argument);
  if (profile) {
    const auto finished = std::chrono::steady_clock::now();
    ++sourceProfile.resolves;
    sourceProfile.metadataMisses += metadataMiss;
    sourceProfile.moduleMs += elapsedMs(began, normalized);
    sourceProfile.keyMs += elapsedMs(normalized, keyed);
    sourceProfile.lookupMs += elapsedMs(keyed, lookedUp);
    sourceProfile.queryMs += elapsedMs(lookedUp, metadataReady);
    sourceProfile.argumentMs += elapsedMs(metadataReady, finished);
  }
  return source;
}
std::string MaterialSystem::key(const mdl::MaterialSource &source) {
  return sourceKey(source);
}
namespace {
template<class Program, class Cache, class Compile, class Assemble>
std::vector<std::shared_ptr<const Program>> prepareCompactPrograms(
    std::span<const mdl::MaterialSource> sources, uint32_t imageDimension,
    mdl::Runtime &runtime, Cache &active, Cache &previous,
    const Compile &compilePrograms, const Assemble &assemble,
    const char *profile,
    std::unordered_set<std::string> *unbakeableRecipes = nullptr,
    std::vector<std::pair<std::string, std::array<uint64_t, 2>>> *pendingStores = nullptr,
    float metersPerSceneUnit = 1) {
  if (!imageDimension || imageDimension > 4096)
    throw std::invalid_argument("Initial MDL image dimension must be in [1,4096]");
  const bool profileLoad=std::getenv("OVR_PROFILE_LOAD")!=nullptr;
  const auto began=std::chrono::steady_clock::now();
  Cache additions;
  std::vector<std::string> keys;
  keys.reserve(sources.size());
  struct Work { size_t source; std::string key; };
  std::vector<Work> work;
  work.reserve(sources.size());
  std::unordered_map<std::string, size_t> groupByClass;
  std::vector<std::vector<size_t>> groups;
  FileStampCache fileStamps;
  for (size_t i = 0; i < sources.size(); ++i) {
    keys.push_back(programKey(sources[i], imageDimension, &fileStamps));
    const auto &key = keys.back();
    if (active.contains(key) || additions.contains(key)) continue;
    if (const auto old = previous.find(key); old != previous.end()) {
      additions.emplace(key, old->second);
      continue;
    }
    const size_t index = work.size();
    work.push_back({i, key});
    additions.emplace(key, nullptr);
    const auto groupKey = classKey(sources[i], &fileStamps);
    const auto [entry, inserted] = groupByClass.emplace(groupKey, groups.size());
    if (inserted) groups.emplace_back();
    groups[entry->second].push_back(index);
  }
  const auto classified=std::chrono::steady_clock::now();
  auto *disk = pendingStores ? ProgramDiskCache::instance() : nullptr;
  constexpr bool raster = std::is_same_v<Program, mdl::RasterProgram>;
  size_t diskHits = 0;
  auto compile = [&](std::span<const size_t> requested) {
    // Persistent hits skip the SDK; misses are compiled and stored at endScene.
    std::vector<size_t> missed;
    std::span<const size_t> indices = requested;
    if (disk) {
      missed.reserve(requested.size());
      for (const auto index : requested) {
        const auto &entry = work[index];
        try {
          const auto key = disk->key(sources[entry.source], entry.key, raster, metersPerSceneUnit);
          if (key) {
            std::shared_ptr<const Program> hit;
            if constexpr (raster) hit = disk->loadRaster(*key);
            else hit = disk->loadDiffuse(*key);
            if (hit) {
              additions.at(entry.key) = std::move(hit);
              ++diskHits;
              continue;
            }
            pendingStores->emplace_back(entry.key, *key);
          }
        } catch (const std::bad_alloc &) { throw; }
        catch (const std::exception &) {}
        missed.push_back(index);
      }
      indices = missed;
      if (indices.empty()) return;
    }
    std::vector<mdl::MaterialSource> pending;
    pending.reserve(indices.size());
    for (auto index : indices) pending.push_back(sources[work[index].source]);
    auto programs = compilePrograms(pending);
    if (programs.size()!=indices.size())
      throw std::logic_error("MDL program batch returned a different source count");
    for (size_t i = 0; i < programs.size(); ++i) {
      if constexpr (std::is_same_v<std::remove_cvref_t<decltype(programs[i])>,
                                   mdl::RasterProgramResult> ||
                    std::is_same_v<std::remove_cvref_t<decltype(programs[i])>,
                                   mdl::DiffuseProgramResult>) {
        if (programs[i].program)
          additions.at(work[indices[i]].key) =
              std::make_shared<const Program>(std::move(*programs[i].program));
        else {
          if (programs[i].unsupportedReason.empty())
            throw std::logic_error("Unsupported MDL program has no fallback reason");
          if constexpr (std::is_same_v<std::remove_cvref_t<decltype(programs[i])>,
                                       mdl::RasterProgramResult>)
            if (programs[i].uvBakeImpossible && unbakeableRecipes)
              unbakeableRecipes->insert(sourceKey(pending[i]));
          // A model limitation changes the rendered result. Keep its reason
          // visible even without performance profiling; prewarm already
          // deduplicates identical recipes before this preparation call.
          std::fprintf(stderr,"OVR MDL %s approximation definition=%s reason=%s\n",
              profile,pending[i].definition.c_str(),programs[i].unsupportedReason.c_str());
        }
      } else
        additions.at(work[indices[i]].key) =
            std::make_shared<const Program>(std::move(programs[i]));
    }
  };
  std::vector<size_t> anchors;
  anchors.reserve(groups.size());
  for (const auto &group : groups) anchors.push_back(group.front());
  // Bounded SDK canvas lifetime without sacrificing image parallelism within
  // each definition wave. Published programs own their source-image copies.
  for (size_t first = 0; first < anchors.size(); first += kProgramAnchorBatchSize) {
    compile(std::span<const size_t>(anchors).subspan(
        first, std::min(kProgramAnchorBatchSize, anchors.size() - first)));
    if (first + kProgramAnchorBatchSize < anchors.size())
      runtime.releaseDecodedImages();
  }
  const auto anchored=std::chrono::steady_clock::now();
  std::vector<size_t> fallback, reboundIndices;
  const bool verifyParametric = std::getenv("OVR_MDL_VERIFY_PARAMETRIC") != nullptr;
  size_t reboundCount = 0;
  for (const auto &group : groups) {
    const auto &anchor = work[group.front()];
    const auto &preparedAnchor = additions.at(anchor.key);
    if (!preparedAnchor) {
      for (size_t j = 1; j < group.size(); ++j)
        fallback.push_back(group[j]);
      continue;
    }
    const auto &prototype = *preparedAnchor;
    for (size_t j = 1; j < group.size(); ++j) {
      const auto &variant = work[group[j]];
      auto rebound = rebindCompact(prototype, sources[anchor.source],
                                   sources[variant.source], variant.key);
      if (rebound) {
        additions.at(variant.key) = std::move(rebound);
        if (verifyParametric) reboundIndices.push_back(group[j]);
        ++reboundCount;
      } else fallback.push_back(group[j]);
    }
  }
  const auto rebound=std::chrono::steady_clock::now();
  for (size_t first = 0; first < fallback.size(); first += 64)
    compile(std::span<const size_t>(fallback).subspan(
        first, std::min<size_t>(64, fallback.size() - first)));
  const auto fallbackCompiled=std::chrono::steady_clock::now();
  if (verifyParametric) {
    for (size_t first = 0; first < reboundIndices.size(); first += 64) {
      const size_t count = std::min<size_t>(64, reboundIndices.size() - first);
      std::vector<mdl::MaterialSource> requested;
      requested.reserve(count);
      for (size_t j = 0; j < count; ++j)
        requested.push_back(sources[work[reboundIndices[first + j]].source]);
      const auto ordinary = compilePrograms(requested);
      if (ordinary.size()!=count)
        throw std::logic_error("MDL verification batch returned a different source count");
      for (size_t j = 0; j < count; ++j) {
        const auto &fast = *additions.at(work[reboundIndices[first + j]].key);
        const Program &reference = [&]() -> const Program & {
          if constexpr (std::is_same_v<std::remove_cvref_t<decltype(ordinary[j])>,
                                       mdl::RasterProgramResult> ||
                        std::is_same_v<std::remove_cvref_t<decltype(ordinary[j])>,
                                       mdl::DiffuseProgramResult>) {
            if (!ordinary[j].program)
              throw std::runtime_error("Parametric rebind accepted unsupported SDK variant");
            return *ordinary[j].program;
          } else return ordinary[j];
        }();
        const auto a = assemble(fast), b = assemble(reference);
        if (a.source != b.source ||
            a.bindings.arguments != b.bindings.arguments ||
            a.bindings.textures.size() != b.bindings.textures.size())
          throw std::runtime_error("Parametric MDL program differs from SDK preparation");
        for (size_t t = 0; t < a.bindings.textures.size(); ++t) {
          const auto &left = a.bindings.textures[t],
                     &right = b.bindings.textures[t];
          if (bool(left) != bool(right))
            throw std::runtime_error("Parametric MDL texture presence differs");
          if (left && (left->gamma != right->gamma ||
                       left->image->width != right->image->width ||
                       left->image->height != right->image->height ||
                       left->image->format != right->image->format ||
                       left->image->pixels != right->image->pixels))
            throw std::runtime_error("Parametric MDL texture differs");
        }
      }
    }
  }
  if (profileLoad) {
    auto elapsed=[](auto first,auto last) {
      return std::chrono::duration<double,std::milli>(last-first).count();
    };
    std::fprintf(stderr,
        "OVR MDL %s parametric unique=%zu classes=%zu rebound=%zu fallback=%zu disk-hits=%zu\n",
        profile, work.size(), groups.size(), reboundCount, fallback.size(), diskHits);
    std::fprintf(stderr,
        "OVR MDL %s phases classify=%.3f anchors=%.3f rebind=%.3f fallback=%.3f ms\n",
        profile,elapsed(began,classified),elapsed(classified,anchored),
        elapsed(anchored,rebound),elapsed(rebound,fallbackCompiled));
  }
  std::vector<std::shared_ptr<const Program>> result;
  result.reserve(keys.size());
  for (const auto &key : keys) {
    const auto old = active.find(key);
    result.push_back(old == active.end() ? additions.at(key) : old->second);
  }
  std::erase_if(additions, [](const auto &entry) {return !entry.second;});
  // Reserve before publication: a failed allocation leaves active ownership
  // unchanged and the caller's retained records intact.
  active.reserve(active.size() + additions.size());
  active.merge(additions);
  return result;
}
template<class Program, class Prepare>
std::vector<std::shared_ptr<const Program>> prewarmCompactPrograms(
    std::span<const mdl::MaterialSource> sources, uint32_t imageDimension,
    mdl::Runtime &runtime, const Prepare &prepare,
    const std::function<bool()> &cancelled = {}) {
  if (!imageDimension || imageDimension > 4096)
    throw std::invalid_argument("Initial MDL image dimension must be in [1,4096]");
  const bool profileLoad=std::getenv("OVR_PROFILE_LOAD")!=nullptr;
  const auto began=std::chrono::steady_clock::now();
  std::vector<std::shared_ptr<const Program>> result(sources.size());
  // Failure isolation must visit each exact recipe at most once. Otherwise a
  // repeated unsupported material is bisected to many identical SDK retries.
  std::unordered_map<std::string, size_t> firstByRecipe;
  std::vector<std::pair<size_t, size_t>> duplicates;
  std::unordered_map<std::string, size_t> classIds;
  std::vector<std::vector<size_t>> classes;
  FileStampCache fileStamps;
  for (size_t i = 0; i < sources.size(); ++i) {
    if((i & 31u)==0 && cancelled && cancelled()) break;
    std::string groupKey;
    try {
      auto [entry, inserted] = firstByRecipe.emplace(
          programKey(sources[i], imageDimension, &fileStamps), i);
      if (!inserted) {
        duplicates.emplace_back(i, entry->second);
        continue;
      }
      groupKey = classKey(sources[i], &fileStamps);
    }
    catch (const std::bad_alloc &) { throw; }
    catch (const std::exception &) { continue; }
    const auto [entry, inserted] = classIds.emplace(std::move(groupKey), classes.size());
    if (inserted) classes.emplace_back();
    classes[entry->second].push_back(i);
  }
  const auto grouped=std::chrono::steady_clock::now();
  size_t attempts=0,failedAttempts=0;
  double sdkMilliseconds=0;
  auto tryPrepare = [&](std::span<const size_t> indices) -> bool {
    if(cancelled && cancelled()) return true;
    std::vector<mdl::MaterialSource> batch;
    batch.reserve(indices.size());
    for (size_t index : indices) batch.push_back(sources[index]);
    ++attempts;
    const auto started=std::chrono::steady_clock::now();
    std::vector<std::shared_ptr<const Program>> prepared;
    try {
      prepared = prepare(batch);
      const double milliseconds=std::chrono::duration<double,std::milli>(
          std::chrono::steady_clock::now()-started).count();
      sdkMilliseconds+=milliseconds;
    } catch (const std::bad_alloc &) { throw; }
    catch (const std::logic_error &) { throw; }
    catch (const std::exception &error) {
      const double milliseconds=std::chrono::duration<double,std::milli>(
          std::chrono::steady_clock::now()-started).count();
      sdkMilliseconds+=milliseconds;
      ++failedAttempts;
      if (profileLoad)
        std::fprintf(stderr,
            "OVR MDL prewarm failed sources=%zu elapsed=%.3f reason=%s\n",
            indices.size(), milliseconds, error.what());
      return false;
    }
    if(prepared.size()!=indices.size())
      throw std::logic_error("MDL prewarm batch returned a different source count");
    for (size_t i = 0; i < indices.size(); ++i)
      result[indices[i]] = std::move(prepared[i]);
    return true;
  };
  auto isolateMembers = [&](auto &&self, std::span<const size_t> indices,
                            bool knownFailed) -> void {
    if(cancelled && cancelled()) return;
    if (!knownFailed && tryPrepare(indices)) return;
    if (indices.size() == 1) return;
    const size_t left = indices.size() / 2;
    self(self, indices.first(left), false);
    self(self, indices.subspan(left), false);
  };
  auto isolateClasses = [&](size_t first, size_t count) {
    std::vector<size_t> indices;
    for (size_t i = first; i < first + count; ++i)
      indices.insert(indices.end(), classes[i].begin(), classes[i].end());
    if (tryPrepare(indices)) return;
    // A failure in a mixed-class batch gives no evidence that either half of
    // its class list is bad. Split directly by topology class so a failed
    // source cannot repeatedly force unrelated classes through the SDK.
    if (count == 1) isolateMembers(isolateMembers, indices, true);
    else for (size_t i = first; i < first + count; ++i)
      isolateMembers(isolateMembers, classes[i], false);
  };
  for (size_t first = 0; first < classes.size(); first += kProgramAnchorBatchSize) {
    if(cancelled && cancelled()) break;
    isolateClasses(first,
                   std::min(kProgramAnchorBatchSize, classes.size() - first));
    if (first + kProgramAnchorBatchSize < classes.size())
      runtime.releaseDecodedImages();
  }
  for (const auto &[index, first] : duplicates)
    result[index] = result[first];
  if (profileLoad) {
    size_t unsupportedRecipes=0;
    for (const auto &[key, first] : firstByRecipe)
      unsupportedRecipes+=!result[first];
    std::fprintf(stderr,
        "OVR MDL prewarm sources=%zu exact-recipes=%zu duplicates=%zu unsupported-recipes=%zu unsupported-paths=%zu\n",
        sources.size(), firstByRecipe.size(), duplicates.size(), unsupportedRecipes,
        std::count(result.begin(), result.end(), nullptr));
    std::fprintf(stderr,
        "OVR MDL prewarm phases group=%.3f sdk=%.3f total=%.3f attempts=%zu failed-attempts=%zu ms\n",
        std::chrono::duration<double,std::milli>(grouped-began).count(),sdkMilliseconds,
        std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-began).count(),
        attempts,failedAttempts);
  }
  return result;
}
} // namespace
std::vector<std::shared_ptr<const mdl::DiffuseProgram>>
MaterialSystem::prepareDiffusePrograms(std::span<const mdl::MaterialSource> sources,
                                       uint32_t initialImageDimension) {
  return prepareCompactPrograms<mdl::DiffuseProgram>(
      sources, initialImageDimension, runtime_, activePrograms_, previousPrograms_,
      [&](std::span<const mdl::MaterialSource> batch) {
        return runtime_.compileDiffusePrograms(
            batch, bake_.metersPerSceneUnit,
            mdl::ProgramTranslation::CompactPreferred, initialImageDimension);
      },
      mdl::assembleDiffuseShader, "diffuse", nullptr, &pendingProgramStores_, bake_.metersPerSceneUnit);
}
std::vector<std::shared_ptr<const mdl::DiffuseProgram>>
MaterialSystem::prepareDiffuseProgramsPartial(
    std::span<const mdl::MaterialSource> sources,
    uint32_t initialImageDimension) {
  return prepareCompactPrograms<mdl::DiffuseProgram>(
      sources, initialImageDimension, runtime_, activePrograms_, previousPrograms_,
      [&](std::span<const mdl::MaterialSource> batch) {
        return runtime_.compileDiffuseProgramsPartial(
            batch, bake_.metersPerSceneUnit, initialImageDimension,
            sceneImageBatchActive_ && !std::getenv("OVR_MDL_VERIFY_PARAMETRIC")
                ? mdl::ImageCompletion::DeferFileCopies
                : mdl::ImageCompletion::Complete);
      },
      mdl::assembleDiffuseShader, "diffuse-partial", nullptr, &pendingProgramStores_, bake_.metersPerSceneUnit);
}
std::vector<std::shared_ptr<const mdl::DiffuseProgram>>
MaterialSystem::prewarmDiffusePrograms(std::span<const mdl::MaterialSource> sources,
                                       uint32_t initialImageDimension,
                                       const std::function<bool()> &cancelled) {
  return prewarmCompactPrograms<mdl::DiffuseProgram>(
      sources, initialImageDimension, runtime_,
      [&](std::span<const mdl::MaterialSource> batch) {
        return prepareDiffuseProgramsPartial(batch, initialImageDimension);
      },cancelled);
}
std::vector<std::shared_ptr<const mdl::RasterProgram>>
MaterialSystem::prepareRasterPrograms(std::span<const mdl::MaterialSource> sources,
                                      uint32_t initialImageDimension) {
  return prepareCompactPrograms<mdl::RasterProgram>(
      sources, initialImageDimension, runtime_, activeRasterPrograms_,
      previousRasterPrograms_,
      [&](std::span<const mdl::MaterialSource> batch) {
        return runtime_.compileRasterPrograms(
            batch, bake_.metersPerSceneUnit, initialImageDimension);
      },
      mdl::assembleRasterShader, "raster", nullptr, &pendingRasterStores_, bake_.metersPerSceneUnit);
}
std::vector<std::shared_ptr<const mdl::RasterProgram>>
MaterialSystem::prepareRasterProgramsPartial(
    std::span<const mdl::MaterialSource> sources,
    uint32_t initialImageDimension) {
  return prepareCompactPrograms<mdl::RasterProgram>(
      sources, initialImageDimension, runtime_, activeRasterPrograms_,
      previousRasterPrograms_,
      [&](std::span<const mdl::MaterialSource> batch) {
        return runtime_.compileRasterProgramsPartial(
            batch, bake_.metersPerSceneUnit, initialImageDimension,
            sceneImageBatchActive_ && !std::getenv("OVR_MDL_VERIFY_PARAMETRIC")
                ? mdl::ImageCompletion::DeferFileCopies
                : mdl::ImageCompletion::Complete);
      },
      mdl::assembleRasterShader, "raster-partial", &unbakeableRasterRecipes_, &pendingRasterStores_, bake_.metersPerSceneUnit);
}
std::vector<std::shared_ptr<const mdl::RasterProgram>>
MaterialSystem::prewarmRasterPrograms(std::span<const mdl::MaterialSource> sources,
                                      uint32_t initialImageDimension,
                                      const std::function<bool()> &cancelled) {
  return prewarmCompactPrograms<mdl::RasterProgram>(
      sources, initialImageDimension, runtime_,
      [&](std::span<const mdl::MaterialSource> batch) {
        return prepareRasterProgramsPartial(batch, initialImageDimension);
      },cancelled);
}
std::shared_ptr<const PreparedMaterial>
MaterialSystem::prepare(const mdl::MaterialSource &source,
                        const GpuMaterialParams &defaults) {
  return prepareImpl(source, defaults, nullptr);
}
void MaterialSystem::prepareBatch(std::span<const mdl::MaterialSource> sources,
                                  const GpuMaterialParams &defaults,
                                  const std::function<bool()> &cancelled) {
  // Keep failures within one MDL definition. A batch containing one
  // unsupported expression must not discard unrelated materials and force
  // their individual recompilation during mesh assembly.
  const bool profileLoad = std::getenv("OVR_PROFILE_LOAD") != nullptr;
  const auto began = std::chrono::steady_clock::now();
  double sdkMilliseconds = 0.0, uploadMilliseconds = 0.0;
  size_t attempts = 0, failedAttempts = 0;
  const auto obsolete = [&] { return cancelled && cancelled(); };
  if (obsolete()) return;
  std::unordered_set<std::string> parametricPrepared;
  if (!bake_.baseColorOpacityOnly && sources.size() >= 64) {
    // Probe class topology once for large numeric-variant families. Only an
    // exact post-multiply tint with an inactive clamp can reuse a neutral
    // legacy bake; every other graph retains the normal SDK path below.
    FileStampCache stamps;
    const bool verify = std::getenv("OVR_MDL_VERIFY_PARAMETRIC") != nullptr;
    constexpr size_t kMinimumTintVariants = 64;
    std::unordered_map<std::string, size_t> familySizes;
    for (size_t i = 0; i < sources.size(); ++i) {
      if ((i & 63u) == 0 && obsolete()) return;
      const auto &source = sources[i];
      std::string family;
      append(family, source.module);
      append(family, source.definition);
      ++familySizes[family];
    }
    std::unordered_set<std::string> unique;
    std::unordered_map<std::string, std::vector<size_t>> classes;
    for (size_t i = 0; i < sources.size(); ++i) {
      if ((i & 63u) == 0 && obsolete()) return;
      std::string family;
      append(family, sources[i].module);
      append(family, sources[i].definition);
      if (familySizes[family] < kMinimumTintVariants)
        continue;
      const auto recipe = sourceKey(sources[i], 0, &stamps);
      if (!unique.insert(recipe).second)
        continue;
      const auto key = "full:" + recipe;
      if (active_.count(key) || previous_.count(key) || artifacts_.count(key))
        continue;
      classes[classKey(sources[i], &stamps)].push_back(i);
    }
    size_t candidates = 0, prepared = 0, anchors = 0;
    double probeMs = 0, bakeMs = 0, rebindMs = 0;
    const auto milliseconds = [](auto begin) {
      return std::chrono::duration<double, std::milli>(
                 std::chrono::steady_clock::now() - begin)
          .count();
    };
    for (const auto &[shape, indices] : classes) {
      if (obsolete()) return;
      if (indices.size() < kMinimumTintVariants)
        continue;
      ++candidates;
      std::optional<std::string> tintName;
      std::vector<std::string> staticParameters;
      try {
        const auto beganProbe = std::chrono::steady_clock::now();
        auto program = runtime_.compileRasterProgramsPartial(
            std::span(&sources[indices.front()], 1), bake_.metersPerSceneUnit,
            1);
        probeMs += milliseconds(beganProbe);
        if (program.size() == 1 && program.front().program) {
          tintName = factorableTintParameter(*program.front().program,
                                             sources[indices.front()]);
          if (tintName)
            staticParameters =
                std::move(program.front().program->staticParameters);
        }
      } catch (const std::bad_alloc &) {
        throw;
      } catch (const std::exception &) {
        continue;
      }
      if (!tintName)
        continue;
      std::unordered_map<std::string, std::vector<size_t>> neutralGroups;
      for (auto index : indices) {
        if (obsolete()) return;
        auto neutral = sources[index];
        auto argument = neutral.arguments.find(*tintName);
        if (argument == neutral.arguments.end() ||
            !rebindableNumber(argument->second) ||
            argument->second.numbers.size() < 3)
          continue;
        std::fill_n(argument->second.numbers.begin(), 3, 1.);
        neutralGroups[sourceKey(neutral, 0, &stamps)].push_back(index);
      }
      for (const auto &[neutralKey, members] : neutralGroups) {
        if (obsolete()) return;
        if (members.size() < kMinimumTintVariants)
          continue;
        auto neutral = sources[members.front()];
        std::fill_n(neutral.arguments.at(*tintName).numbers.begin(), 3, 1.);
        try {
          // The class compiler marks parameters used for static texture and
          // sampling decisions. Changing one of those requires a new proof;
          // ordinary numeric values remain in the same verified topology.
          bool sameStatic = true;
          for (const auto &name : staticParameters) {
            const auto anchor = sources[indices.front()].arguments.find(name);
            const auto variant = neutral.arguments.find(name);
            if (anchor == sources[indices.front()].arguments.end() ||
                variant == neutral.arguments.end() ||
                anchor->second.kind != variant->second.kind ||
                anchor->second.text != variant->second.text ||
                anchor->second.gamma != variant->second.gamma ||
                bool(anchor->second.call) != bool(variant->second.call) ||
                !sameNumbers(anchor->second, variant->second)) {
              sameStatic = false;
              break;
            }
          }
          if (!sameStatic)
            continue;
          const auto beganBake = std::chrono::steady_clock::now();
          const auto artifact = runtime_.compile(neutral, bake_);
          bakeMs += milliseconds(beganBake);
          ++anchors;
          const auto &base = artifact[mdl::Channel::BaseColor];
          static std::atomic<uint64_t> generation{0};
          const auto beganRebind = std::chrono::steady_clock::now();
          std::vector<size_t> reboundMembers;
          if (verify)
            reboundMembers.reserve(members.size());
          for (auto index : members) {
            if (obsolete()) return;
            const auto &source = sources[index];
            const auto &tint = source.arguments.at(*tintName);
            if (!tintWithinUnitRange(base, tint))
              continue;
            auto rebound = artifact;
            auto &color = rebound.values[unsigned(mdl::Channel::BaseColor)];
            for (unsigned c = 0; c < 3; ++c)
              if (color.pixels().empty())
                color.constant[c] *= float(tint.numbers[c]);
              else
                color.scale[c] = float(tint.numbers[c]);
            const auto recipe = sourceKey(source, 0, &stamps);
            rebound.compiledHash = recipeDigest(recipe);
            rebound.generation = (uint64_t(1) << 63) | ++generation;
            prepareImpl(source, defaults, &rebound);
            parametricPrepared.insert("full:" + recipe);
            if (verify)
              reboundMembers.push_back(index);
            ++prepared;
          }
          rebindMs += milliseconds(beganRebind);
          if (verify)
            for (size_t first = 0; first < reboundMembers.size(); first += 64) {
              if (obsolete()) return;
              const auto count =
                  std::min<size_t>(64, reboundMembers.size() - first);
              std::vector<mdl::MaterialSource> batch;
              batch.reserve(count);
              for (size_t j = 0; j < count; ++j)
                batch.push_back(sources[reboundMembers[first + j]]);
              const auto ordinary = runtime_.compileBatch(batch, bake_);
              for (size_t j = 0; j < count; ++j) {
                auto rebound = artifact;
                auto &color = rebound.values[unsigned(mdl::Channel::BaseColor)];
                const auto &tint = batch[j].arguments.at(*tintName);
                for (unsigned c = 0; c < 3; ++c)
                  if (color.pixels().empty())
                    color.constant[c] *= float(tint.numbers[c]);
                  else
                    color.scale[c] = float(tint.numbers[c]);
                if (!equivalentBakedMaterial(rebound, ordinary[j]))
                  throw std::logic_error(
                      "Parametric legacy MDL bake differs from SDK variant");
              }
            }
        } catch (const std::bad_alloc &) {
          throw;
        } catch (const std::exception &) {
          if (verify)
            throw;
          /* Exact SDK fallback below. */
        }
      }
    }
    if (anchors)
      runtime_.releaseDecodedImages();
    if (profileLoad)
      std::fprintf(stderr,
                   "OVR MDL legacy-tint classes=%zu anchors=%zu rebound=%zu "
                   "probe=%.3f bake=%.3f rebind=%.3f ms\n",
                   candidates, anchors, prepared, probeMs, bakeMs, rebindMs);
  }
  std::vector<std::vector<size_t>> families;
  std::unordered_map<std::string, size_t> familyIndices;
  std::unordered_set<std::string> seen;
  auto tryPrepare = [&](std::span<const mdl::MaterialSource> group,
                        size_t familyCount) -> bool {
    std::vector<mdl::MaterialArtifact> artifacts;
    const auto sdkStarted = std::chrono::steady_clock::now();
    ++attempts;
    try {
      artifacts = runtime_.compileBatch(group, bake_);
      const double elapsed = std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now() - sdkStarted).count();
      sdkMilliseconds += elapsed;
      if (profileLoad)
        std::fprintf(stderr,
            "OVR MDL legacy transaction families=%zu first-module=%s first-definition=%s recipes=%zu sdk_ms=%.3f status=ready\n",
            familyCount,
            group.front().module.c_str(), group.front().definition.c_str(),
            group.size(), elapsed);
    } catch (const std::bad_alloc &) {
      throw;
    } catch (const std::exception &error) {
      const double elapsed = std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now() - sdkStarted).count();
      sdkMilliseconds += elapsed;
      ++failedAttempts;
      if (group.size() == 1 &&
          dynamic_cast<const mdl::UnsupportedBakeState *>(&error))
        unbakeableRasterRecipes_.insert(sourceKey(group.front()));
      if (profileLoad)
        std::fprintf(stderr,
            "OVR MDL legacy transaction families=%zu first-module=%s first-definition=%s recipes=%zu sdk_ms=%.3f status=failed reason=%s\n",
            familyCount,
            group.front().module.c_str(), group.front().definition.c_str(),
            group.size(), elapsed, error.what());
      // An ordinary prewarm failure cannot reject a shader that scene assembly
      // never uses. Only the baker's typed, unconditional live-state rejection
      // can suppress a later retry of the exact same recipe and bake profile.
      return false;
    }
    // Baked artifacts own their pixels independently of the SDK. Retire large
    // source sets before converting results or preparing the next batch, while
    // retaining small sets and their bake/template reuse until endScene().
    try {
      imagesRetiredDuringPrepare_ |= runtime_.releaseDecodedImages(size_t(512) << 20);
    } catch (const std::bad_alloc &) {
      throw;
    } catch (const std::exception &error) {
      // Keep completed artifacts usable if optional early cleanup fails. The
      // ordinary endScene cleanup will retry without the retention budget.
      std::fprintf(stderr, "OVR MDL batch image retirement deferred: %s\n", error.what());
    }
    const auto uploadStarted = std::chrono::steady_clock::now();
    for (size_t i = 0; i < group.size(); ++i) {
      if (obsolete()) return false;
      prepareImpl(group[i], defaults, &artifacts[i]);
    }
    uploadMilliseconds += std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - uploadStarted).count();
    return true;
  };
  auto isolate = [&](auto &&self,
                     std::span<const mdl::MaterialSource> group) -> void {
    if (obsolete() || tryPrepare(group, 1) || group.size() == 1) return;
    // Within a definition, only its authored variants need further isolation.
    const size_t left = group.size() / 2;
    self(self, group.first(left));
    self(self, group.subspan(left));
  };
  for (size_t i = 0; i < sources.size(); ++i) {
    if ((i & 63u) == 0 && obsolete()) return;
    const auto &source = sources[i];
    const auto key = std::string(bake_.baseColorOpacityOnly ? "minimal:" : "full:") +
                     sourceKey(source);
    if (!seen.insert(key).second) continue;
    if (parametricPrepared.count(key)) continue;
    if (active_.count(key) || previous_.count(key) || artifacts_.count(key)) {
      prepareImpl(source, defaults, nullptr);
      continue;
    }
    std::string family;
    append(family, source.module);
    append(family, source.definition);
    const auto [entry, inserted] =
        familyIndices.try_emplace(family, families.size());
    if (inserted) families.emplace_back();
    families[entry->second].push_back(i);
  }
  // Pool neighboring definitions into a bounded SDK transaction. The runtime
  // can decode their independent images together, and one transaction keeps
  // the material-interface preparation and evaluation work localized. Built-in
  // definitions stay separate from external asset modules: a failed built-in
  // expression must not force unrelated asset families through another batch.
  std::vector<mdl::MaterialSource> pending;
  std::vector<std::pair<size_t, size_t>> pendingFamilies;
  const auto flush = [&] {
    if (pending.empty()) return;
    if (pendingFamilies.size() == 1) isolate(isolate, pending);
    else if (!tryPrepare(pending, pendingFamilies.size())) {
      // A failed mixed transaction identifies no bad family. Retry each family
      // once, then bisect only an actually failing family's variants.
      for (const auto [first, count] : pendingFamilies) {
        if (obsolete()) break;
        isolate(isolate, std::span(pending).subspan(first, count));
      }
    }
    pending.clear();
    pendingFamilies.clear();
  };
  for (const auto &family : families) {
    if (obsolete()) return;
    const bool separate = sources[family.front()].module.starts_with("::");
    if (separate) flush();
    for (size_t first = 0; first < family.size(); first += 64) {
      if (obsolete()) return;
      const size_t count = std::min<size_t>(64, family.size() - first);
      if (pending.size() + count > 64) flush();
      pendingFamilies.emplace_back(pending.size(), count);
      for (size_t i = 0; i < count; ++i)
        pending.push_back(sources[family[first + i]]);
      if (separate) flush();
    }
  }
  flush();
  if (profileLoad)
    std::fprintf(stderr,
        "OVR MDL legacy batch sources=%zu unique=%zu families=%zu "
        "sdk=%.3f conversion=%.3f total=%.3f attempts=%zu failed-attempts=%zu ms\n",
        sources.size(), seen.size(), families.size(), sdkMilliseconds,
        uploadMilliseconds,
        std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - began).count(),
        attempts, failedAttempts);
}
std::shared_ptr<const PreparedMaterial>
MaterialSystem::prepareImpl(const mdl::MaterialSource &source,
                            const GpuMaterialParams &defaults,
                            const mdl::MaterialArtifact *supplied) {
  const auto recipe = sourceKey(source);
  const auto key =
      std::string(bake_.baseColorOpacityOnly ? "minimal:" : "full:") + recipe;
  auto active = active_.find(key);
  if (active != active_.end()) return active->second;
  auto resident = previous_.find(key);
  if (resident != previous_.end()) {
    active_[key] = resident->second;
    return resident->second;
  }
  auto found = artifacts_.find(key);
  if (found != artifacts_.end()) {
    found->second.used = ++clock_;
    active_[key] = found->second.value;
    return found->second.value;
  }
  if (!supplied && bakeKnownImpossible(recipe))
    throw std::runtime_error("MDL " + source.module + "::" + source.definition +
                             ": prewarmed UV bake requires unsupported live shading state");
  std::shared_ptr<const PreparedMaterial> value;
  try {
    const auto owned = supplied ? mdl::MaterialArtifact{} : runtime_.compile(source, bake_);
    const auto &artifact = supplied ? *supplied : owned;
    for (const auto &diagnostic : artifact.diagnostics)
      std::fprintf(stderr, "[ovr-mdl] %s: %s\n", source.definition.c_str(),
                   diagnostic.c_str());
    auto prepared = std::make_shared<PreparedMaterial>();
    prepared->params = defaults;
    uploadMaterial(
        artifact, prepared->params,
        [&](const mdl::BakedValue &channel, const std::string &textureKey,
            TextureEncoding encoding) {
          auto &resident = textures_[textureKey];
          auto texture = resident.lock();
          if (!texture) {
            auto encoded = std::make_shared<PreparedTexture>();
            encoded->key = textureKey;
            const auto pixels = channel.pixels();
            encoded->width = pixels.empty() ? 1 : channel.width;
            encoded->height = pixels.empty() ? 1 : channel.height;
            const size_t rowComponents = size_t(encoded->width) * 4;
            const size_t count = rowComponents * encoded->height;
            if (!pixels.empty() && pixels.size() != count)
              throw std::logic_error("MDL bake has an invalid RGBA extent");
            auto bytes = std::make_shared<std::vector<uint8_t>>(
                count * sizeof(uint16_t));
            // The baker's first row is V=0. Pack into the same top-down
            // convention as source images, without another pixel allocation.
            // Reversing V also reverses the tangent-space normal's Y axis.
            for (size_t y = 0; y < encoded->height; ++y) {
              const float *row = pixels.empty()
                  ? channel.constant.data()
                  : pixels.data() + (encoded->height - 1 - y) * rowComponents;
              for (size_t x = 0; x < rowComponents; ++x) {
                float component = row[x];
                if (encoding == TextureEncoding::TangentNormal && x % 4 < 3) {
                  if (x % 4 == 1) component = -component;
                  component = component * .5f + .5f;
                }
                if (encoding == TextureEncoding::GgxAlpha && x % 4 == 0)
                  component = std::sqrt(std::clamp(component, 0.f, 1.f));
                const auto converted = half(component);
                std::memcpy(bytes->data() + (y * rowComponents + x) * sizeof(converted),
                            &converted, sizeof(converted));
              }
            }
            encoded->pixels = std::move(bytes);
            texture = std::move(encoded);
            resident = texture;
          }
          prepared->textures.push_back(std::move(texture));
          return int(prepared->textures.size() - 1);
        });
    value = std::move(prepared);
  } catch (const std::exception &error) {
    throw std::runtime_error("MDL " + source.module + "::" + source.definition +
                             ": " + error.what());
  }
  size_t bytes = sizeof(PreparedMaterial) + key.size() +
                 value->textures.capacity() * sizeof(value->textures[0]);
  auto additional = [&] {
    size_t size = bytes;
    std::unordered_set<std::string> seen;
    for (const auto &texture : value->textures)
      if (seen.insert(texture->key).second && !images_.count(texture->key))
        size += texture->pixels->size();
    return size;
  };
  constexpr size_t budget = 256 * 1024 * 1024;
  while (!artifacts_.empty() && bytes_ + additional() > budget) {
    auto oldest = std::min_element(artifacts_.begin(), artifacts_.end(),
                                   [](const auto &a, const auto &b) {
                                     return a.second.used < b.second.used;
                                   });
    bytes_ -= oldest->second.bytes;
    for (const auto &texture : oldest->second.value->textures) {
      auto image = images_.find(texture->key);
      if (--image->second.second == 0) {
        bytes_ -= image->second.first;
        images_.erase(image);
      }
    }
    artifacts_.erase(oldest);
  }
  if (additional() <= budget) {
    artifacts_.emplace(key, Entry{value, bytes, ++clock_});
    bytes_ += bytes;
    for (const auto &texture : value->textures) {
      auto &image = images_[texture->key];
      if (image.second++ == 0) {
        image.first = texture->pixels->size();
        bytes_ += image.first;
      }
    }
  }
  active_[key] = value;
  return value;
}
} // namespace ovr::materials
