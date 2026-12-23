// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include "program_cache.h"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <type_traits>

namespace ovr::materials {
namespace {
// Bump when program serialization or MDL program generation changes.
// 2: diffuse-only curve layers plan as specular, not coat (surface_plan.cpp).
constexpr uint64_t formatVersion = 2;
constexpr char magic[8] = {'O', 'V', 'R', 'M', 'D', 'L', 'P', '1'};
constexpr uint64_t maxEntryBytes = 1ull << 31;

struct Writer {
  std::vector<uint8_t> out;
  template <class T> void pod(const T &value) {
    static_assert(std::is_trivially_copyable_v<T>);
    const auto *p = reinterpret_cast<const uint8_t *>(&value);
    out.insert(out.end(), p, p + sizeof(T));
  }
  void bytes(std::span<const uint8_t> data) {
    pod(uint64_t(data.size()));
    out.insert(out.end(), data.begin(), data.end());
  }
  void text(const std::string &value) {
    bytes({reinterpret_cast<const uint8_t *>(value.data()), value.size()});
  }
};
struct Reader {
  std::span<const uint8_t> in;
  bool ok = true;
  template <class T> T pod() {
    T value{};
    if (!ok || in.size() < sizeof(T)) { ok = false; return value; }
    std::memcpy(&value, in.data(), sizeof(T));
    in = in.subspan(sizeof(T));
    return value;
  }
  std::span<const uint8_t> bytes() {
    const auto size = pod<uint64_t>();
    if (!ok || size > in.size()) { ok = false; return {}; }
    const auto result = in.first(size);
    in = in.subspan(size);
    return result;
  }
  std::string text() {
    const auto data = bytes();
    return {reinterpret_cast<const char *>(data.data()), data.size()};
  }
  size_t count(size_t limit) {
    const auto value = pod<uint64_t>();
    if (value > limit) ok = false;
    return ok ? size_t(value) : 0;
  }
};

void writeValue(Writer &w, const mdl::ProgramValue &value) {
  w.pod(uint32_t(value.components));
  w.pod(value.constant);
  w.pod(uint8_t(bool(value.compact)));
  if (value.compact) {
    w.pod(uint64_t(value.compact->nodes.size()));
    for (const auto &node : value.compact->nodes) {
      w.pod(uint32_t(node.op));
      w.pod(node.components);
      w.pod(node.inputs);
      w.pod(node.value);
      w.pod(node.auxiliary);
    }
    w.pod(uint64_t(value.compact->samples.size()));
    for (const auto &sample : value.compact->samples) {
      w.pod(sample.texture);
      w.pod(sample.wrapU);
      w.pod(sample.wrapV);
      w.pod(sample.cropU);
      w.pod(sample.cropV);
    }
    w.pod(value.compact->output);
  }
  w.pod(uint8_t(bool(value.expression)));
  if (value.expression) {
    w.text(value.expression->module ? value.expression->module->source : std::string{});
    w.pod(uint8_t(bool(value.expression->module)));
    w.text(value.expression->entryPoint);
    w.pod(value.expression->argumentOffset);
  }
}
void writeProgram(Writer &w, const mdl::DiffuseProgram &program) {
  w.text(program.compiledHash);
  const auto &textures = program.bindings.textures;
  w.pod(uint64_t(textures.size()));
  for (const auto &texture : textures) {
    w.pod(uint8_t(bool(texture)));
    if (!texture) continue;
    w.pod(texture->gamma);
    w.pod(uint8_t(bool(texture->image)));
    if (!texture->image) continue;
    w.pod(texture->image->width);
    w.pod(texture->image->height);
    w.pod(uint32_t(texture->image->format));
    w.bytes(texture->image->pixels);
  }
  w.bytes(program.bindings.arguments);
  writeValue(w, program.baseColor);
  writeValue(w, program.opacity);
  w.pod(uint8_t(program.parameterizationSafe));
  w.pod(uint64_t(program.parameters.size()));
  for (const auto &parameter : program.parameters) {
    w.text(parameter.name);
    w.pod(parameter.channel);
    w.pod(parameter.node);
  }
  for (const auto *list : {&program.staticParameters, &program.diagnostics}) {
    w.pod(uint64_t(list->size()));
    for (const auto &item : *list) w.text(item);
  }
}
void writeRaster(Writer &w, const mdl::RasterProgram &program) {
  writeProgram(w, program);
  for (const auto *value : {&program.normal, &program.roughness, &program.metallic,
                            &program.emission, &program.specular, &program.coat,
                            &program.coatRoughness})
    writeValue(w, *value);
}
} // namespace

ProgramDiskCache *ProgramDiskCache::instance() {
  static ProgramDiskCache *cache = []() -> ProgramDiskCache * {
    const char *enabled = std::getenv("OVR_MDL_PROGRAM_CACHE");
    if (enabled && std::strcmp(enabled, "0") == 0) return nullptr;
    auto directory = content::userDirectory("OVR_MDL_PROGRAM_CACHE_DIR", "mdl-programs");
    if (directory.empty()) return nullptr;
    uint64_t budget = 1ull << 30;
    if (const char *value = std::getenv("OVR_MDL_PROGRAM_CACHE_BYTES"))
      budget = std::strtoull(value, nullptr, 10);
    try {
      return new ProgramDiskCache(std::move(directory), budget); // Leaked deliberately.
    } catch (...) {
      return nullptr;
    }
  }();
  return cache;
}

ProgramDiskCache::ProgramDiskCache(std::filesystem::path directory, uint64_t budget)
    : directory_(std::move(directory)), budget_(budget) {
  content::prune(directory_, budget_);
}

std::optional<uint64_t> ProgramDiskCache::directoryStamp(const std::filesystem::path &directory) {
  const auto name = directory.string();
  if (const auto found = directories_.find(name); found != directories_.end())
    return found->second;
  // Every file below a module directory may be a module-relative resource
  // or import. Bounded: very large trees are not fingerprinted (no caching).
  constexpr size_t maximumEntries = 20000;
  content::Hasher h;
  h.bytes(name.data(), name.size());
  std::error_code error;
  std::vector<std::pair<std::string, std::pair<uint64_t, uint64_t>>> files;
  std::optional<uint64_t> value;
  size_t visited = 0;
  bool overflow = false;
  for (std::filesystem::recursive_directory_iterator it(directory, error), end;
       !error && it != end; it.increment(error)) {
    if (++visited > maximumEntries) { overflow = true; break; }
    if (!it->is_regular_file(error) || error) continue;
    const auto size = it->file_size(error);
    const auto time = it->last_write_time(error).time_since_epoch().count();
    files.push_back({it->path().string(), {uint64_t(size), uint64_t(time)}});
  }
  if (!overflow) {
    std::sort(files.begin(), files.end());
    for (const auto &[path, stamp] : files) {
      h.bytes(path.data(), path.size());
      h.word(stamp.first);
      h.word(stamp.second);
    }
    value = h.finish()[0];
  }
  directories_.emplace(name, value);
  return value;
}

std::optional<uint64_t> ProgramDiskCache::environment() {
  if (environment_) return *environment_;
  content::Hasher h;
  h.word(formatVersion);
  h.word(content::buildIdentity());
  const auto options = materialRuntimeOptions();
  std::vector<std::filesystem::path> libraries{options.library};
  libraries.insert(libraries.end(), options.plugins.begin(), options.plugins.end());
  for (const auto &library : libraries) {
    std::error_code error;
    const auto text = library.string();
    h.bytes(text.data(), text.size());
    h.word(uint64_t(std::filesystem::file_size(library, error)));
    h.word(uint64_t(std::filesystem::last_write_time(library, error).time_since_epoch().count()));
  }
  bool complete = true;
  for (const auto &path : options.modulePaths) {
    const auto stamp = directoryStamp(path);
    if (!stamp) complete = false;
    else h.word(*stamp);
  }
  environment_ = complete ? std::optional<uint64_t>(h.finish()[0]) : std::nullopt;
  return *environment_;
}

uint64_t ProgramDiskCache::fileContent(const std::string &path) {
  std::error_code error;
  const auto size = std::filesystem::file_size(path, error);
  const auto time = std::filesystem::last_write_time(path, error).time_since_epoch().count();
  const std::string memo = path + ":" + std::to_string(size) + ":" + std::to_string(time);
  if (const auto found = files_.find(memo); found != files_.end()) return found->second;
  content::Hasher h;
  std::vector<uint8_t> bytes;
  if (!error && content::readFile(path, bytes, uint64_t(1) << 33)) h.bytes(bytes.data(), bytes.size());
  else h.word(0xbad);
  const uint64_t value = h.finish()[0];
  files_.emplace(memo, value);
  return value;
}

std::optional<content::Key> ProgramDiskCache::key(const mdl::MaterialSource &source,
                                                  const std::string &programKey, bool raster,
                                                  float metersPerSceneUnit) {
  std::lock_guard lock(mutex_);
  const auto base = environment();
  if (!base) return std::nullopt;
  content::Hasher h;
  h.word(*base);
  h.word(raster);
  uint32_t units;
  std::memcpy(&units, &metersPerSceneUnit, 4);
  h.word(units);
  h.bytes(programKey.data(), programKey.size());
  // File modules (and their siblings, which they may import) are part of
  // the recipe; library modules are covered by the search-path stamps.
  std::vector<const mdl::MaterialSource *> pending{&source};
  for (size_t depth = 0; !pending.empty() && depth < 4096; ++depth) {
    const auto *current = pending.back();
    pending.pop_back();
    if (current->module.rfind("::", 0) != 0) {
      const auto stamp = directoryStamp(std::filesystem::path(current->module).parent_path());
      if (!stamp) return std::nullopt;
      h.word(*stamp);
    }
    for (const auto &[name, argument] : current->arguments) {
      if (argument.call) pending.push_back(argument.call.get());
      else if (argument.kind == mdl::ValueKind::Texture && !argument.text.empty())
        h.word(fileContent(argument.text));
    }
  }
  return h.finish();
}

template <class Program>
void ProgramDiskCache::storeProgram(const content::Key &key, const Program &program, bool raster) {
  try {
    Writer payload;
    payload.pod(uint8_t(raster));
    if constexpr (std::is_same_v<Program, mdl::RasterProgram>) writeRaster(payload, program);
    else writeProgram(payload, program);
    Writer file;
    file.out.assign(magic, magic + 8);
    file.pod(formatVersion);
    file.pod(key[0]);
    file.pod(key[1]);
    file.pod(content::checksum(payload.out));
    file.out.insert(file.out.end(), payload.out.begin(), payload.out.end());
    {
      std::lock_guard lock(mutex_);
      if (stored_ + file.out.size() > budget_) return;
      stored_ += file.out.size();
    }
    content::writeAtomic(content::entryPath(directory_, key, ".mdlp"), file.out);
  } catch (...) {
  }
}
void ProgramDiskCache::beginScene() {
  std::lock_guard lock(mutex_);
  environment_.reset();
  directories_.clear();
  files_.clear();
}
void ProgramDiskCache::store(const content::Key &key, const mdl::DiffuseProgram &program) {
  storeProgram(key, program, false);
}
void ProgramDiskCache::store(const content::Key &key, const mdl::RasterProgram &program) {
  storeProgram(key, program, true);
}

template <class Program>
std::shared_ptr<const Program> ProgramDiskCache::load(const content::Key &key, bool raster) {
  std::vector<uint8_t> file;
  if (!content::readFile(content::entryPath(directory_, key, ".mdlp"), file, maxEntryBytes) ||
      file.size() < 40 || std::memcmp(file.data(), magic, 8) != 0)
    return nullptr;
  Reader header{std::span<const uint8_t>(file).subspan(8)};
  if (header.pod<uint64_t>() != formatVersion || header.pod<uint64_t>() != key[0] ||
      header.pod<uint64_t>() != key[1])
    return nullptr;
  const auto sum = header.pod<uint64_t>();
  if (!header.ok || content::checksum(header.in) != sum) return nullptr;
  Reader r{header.in};
  if (r.pod<uint8_t>() != uint8_t(raster)) return nullptr;
  std::lock_guard lock(mutex_);
  auto program = std::make_shared<Program>();
  const auto readValue = [&](mdl::ProgramValue &value) {
    value.components = r.pod<uint32_t>();
    value.constant = r.pod<std::array<float, 4>>();
    if (value.components != 1 && value.components != 3) r.ok = false;
    if (r.pod<uint8_t>()) {
      auto compact = std::make_shared<mdl::CompactExpression>();
      compact->nodes.resize(r.count(1u << 20));
      for (auto &node : compact->nodes) {
        node.op = mdl::CompactOp(r.pod<uint32_t>());
        node.components = r.pod<uint32_t>();
        node.inputs = r.pod<std::array<uint32_t, 4>>();
        node.value = r.pod<std::array<float, 4>>();
        node.auxiliary = r.pod<uint32_t>();
        if (uint32_t(node.op) > uint32_t(mdl::CompactOp::Select)) r.ok = false;
      }
      compact->samples.resize(r.count(1u << 16));
      for (auto &sample : compact->samples) {
        sample.texture = r.pod<uint32_t>();
        sample.wrapU = r.pod<uint32_t>();
        sample.wrapV = r.pod<uint32_t>();
        sample.cropU = r.pod<std::array<float, 2>>();
        sample.cropV = r.pod<std::array<float, 2>>();
      }
      compact->output = r.pod<uint32_t>();
      if (compact->output >= compact->nodes.size()) r.ok = false;
      value.compact = std::move(compact);
    }
    if (r.pod<uint8_t>()) {
      auto expression = std::make_shared<mdl::GlslExpression>();
      auto source = r.text();
      const bool hasModule = r.pod<uint8_t>();
      if (hasModule) {
        const uint64_t id = content::checksum({reinterpret_cast<const uint8_t *>(source.data()), source.size()});
        auto &slot = modules_[id];
        auto shared = slot.lock();
        if (!shared || shared->source != source) {
          shared = std::make_shared<const mdl::GlslModule>(mdl::GlslModule{std::move(source)});
          slot = shared;
        }
        expression->module = std::move(shared);
      }
      expression->entryPoint = r.text();
      expression->argumentOffset = r.pod<uint32_t>();
      value.expression = std::move(expression);
    }
    if (value.compact && value.expression) r.ok = false;
  };
  program->compiledHash = r.text();
  auto &textures = program->bindings.textures;
  textures.resize(r.count(1u << 16));
  for (auto &texture : textures) {
    if (!r.pod<uint8_t>()) continue;
    auto owned = std::make_shared<mdl::ProgramTexture>();
    owned->gamma = r.pod<float>();
    if (r.pod<uint8_t>()) {
      const auto width = r.pod<uint32_t>(), height = r.pod<uint32_t>();
      const auto format = r.pod<uint32_t>();
      const auto pixels = r.bytes();
      const size_t texel = format == uint32_t(mdl::ProgramTextureFormat::Rgba8Unorm) ? 4
                           : format == uint32_t(mdl::ProgramTextureFormat::Rgba32Float) ? 16 : 0;
      if (!r.ok || !texel || uint64_t(width) * height * texel != pixels.size()) return nullptr;
      const uint64_t id = content::checksum(pixels) ^ (uint64_t(width) << 32 | height) ^ format;
      auto &slot = images_[id];
      auto shared = slot.lock();
      if (!shared || shared->width != width || shared->height != height ||
          uint32_t(shared->format) != format || shared->pixels.size() != pixels.size() ||
          !std::equal(shared->pixels.begin(), shared->pixels.end(), pixels.begin())) {
        shared = std::make_shared<const mdl::ProgramImage>(mdl::ProgramImage{
            width, height, mdl::ProgramTextureFormat(format), {pixels.begin(), pixels.end()}});
        slot = shared;
      }
      owned->image = std::move(shared);
    }
    texture = std::move(owned);
  }
  const auto arguments = r.bytes();
  program->bindings.arguments.assign(arguments.begin(), arguments.end());
  readValue(program->baseColor);
  readValue(program->opacity);
  program->parameterizationSafe = r.pod<uint8_t>() != 0;
  program->parameters.resize(r.count(1u << 16));
  for (auto &parameter : program->parameters) {
    parameter.name = r.text();
    parameter.channel = r.pod<uint32_t>();
    parameter.node = r.pod<uint32_t>();
  }
  for (auto *list : {&program->staticParameters, &program->diagnostics}) {
    list->resize(r.count(1u << 16));
    for (auto &item : *list) item = r.text();
  }
  if constexpr (std::is_same_v<Program, mdl::RasterProgram>)
    for (auto *value : {&program->normal, &program->roughness, &program->metallic,
                        &program->emission, &program->specular, &program->coat,
                        &program->coatRoughness})
      readValue(*value);
  if (!r.ok || !r.in.empty()) return nullptr;
  // Each prepared artifact has a unique generation; the high bit keeps cached
  // generations apart from the SDK path's counter.
  static std::atomic<uint64_t> generation{0};
  program->generation = (uint64_t(1) << 63) | ++generation;
  return program;
}
std::shared_ptr<const mdl::DiffuseProgram> ProgramDiskCache::loadDiffuse(const content::Key &key) {
  return load<mdl::DiffuseProgram>(key, false);
}
std::shared_ptr<const mdl::RasterProgram> ProgramDiskCache::loadRaster(const content::Key &key) {
  return load<mdl::RasterProgram>(key, true);
}
} // namespace ovr::materials
