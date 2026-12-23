// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include <bit>
#include <cmath>
#include <cstring>
#include <functional>
#include <limits>
#include <map>
#include <ovr/mdl/diffuse_batch.h>
#include <ovr/mdl/raster_shader.h>
#include <ovr/detail/material_record_layout.h>
#include <stdexcept>
#include <unordered_map>
#include "detail/shader_assembly.h"

namespace ovr::mdl {
namespace {
struct RecordKeyHash {
  size_t operator()(const std::pair<const DiffuseProgram *, bool> &key) const noexcept {
    return std::hash<const DiffuseProgram *>{}(key.first) ^
           (size_t(key.second) << 1);
  }
};
class BatchStorage {
  static constexpr uint32_t invalid = std::numeric_limits<uint32_t>::max();
  DiffuseBatch &result;
  std::unordered_map<const ProgramImage *, uint32_t> images;
  std::map<std::vector<uint64_t>, uint32_t> tables;
public:
  explicit BatchStorage(DiffuseBatch &batch) : result(batch) {}
  uint32_t append(const ProgramBindings &bindings) {
    constexpr size_t maxBytes = std::numeric_limits<int32_t>::max();
    if (bindings.arguments.size() < 32 || bindings.arguments.size() % 4)
      throw std::invalid_argument("Incomplete material argument record");
    std::vector<uint64_t> table{uint64_t(std::bit_cast<uint32_t>(1.f)) << 32 |
                                invalid};
    if (!bindings.textures.empty() && bindings.textures[0])
      throw std::invalid_argument("MDL texture zero must be invalid");
    for (size_t i = 1; i < bindings.textures.size(); ++i) {
      const auto &texture = bindings.textures[i];
      if (!texture || !texture->image || !std::isfinite(texture->gamma) ||
          texture->gamma <= 0)
        throw std::invalid_argument("Missing diffuse image");
      const auto &image = texture->image;
      auto found = images.find(image.get());
      if (found == images.end()) {
        const uint32_t bytes =
            image->format == ProgramTextureFormat::Rgba8Unorm    ? 4
            : image->format == ProgramTextureFormat::Rgba32Float ? 16
                                                                 : 0;
        if (!bytes || !image->width || !image->height ||
            uint64_t(image->width) * image->height >
                std::numeric_limits<size_t>::max() / bytes ||
            size_t(image->width) * image->height * bytes !=
                image->pixels.size())
          throw std::invalid_argument(
              "Invalid diffuse image extent/format/gamma");
        if (result.images.size() >= invalid)
          throw std::length_error("Too many diffuse images");
        found =
            images.emplace(image.get(), uint32_t(result.images.size())).first;
        result.images.push_back(image);
      }
      table.push_back(uint64_t(std::bit_cast<uint32_t>(texture->gamma)) << 32 |
                      found->second);
    }
    auto range = tables.find(table);
    if (range == tables.end()) {
      if (table.size() > invalid - result.resources.size())
        throw std::length_error("Too many diffuse resources");
      range = tables.emplace(table, uint32_t(result.resources.size())).first;
      for (auto binding : table) {
        const auto index = uint32_t(binding);
        DiffuseResource resource{invalid, 0, 0, std::bit_cast<uint32_t>(1.f)};
        if (index != invalid) {
          const auto &image = *result.images[index];
          resource = {index, image.width, image.height,
                      uint32_t(binding >> 32)};
        }
        result.resources.push_back(resource);
      }
    }
    const size_t offset = (result.arguments.size() + 15) & ~size_t(15);
    if (offset > maxBytes ||
        bindings.arguments.size() > maxBytes - offset)
      throw std::length_error(
          "Diffuse argument arena exceeds shader offset range");
    result.arguments.resize(offset, 0);
    result.arguments.insert(result.arguments.end(),
                            bindings.arguments.begin(), bindings.arguments.end());
    // Relocate the output copy; the caller may retain/reuse the input packet.
    std::memcpy(result.arguments.data() + offset + 24, &range->second, 4);
    return uint32_t(offset / 4);
  }
};
template<bool ShareRecords, class GetProgram>
DiffuseBatch prepareBatch(size_t count, const GetProgram &getProgram) {
  if (count >= UINT32_MAX)
    throw std::length_error("Too many diffuse materials");
  DiffuseBatch result;
  BatchStorage storage(result);
  std::unordered_map<std::string, uint32_t> classes;
  std::unordered_map<std::pair<const DiffuseProgram *, bool>, DiffuseRecord,
                     RecordKeyHash> records;
  result.records.reserve(count);
  for (size_t index = 0; index < count; ++index) {
    const auto [program, raster] = getProgram(index);
    if (!program) throw std::invalid_argument("Null diffuse program");
    const auto key=std::make_pair(program,raster!=nullptr);
    if constexpr (ShareRecords) if (const auto found = records.find(key); found != records.end()) {
      result.records.push_back(found->second);
      continue;
    }
    auto shader = raster ? detail::assembleRasterMaterial(*raster, {}, false)
                         : detail::assembleDiffuseMaterial(*program, {}, false);
    const auto argumentWord = storage.append(shader.bindings);
    auto source = classes.find(shader.layout);
    if (source == classes.end()) {
      // Binding records are instance data; source belongs to their topology.
      // Emit it only on a class miss, after validating this material's record
      // and image owners just as on the ordinary assembly path.
      auto emitted = raster ? assembleRasterShader(*raster)
                            : assembleDiffuseShader(*program);
      source =
          classes.emplace(std::move(shader.layout), uint32_t(result.shaderClasses.size()))
              .first;
      result.shaderClasses.push_back(std::move(emitted.source));
    }
    result.records.push_back({source->second, argumentWord});
    if constexpr (ShareRecords) records.emplace(key, result.records.back());
  }
  return result;
}
} // namespace
DiffuseBatch prepareDiffuseBatch(std::span<const DiffuseProgram> programs) {
  return prepareBatch<false>(programs.size(), [&](size_t index) {
    return std::pair<const DiffuseProgram *, const RasterProgram *>{
        &programs[index], nullptr};
  });
}
DiffuseBatch prepareSharedDiffuseBatch(
    std::span<const std::shared_ptr<const DiffuseProgram>> programs) {
  return prepareBatch<true>(programs.size(), [&](size_t index) {
    return std::pair<const DiffuseProgram *, const RasterProgram *>{
        programs[index].get(), nullptr};
  });
}
DiffuseBatch prepareSharedMaterialBatch(std::span<const MaterialProgramSlot> programs) {
  return prepareBatch<true>(programs.size(), [&](size_t index) {
    const auto &slot=programs[index];
    if (bool(slot.diffuse)==bool(slot.raster))
      throw std::invalid_argument("Material slot requires exactly one program kind");
    return std::pair<const DiffuseProgram *, const RasterProgram *>{
        slot.raster ? static_cast<const DiffuseProgram *>(slot.raster.get())
                    : slot.diffuse.get(),
        slot.raster.get()};
  });
}
DiffuseBatch prepareCommonMaterialBatch(std::span<const CommonMaterialSlot> slots) {
  if (slots.size() >= UINT32_MAX)
    throw std::length_error("Too many common materials");
  DiffuseBatch result;
  BatchStorage storage(result);
  std::unordered_map<const ProgramBindings *, DiffuseRecord> records;
  result.records.reserve(slots.size());
  for (const auto &slot : slots) {
    if (!slot.bindings) {
      if (slot.kind != OVR_MATERIAL_INSTANCE_FALLBACK)
        throw std::invalid_argument("Missing common material packet");
      result.records.push_back({OVR_MATERIAL_INSTANCE_FALLBACK, 0});
      continue;
    }
    if (slot.kind != OVR_MATERIAL_INSTANCE_DIFFUSE &&
        slot.kind != OVR_MATERIAL_INSTANCE_RASTER)
      throw std::invalid_argument("Invalid common material kind");
    if (const auto found = records.find(slot.bindings.get()); found != records.end()) {
      if (found->second.shaderClass != slot.kind)
        throw std::invalid_argument("Common packet has conflicting material kinds");
      result.records.push_back(found->second);
    } else {
      const DiffuseRecord record{slot.kind, storage.append(*slot.bindings)};
      records.emplace(slot.bindings.get(), record);
      result.records.push_back(record);
    }
  }
  return result;
}
} // namespace ovr::mdl
