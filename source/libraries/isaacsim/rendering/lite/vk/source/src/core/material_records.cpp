// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstring>
#include <ovr/detail/material_record_layout.h>
#include <ovr/detail/material_records.h>
#include <stdexcept>
#include <unordered_map>

namespace ovr::detail {
namespace {
void require(bool condition) {
  if (!condition)
    throw std::invalid_argument("Invalid common material record");
}
class Records {
public:
  std::span<const std::byte> arguments;
  size_t resources{};
  std::span<const std::byte> resourceData;
  CommonMaterialDependencies::Record* dependency{};
  void range(size_t at, size_t count) const {
    require(at <= arguments.size() / 4 && count <= arguments.size() / 4 - at);
  }
  uint32_t word(size_t at) const {
    range(at, 1);
    uint32_t value;
    std::memcpy(&value, arguments.data() + at * 4, 4);
    return value;
  }
  void retain(size_t at, size_t count) const {
    if (!dependency) return;
    range(at, count);
    // Length-prefix every payload so different graph shapes cannot concatenate
    // to the same key. Include padding conservatively; never copy arena holes.
    dependency->words.push_back(uint32_t(count));
    for (size_t i = 0; i < count; ++i)
      dependency->words.push_back(word(at + i));
  }
  float number(size_t at) const {
    const auto value = std::bit_cast<float>(word(at));
    require(std::isfinite(value));
    return value;
  }
  void numbers(size_t at, size_t count) const {
    range(at, count);
    for (size_t i = 0; i < count; ++i)
      number(at + i);
  }
  size_t offset(size_t base, uint32_t bytes, size_t count) const {
    require(bytes >= OVR_MATERIAL_HEADER_WORDS * 4 && bytes % 16 == 0);
    const size_t at = base + size_t(bytes) / 4;
    range(at, count);
    return at;
  }
  void lookup(size_t at, uint32_t resourceBase) const {
    range(at, OVR_COMMON_LOOKUP_WORDS);
    const auto texture = word(at);
    const auto flags = word(at + 3);
    require((flags & ~(OVR_COMMON_LOOKUP_AFFINE | OVR_COMMON_LOOKUP_NATIVE |
                       OVR_COMMON_LOOKUP_TILED | OVR_COMMON_LOOKUP_TILE_FLIP_V)) == 0);
    require(!(flags & OVR_COMMON_LOOKUP_TILE_FLIP_V) || (flags & OVR_COMMON_LOOKUP_TILED));
    require(word(at + 1) < 4 && word(at + 2) < 4);
    if (flags & (OVR_COMMON_LOOKUP_NATIVE | OVR_COMMON_LOOKUP_TILED))
      require(number(at+4)==0 && number(at+5)==1 &&
              number(at+6)==0 && number(at+7)==1);
    if (flags & OVR_COMMON_LOOKUP_NATIVE) {
      require(resourceBase < resources);
      uint32_t zero;
      std::memcpy(&zero,resourceData.data()+size_t(resourceBase)*16,4);
      require(zero==OVR_MATERIAL_INVALID_IMAGE);
    }
    const auto resource = [&](uint32_t textureIndex) {
      require(textureIndex > 0 && uint64_t(resourceBase) + textureIndex < resources);
      std::array<uint32_t, OVR_MATERIAL_RESOURCE_WORDS> data;
      std::memcpy(data.data(),resourceData.data()+
          (size_t(resourceBase)+textureIndex)*sizeof(data),sizeof(data));
      if (flags & OVR_COMMON_LOOKUP_NATIVE)
        require(std::bit_cast<float>(data[3])==1.f);
      if (dependency) {
        dependency->images.push_back(data[0]);
        dependency->words.push_back(3);
        dependency->words.insert(dependency->words.end(),data.begin()+1,data.end());
      }
    };
    if (flags & OVR_COMMON_LOOKUP_AFFINE)
      numbers(at + OVR_COMMON_LOOKUP_AFFINE_ROWS,
              OVR_COMMON_LOOKUP_AFFINE_WORDS);
    numbers(at + 4, 4);
    for (const auto axis : {OVR_COMMON_LOOKUP_U, OVR_COMMON_LOOKUP_V}) {
      const auto header = word(at + axis), count = (header >> 2u) & 7u;
      require((header & 3u) < 3 && count <= OVR_COMMON_UV_STEPS);
      require((header >> (5u + 3u * count)) == 0);
      numbers(at + axis + 1, OVR_COMMON_UV_AXIS_WORDS - 1);
      for (uint32_t i = 0; i < count; ++i) {
        const auto op = (header >> (5 + 3 * i)) & 7u;
        require(op <= OVR_COMMON_UV_DIVIDE);
        if (op == OVR_COMMON_UV_DIVIDE)
          require(number(at + axis + 2 + i) != 0);
      }
    }
    const size_t fixed = OVR_COMMON_LOOKUP_WORDS +
        ((flags & OVR_COMMON_LOOKUP_AFFINE) ? OVR_COMMON_LOOKUP_AFFINE_WORDS : 0);
    retain(at, fixed);
    if (flags & OVR_COMMON_LOOKUP_TILED) {
      const size_t table = at + fixed;
      const uint32_t count = word(table);
      range(table + 1, size_t(count)*2);
      retain(table, 1 + size_t(count)*2);
      for (uint32_t i=0;i<count;++i) {
        const size_t item = table+1+size_t(i)*2;
        require(!i || word(item-2)<word(item));
        resource(word(item+1));
      }
    } else resource(texture);
  }

  void color(size_t at, uint32_t resourcesBase) const {
    range(at, 8);
    const auto mode = word(at), flags = word(at + 1), texture = word(at + 2),
               mask = word(at + 3), colors = word(at + 4),
               layers = word(at + 5), textureLayer = word(at + 6);
    require(mode <= OVR_COMMON_COLOR_SCALE_BIAS && layers <= 4 && colors >= 8 &&
            (flags >> 1) >= 8);
    if (mode == OVR_COMMON_COLOR_PALETTE)
      require(layers > 0 && mask != 0);
    if (mode == OVR_COMMON_COLOR_MASK)
      require(texture != 0 && mask != 0);
    if (mode == OVR_COMMON_COLOR_SCALE_BIAS)
      require(texture != 0);
    require(textureLayer == UINT32_MAX ||
            (mode == OVR_COMMON_COLOR_PALETTE && textureLayer < layers &&
             texture != 0));
    numbers(at + colors,
            4 * (mode == OVR_COMMON_COLOR_PALETTE ? layers + 1 :
                 mode == OVR_COMMON_COLOR_SCALE_BIAS ? 2 : 1));
    numbers(at + (flags >> 1), 4);
    retain(at, 8);
    retain(at + colors, 4 * (mode == OVR_COMMON_COLOR_PALETTE ? layers + 1 :
                            mode == OVR_COMMON_COLOR_SCALE_BIAS ? 2 : 1));
    retain(at + (flags >> 1), 4);
    for (const auto field : {texture, mask})
      if (field) {
        require(field >= 8);
        lookup(at + field, resourcesBase);
      }
  }
  void scalar(size_t at, uint32_t resourcesBase) const {
    range(at, 8);
    const auto mode = word(at);
    require(mode <= OVR_COMMON_SCALAR_CONSTANT && word(at + 1) <= 15 &&
            word(at + 2) < 4);
    if (mode == OVR_COMMON_SCALAR_PREDICATE)
      require(word(at + 3) >= OVR_COMMON_LESS &&
              word(at + 3) <= OVR_COMMON_NOT_EQUAL);
    numbers(at + 4, 4);
    retain(at, 8);
    if (mode != OVR_COMMON_SCALAR_CONSTANT)
      lookup(at + 8, resourcesBase);
  }
  void normal(size_t at, uint32_t resourcesBase) const {
    range(at, 8);
    const auto mode=word(at);
    require(mode <= OVR_COMMON_NORMAL_MOMENTS);
    if (mode == OVR_COMMON_NORMAL_RGB)
      numbers(at + 1, 3);
    numbers(at + 4, 4);
    retain(at, 8);
    if (mode != OVR_COMMON_NORMAL_CONSTANT)
      lookup(at + 8, resourcesBase);
    if (mode == OVR_COMMON_NORMAL_MOMENTS) {
      require((word(at + 8 + 3) & OVR_COMMON_LOOKUP_NATIVE) != 0);
      for(size_t c=0;c<3;++c) require(std::abs(number(at+4+c))<=1.f);
    }
  }
  void material(uint32_t base, uint32_t kind) const {
    require(base % 4 == 0);
    range(base, OVR_MATERIAL_HEADER_WORDS);
    numbers(base, 4);
    const auto resourcesBase = word(size_t(base) + OVR_MATERIAL_RESOURCE_BASE);
    require(resourcesBase < resources);
    retain(base, OVR_MATERIAL_RESOURCE_BASE);
    if (const auto relative = word(size_t(base) + OVR_MATERIAL_COLOR_OFFSET))
      color(offset(base, relative, 8), resourcesBase);
    if (const auto relative = word(size_t(base) + OVR_MATERIAL_OPACITY_OFFSET))
      scalar(offset(base, relative, 8), resourcesBase);
    if (kind != OVR_MATERIAL_INSTANCE_RASTER)
      return;
    retain(size_t(base) + OVR_MATERIAL_SURFACE_OFFSET, 1);
    const auto table =
        offset(base, word(size_t(base) + OVR_MATERIAL_SURFACE_OFFSET),
               7 * OVR_MATERIAL_PROPERTY_WORDS);
    for (uint32_t channel = 0; channel < 7; ++channel) {
      const auto entry = table + channel * OVR_MATERIAL_PROPERTY_WORDS;
      numbers(entry, 4);
      retain(entry, OVR_MATERIAL_PROPERTY_WORDS);
      if (const auto relative = word(entry + OVR_MATERIAL_PROPERTY_OFFSET)) {
        const auto at = offset(base, relative, 8);
        if (channel == OVR_MATERIAL_NORMAL)
          normal(at, resourcesBase);
        else if (channel == OVR_MATERIAL_EMISSION)
          color(at, resourcesBase);
        else
          scalar(at, resourcesBase);
      }
    }
  }
};
} // namespace
void validateCommonMaterialRecords(std::span<const std::byte> arguments,
                                   std::span<const std::byte> resources,
                                   std::span<const uint32_t> instanceArguments,
                                   std::span<const uint32_t> instanceKinds,
                                   CommonMaterialDependencies* dependencies) {
  require(arguments.size() % 4 == 0 && resources.size() % 16 == 0 &&
          instanceArguments.size() == instanceKinds.size());
  Records records{arguments, resources.size() / 16, resources};
  CommonMaterialDependencies next;
  if (dependencies) next.instances.reserve(instanceArguments.size());
  std::unordered_map<uint64_t, uint32_t> visited;
  visited.reserve(std::min(instanceArguments.size(), arguments.size() / 32));
  for (size_t i = 0; i < instanceArguments.size(); ++i) {
    const auto kind = instanceKinds[i];
    require(kind <= OVR_MATERIAL_INSTANCE_RASTER);
    if (kind == OVR_MATERIAL_INSTANCE_FALLBACK && !dependencies)
      continue;
    const auto base = kind ? instanceArguments[i] : 0;
    const auto [entry, inserted] = visited.try_emplace(uint64_t(base) << 2u | kind,
                                                      uint32_t(next.records.size()));
    if (inserted) {
      if (dependencies) {
        next.records.push_back({kind, {}, {}});
        records.dependency = &next.records.back();
      }
      if (kind) records.material(base, kind);
    }
    if (dependencies) next.instances.push_back(entry->second);
  }
  if (dependencies) *dependencies = std::move(next);
}
} // namespace ovr::detail
