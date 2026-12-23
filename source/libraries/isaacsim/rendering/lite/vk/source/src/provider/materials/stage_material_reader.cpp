// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "stage_material_reader.h"
#include "material_system.h"

#include <algorithm>
#include <cctype>
#include <cstring>
#include <stdexcept>
namespace ovr::materials {
// The decoding gamma of an authored texture argument, from the parameter's role: 1 (linear) for
// data textures (normal, ORM, roughness, metallic, occlusion, opacity, mask, height maps), else 0
// (the module's or the SDK's default, which decodes 8-bit images as sRGB). USD authors these
// inputs' colorSpace as attribute metadata, which the stage population does not carry; the non-MDL
// reader likewise decides by role. Decoding an OmniPBR normal map as sRGB tilts every normal by ~40
// degrees in its tangent frame, which rotates with the UVs: a warehouse floor reflected differently
// on each tile.
float mdl_texture_role_gamma(const std::string &attr) {
  std::string name = attr.rfind("inputs:", 0) == 0 ? attr.substr(7) : attr;
  std::transform(name.begin(), name.end(), name.begin(),
                 [](unsigned char c) { return char(std::tolower(c)); });
  for (const char *role : {"normal", "orm_", "rough", "metal", "_ao_", "ao_texture", "occlusion",
                           "opacity", "mask", "height", "bump", "displacement"})
    if (name.find(role) != std::string::npos) return 1.f;
  return 0.f;
}
const CapturedMaterialValue* CapturedMaterialStage::find(
    const std::string& path, const std::string& attr) const {
  const auto prim = prims.find(path);
  if (prim == prims.end()) return nullptr;
  const auto value = prim->second.find(attr);
  return value == prim->second.end() ? nullptr : &value->second;
}

StageMaterialAccess CapturedMaterialStage::access() const {
  StageMaterialAccess result;
  result.asset = [this](const std::string& path, const std::string& attr) {
    const auto* value = find(path, attr);
    return value ? value->assetValue : std::string{};
  };
  result.string = [this](const std::string& path, const std::string& attr) {
    const auto* value = find(path, attr);
    return value ? value->stringValue : std::string{};
  };
  result.connection = [this](const std::string& path, const std::string& attr) {
    const auto* direct = find(path, attr);
    if (direct && direct->semantic == OVSTAGE_SEMANTIC_CONNECTION_PATH_ID &&
        direct->bytes.size() == 2 * sizeof(uint64_t) &&
        !direct->stringValue.empty() && direct->stringValue[0] == '/')
      return direct->stringValue;
    const auto* legacy = find(path, attr + ".connect");
    return legacy ? legacy->stringValue : std::string{};
  };
  result.assetValue = [this](const std::string& path, const std::string& attr,
                             const std::vector<uint8_t>&,
                             ovstage_attribute_semantic_t) {
    const auto* value = find(path, attr);
    return value ? value->assetValue : std::string{};
  };
  result.stringValue = [this](const std::string& path, const std::string& attr,
                              const std::vector<uint8_t>&,
                              ovstage_attribute_semantic_t) {
    const auto* value = find(path, attr);
    return value ? value->stringValue : std::string{};
  };
  result.raw = [this](const std::string& path, const std::string& attr,
                      std::vector<uint8_t>& bytes,
                      ovstage_attribute_semantic_t& semantic, DLDataType& type) {
    const auto* value = find(path, attr);
    if (!value) return false;
    bytes = value->bytes;
    semantic = value->semantic;
    type = value->type;
    return true;
  };
  return result;
}
namespace {
std::optional<ovr::mdl::Argument>
read_mdl_argument(MaterialSystem &system, const StageMaterialAccess &access,
                  const std::string &shader,
                  const ovr::mdl::Parameter &parameter, unsigned depth = 0) {
  if (depth > 64)
    throw std::runtime_error(
        "MDL connection graph exceeds depth limit (possible cycle)");
  using namespace ovr::mdl;
  const std::string attr = "inputs:" + parameter.name;
  auto connection = access.connection(shader, attr);
  if (!connection.empty()) {
    auto dot = connection.rfind('.');
    if (dot == std::string::npos)
      throw std::runtime_error("Malformed MDL connection: " + connection);
    const auto node = connection.substr(0, dot);
    const auto property = connection.substr(dot + 1);
    // Material/NodeGraph input forwarding supplies the same expected type.
    if (property.rfind("inputs:", 0) == 0) {
      auto forwarded = parameter;
      forwarded.name = property.substr(7);
      return read_mdl_argument(system, access, node, forwarded, depth + 1);
    }
    const auto module = access.asset(node, "info:mdl:sourceAsset");
    const auto definition =
        access.string(node, "info:mdl:sourceAsset:subIdentifier");
    if (module.empty() || definition.empty() ||
        (property != "outputs:out" && property != "outputs:result"))
      throw std::runtime_error("Unsupported MDL connection terminal: " +
                               connection);
    Argument result;
    result.kind = parameter.kind;
    result.call = std::make_shared<MaterialSource>(
        system.resolve({module, definition, {}}, [&](const Parameter &p) {
          return read_mdl_argument(system, access, node, p, depth + 1);
        }));
    return result;
  }
  std::vector<uint8_t> bytes;
  ovstage_attribute_semantic_t semantic = OVSTAGE_SEMANTIC_NONE;
  DLDataType type{};
  if (!access.raw(shader, attr, bytes, semantic, type))
    return {};
  Argument result;
  result.kind = parameter.kind;
  if (parameter.kind == ValueKind::Texture) {
    result.text = access.assetValue(shader, attr, bytes, semantic);
    result.gamma = mdl_texture_role_gamma(attr);
  } else if (parameter.kind == ValueKind::String ||
             parameter.kind == ValueKind::Enum) {
    if (parameter.kind == ValueKind::Enum &&
        semantic == OVSTAGE_SEMANTIC_NONE && type.code == kDLInt &&
        bytes.size() == sizeof(int32_t)) {
      int32_t value;
      std::memcpy(&value, bytes.data(), sizeof(value));
      result.numbers.push_back(value);
    } else
      result.text = access.stringValue(shader, attr, bytes, semantic);
  } else if (parameter.kind == ValueKind::Unsupported) {
    throw std::runtime_error("Unsupported authored MDL argument: " + shader +
                             "." + attr);
  } else {
    const bool integer = parameter.kind == ValueKind::Integer;
    const bool boolean = parameter.kind == ValueKind::Boolean;
    if ((integer && type.code != kDLInt) ||
        (boolean && type.code != kDLBool && type.code != kDLUInt) ||
        (!integer && !boolean && type.code != kDLFloat))
      throw std::runtime_error("MDL argument storage type mismatch: " + shader +
                               "." + attr);
    const auto count = parameter.components;
    const auto size = bytes.size() / count;
    if (bytes.size() != count * size ||
        (size != 4 && size != 8 &&
         !(size == 1 && parameter.kind == ValueKind::Boolean)))
      throw std::runtime_error("Invalid MDL argument data: " + shader + "." +
                               attr);
    for (unsigned i = 0; i < count; ++i) {
      double value = 0;
      if (parameter.kind == ValueKind::Boolean)
        value = bytes[i * size] != 0;
      else if (parameter.kind == ValueKind::Integer) {
        if (size != 4)
          throw std::runtime_error("Invalid MDL integer width");
        int32_t integer;
        std::memcpy(&integer, bytes.data() + i * size, size);
        value = integer;
      } else if (size == 4) {
        float f;
        std::memcpy(&f, bytes.data() + i * size, size);
        value = f;
      } else
        std::memcpy(&value, bytes.data() + i * size, size);
      result.numbers.push_back(value);
    }
  }
  return result;
}

} // namespace
mdl::MaterialSource readMaterialSource(MaterialSystem &system,
                                       const StageMaterialAccess &access,
                                       const std::string &shader) {
  const auto source = access.asset(shader, "info:mdl:sourceAsset");
  const auto definition =
      access.string(shader, "info:mdl:sourceAsset:subIdentifier");
  if (definition.empty())
    throw std::runtime_error("Missing MDL subIdentifier: " + shader);
  return system.resolve(
      {source, definition, {}}, [&](const mdl::Parameter &parameter) {
        return read_mdl_argument(system, access, shader, parameter);
      });
}
} // namespace ovr::materials
