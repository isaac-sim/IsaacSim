// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include <ovr/mdl/raster_shader.h>
#include <limits>
#include <stdexcept>
#include <string>

namespace ovr::mdl {
std::string assembleRasterDispatchShader(
    std::span<const RasterProgram *const> classes) {
  if (classes.empty() || classes.size() > std::numeric_limits<uint32_t>::max())
    throw std::invalid_argument("Invalid raster material class count");
  std::string source = "#version 450\n";
  for (size_t index = 0; index < classes.size(); ++index) {
    if (!classes[index]) continue;
    const auto prefix = "ovrClass" + std::to_string(index) + "_";
    const auto shader = assemblePrefixedRasterShader(*classes[index], prefix);
    constexpr std::string_view version = "#version 450\n";
    if (!shader.source.starts_with(version))
      throw std::runtime_error("Compact raster class has no canonical version directive");
    source += shader.source.substr(version.size());
  }
  auto dispatch = [&](std::string_view type, std::string_view output,
                      std::string_view classFunction,
                      std::string_view fallback) {
    source += std::string(type) + " ovrRasterDispatch" + std::string(output) +
              "(vec2 uv,uint base,uint classId) {\n switch(classId) {\n";
    for (size_t index = 0; index < classes.size(); ++index)
      if (classes[index])
        source += " case " + std::to_string(index) + "u: return ovrClass" +
                  std::to_string(index) + "_" + std::string(classFunction) +
                  "(uv,base);\n";
    source += " default: return " + std::string(fallback) + ";\n }\n}\n";
  };
  source += "bool ovrRasterHasProgram(uint classId) {\n switch(classId) {\n";
  for (size_t index = 0; index < classes.size(); ++index)
    if (classes[index])
      source += " case " + std::to_string(index) + "u: return true;\n";
  source += " default: return false;\n }\n}\n";
  dispatch("vec3", "Color", "ovrDiffuseColor", "vec3(1)");
  dispatch("float", "Opacity", "ovrDiffuseOpacity", "1.0");
  dispatch("vec3", "Normal", "ovrRasterNormal", "vec3(0,0,1)");
  dispatch("float", "Roughness", "ovrRasterRoughness", "0.5");
  dispatch("float", "Metallic", "ovrRasterMetallic", "0.0");
  dispatch("vec3", "Emission", "ovrRasterEmission", "vec3(0)");
  dispatch("float", "Specular", "ovrRasterSpecular", "0.0");
  dispatch("float", "Coat", "ovrRasterCoat", "0.0");
  dispatch("float", "CoatRoughness", "ovrRasterCoatRoughness", "0.1");
  // Forward Lit consumes these channels together. Dispatch once per visible
  // fragment instead of branching on the material class for each property.
  // Coverage and depth passes retain their smaller single-channel functions.
  source += "struct OvrRasterSurface { vec3 normal; float roughness; float metallic;"
            " vec3 emission; float specular; float coat; float coatRoughness; };\n"
            "OvrRasterSurface ovrRasterDispatchSurface(vec2 uv,uint base,uint classId) {\n"
            " OvrRasterSurface value;\n switch(classId) {\n";
  for (size_t index = 0; index < classes.size(); ++index) {
    if (!classes[index]) continue;
    const auto prefix = "ovrClass" + std::to_string(index) + "_ovrRaster";
    source += " case " + std::to_string(index) + "u:\n";
    for (std::string_view channel : {"Normal", "Roughness", "Metallic", "Emission",
                                     "Specular", "Coat", "CoatRoughness"}) {
      std::string member(channel);
      member[0] = char(member[0] - 'A' + 'a');
      source += "  value." + member + "=" + prefix + std::string(channel) +
                "(uv,base);\n";
    }
    source += "  return value;\n";
  }
  source += " default:\n"
            "  value.normal=vec3(0,0,1); value.roughness=0.5;"
            " value.metallic=0.0; value.emission=vec3(0);"
            " value.specular=0.0; value.coat=0.0;"
            " value.coatRoughness=0.1; return value;\n }\n}\n";
  return source;
}
} // namespace ovr::mdl
