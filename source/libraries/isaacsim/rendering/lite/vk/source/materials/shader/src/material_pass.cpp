// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include <ovr/shader/compiler.h>
#include <ovr/shader/mdl_runtime.h>
#include <stdexcept>
namespace ovr::shader {
std::string composeMaterialPass(std::string_view material,
                                std::string_view pass,
                                std::string_view bindings) {
  for (auto source : {material, pass, bindings})
    if (source.empty() || source.find('\0') != source.npos)
      throw std::runtime_error("Invalid material pass source");
  if (!pass.starts_with("#version ") || pass.find('\n') == pass.npos)
    throw std::runtime_error("Renderer pass requires an initial #version line");
  std::string result(material);
  result += "\n#extension GL_EXT_nonuniform_qualifier : require\n"
            "#define OVR_MATERIAL_PROGRAM 1\n";
  result += mdlRuntimeSource();
  result += mdlResourceSource();
  result += '\n';
  result += bindings;
  result += "\n#line 2\n";
  result += pass.substr(pass.find('\n') + 1);
  return result;
}
} // namespace ovr::shader
