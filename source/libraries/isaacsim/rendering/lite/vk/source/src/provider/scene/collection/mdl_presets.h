// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
// MDL preset modules without an MDL compiler. SimReady assets bind materials such as
//     export material Wood_New_A(*) = OmniPBR(diffuse_texture: texture_2d("./textures/A.png",
//     ::tex::gamma_srgb), ...);
// with no USD inputs: every value is a literal argument of the module. The non-MDL material reader
// takes these literals as the values of the inputs the shader prim leaves unauthored (an authored
// input still wins, as MDL's
// (*) parameter list makes every argument overridable).
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace ovr::provider::collection {
struct MdlPresetArgument {
  enum class Kind {
    Number,
    Bool,
    Vector,  // color(r, g, b), color(v), float2(x, y), float3(...)
    Texture, // texture_2d("path", gamma): path resolved against the module; empty for texture_2d()
    Other    // enums and expressions: not represented
  } kind{Kind::Other};
  std::vector<float> values;
  std::string path;
};
struct MdlPreset {
  // The material the module calls (OmniPBR, OmniGlass, ...), without its module qualification.
  std::string callee;
  std::map<std::string, MdlPresetArgument> arguments;
};
// The presets of the module at a resolved path, by exported material name: parsed once and cached.
// Empty when the file cannot be read or exports no preset (a material with its own body is not a
// preset).
std::shared_ptr<const std::map<std::string, MdlPreset>> mdl_presets(const std::string &module_path);
// The module source's presets parsed from text (module_directory resolves texture paths). For
// tests.
std::map<std::string, MdlPreset> parse_mdl_presets(const std::string &text,
                                                   const std::string &module_directory);

// The preset the material reader is reading a shader of (set by MdlPresetScope), or null.
struct ActiveMdlPreset {
  std::string shader;
  const MdlPreset *preset{};
};
const ActiveMdlPreset *active_mdl_preset();
// While alive, unauthored "inputs:<name>" reads of shader take the preset's argument <name>.
class MdlPresetScope {
public:
  MdlPresetScope(std::string shader, const MdlPreset *preset);
  ~MdlPresetScope();
  MdlPresetScope(const MdlPresetScope &) = delete;
  MdlPresetScope &operator=(const MdlPresetScope &) = delete;

private:
  ActiveMdlPreset previous_;
  bool hadPrevious_{};
};
// The active preset's argument for attribute attr of prim ("inputs:<name>"), or null.
const MdlPresetArgument *mdl_preset_argument(const std::string &prim, const std::string &attr);
} // namespace ovr::provider::collection
