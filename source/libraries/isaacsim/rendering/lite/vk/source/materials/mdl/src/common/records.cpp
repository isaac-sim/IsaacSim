// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "../detail/shader_assembly.h"
#include <ovr/mdl/common.h>

namespace ovr::mdl {
std::optional<ProgramBindings>
prepareCommonRecord(const DiffuseProgram &program) {
  auto assembled = detail::assembleDiffuseMaterial(program, {}, false);
  if (!assembled.commonOnly)
    return std::nullopt;
  return std::move(assembled.bindings);
}
std::optional<ProgramBindings>
prepareCommonRecord(const RasterProgram &program) {
  for (const auto channel :
       {Channel::Normal, Channel::Roughness, Channel::Metallic,
        Channel::Emission, Channel::Specular, Channel::Coat,
        Channel::CoatRoughness})
    if (program.channel(channel).expression)
      return std::nullopt;
  auto assembled = detail::assembleRasterMaterial(program, {}, false);
  if (!assembled.commonOnly)
    return std::nullopt;
  return std::move(assembled.bindings);
}
} // namespace ovr::mdl
