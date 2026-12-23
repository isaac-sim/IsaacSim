// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "includes.h"
#include "failure_artifact.h"
#include "precision.h"
#include "spv_cache.h"
#include <glslang/Include/glslang_c_interface.h>
#include <glslang/Public/resource_limits_c.h>
#include <memory>
#include <ovr/shader/compiler.h>
#include <stdexcept>
#include <string>
namespace ovr::shader {
namespace {
struct Process {
  Process() {
    if (!glslang_initialize_process())
      throw std::runtime_error("Cannot initialize material shader compiler");
  }
  ~Process() { glslang_finalize_process(); }
};
} // namespace
std::vector<uint32_t> compileMaterial(std::string_view source, Stage stage) {
  return compileMaterial(source, stage, {});
}
std::vector<uint32_t> compileMaterial(std::string_view source, Stage stage,
                                      std::span<const IncludeSource> includes,
                                      std::string_view sourceName) {
  if (source.empty() || source.find('\0') != std::string_view::npos)
    throw std::runtime_error("Material shader source is empty or contains NUL");
  glslang_stage_t shaderStage;
  switch (stage) {
  case Stage::Vertex:
    shaderStage = GLSLANG_STAGE_VERTEX;
    break;
  case Stage::Fragment:
    shaderStage = GLSLANG_STAGE_FRAGMENT;
    break;
  case Stage::Compute:
    shaderStage = GLSLANG_STAGE_COMPUTE;
    break;
  default:
    throw std::runtime_error("Invalid material shader stage");
  }
  if (auto cached = detail::loadSpirv(source, stage, includes, sourceName))
    return std::move(*cached);
  static Process process;
  const std::string owned(source);
  glslang_input_t input{};
  input.language = GLSLANG_SOURCE_GLSL;
  input.stage = shaderStage;
  input.client = GLSLANG_CLIENT_VULKAN;
  input.client_version = GLSLANG_TARGET_VULKAN_1_1;
  input.target_language = GLSLANG_TARGET_SPV;
  input.target_language_version = GLSLANG_TARGET_SPV_1_3;
  input.code = owned.c_str();
  input.default_version = 450;
  input.default_profile = GLSLANG_CORE_PROFILE;
  input.messages = static_cast<glslang_messages_t>(
      GLSLANG_MSG_SPV_RULES_BIT | GLSLANG_MSG_VULKAN_RULES_BIT);
  input.resource = glslang_default_resource();
  detail::Includes library(includes, sourceName);
  input.callbacks_ctx = &library;
  input.callbacks.include_local = [](void *context, const char *header,
                                     const char *parent, size_t depth) {
    return static_cast<detail::Includes *>(context)->resolve(header, parent,
                                                             depth, true);
  };
  input.callbacks.include_system = [](void *context, const char *header,
                                      const char *parent, size_t depth) {
    return static_cast<detail::Includes *>(context)->resolve(header, parent,
                                                             depth, false);
  };
  input.callbacks.free_include_result = [](void *,
                                           glsl_include_result_t *result) {
    delete result;
    return 0;
  };
  std::unique_ptr<glslang_shader_t, decltype(&glslang_shader_delete)> shader(
      glslang_shader_create(&input), glslang_shader_delete);
  if (!shader)
    throw std::runtime_error("Cannot allocate material shader");
  const bool preprocessed = glslang_shader_preprocess(shader.get(), &input);
  library.rethrowFailure();
  if (!preprocessed || !glslang_shader_parse(shader.get(), &input)) {
    const std::string diagnostic = std::string("Material GLSL failed (") +
        (sourceName.empty() ? "unnamed" : std::string(sourceName)) + "): " +
        glslang_shader_get_info_log(shader.get());
    throw std::runtime_error(diagnostic + detail::failureArtifact(
        source, glslang_shader_get_preprocessed_code(shader.get()), sourceName,
        stage == Stage::Vertex ? "vert" : stage == Stage::Fragment ? "frag" : "comp",
        diagnostic));
  }
  std::unique_ptr<glslang_program_t, decltype(&glslang_program_delete)> program(
      glslang_program_create(), glslang_program_delete);
  if (!program)
    throw std::runtime_error("Cannot allocate material program");
  glslang_program_add_shader(program.get(), shader.get());
  if (!glslang_program_link(program.get(), input.messages))
    throw std::runtime_error(std::string("Material GLSL link failed: ") +
                             glslang_program_get_info_log(program.get()));
  glslang_spv_options_t options{};
  options.disable_optimizer = true;
  glslang_program_SPIRV_generate_with_options(program.get(), shaderStage,
                                              &options);
  const size_t count = glslang_program_SPIRV_get_size(program.get());
  const auto *words = glslang_program_SPIRV_get_ptr(program.get());
  if (!count || !words)
    throw std::runtime_error("Material shader generated no SPIR-V");
  auto result =
      detail::preserveArithmetic(std::vector<uint32_t>(words, words + count));
  detail::saveSpirv(source, stage, includes, sourceName, result);
  return result;
}
} // namespace ovr::shader
