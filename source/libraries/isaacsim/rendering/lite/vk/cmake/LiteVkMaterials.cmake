# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

# MDL compilation and baking (materials/mdl) and the runtime GLSL material compiler (materials/shader) of the patched
# renderer source. Generated sources go to generated/ in this directory's build directory.
set(lite_vk_mdl_source "${lite_vk_source}/materials/mdl")
set(lite_vk_shader_source "${lite_vk_source}/materials/shader")
set(lite_vk_generated "${CMAKE_CURRENT_BINARY_DIR}/generated")

ovr_read_common_material_source(OVR_COMMON_MATERIAL_SOURCE)
ovr_raw_string_body(OVR_COMMON_MATERIAL_SOURCE ovr_common "${OVR_COMMON_MATERIAL_SOURCE}")
configure_file("${lite_vk_mdl_source}/src/detail/common_material_source.h.in"
  "${lite_vk_generated}/mdl/common_material_source.h" @ONLY)

add_library(ovr_mdl STATIC
  "${lite_vk_mdl_source}/src/runtime.cpp"
  "${lite_vk_mdl_source}/src/compiler.cpp"
  "${lite_vk_mdl_source}/src/baker.cpp"
  "${lite_vk_mdl_source}/src/bake_programs.cpp"
  "${lite_vk_mdl_source}/src/color_bake.cpp"
  "${lite_vk_mdl_source}/src/images.cpp"
  "${lite_vk_mdl_source}/src/png_initial_level.cpp"
  "${lite_vk_mdl_source}/src/profile.cpp"
  "${lite_vk_mdl_source}/src/templates.cpp"
  "${lite_vk_mdl_source}/src/program.cpp"
  "${lite_vk_mdl_source}/src/scene_data_audit.cpp"
  "${lite_vk_mdl_source}/src/surface_plan.cpp"
  "${lite_vk_mdl_source}/src/compact.cpp"
  "${lite_vk_mdl_source}/src/compact_pack.cpp"
  "${lite_vk_mdl_source}/src/compact_specialize.cpp"
  "${lite_vk_mdl_source}/src/compact_glsl.cpp"
  "${lite_vk_mdl_source}/src/common/lookup.cpp"
  "${lite_vk_mdl_source}/src/common/color.cpp"
  "${lite_vk_mdl_source}/src/common/scalar.cpp"
  "${lite_vk_mdl_source}/src/common/normal.cpp"
  "${lite_vk_mdl_source}/src/common/pack.cpp"
  "${lite_vk_mdl_source}/src/common/records.cpp"
  "${lite_vk_mdl_source}/src/common/shader.cpp"
  "${lite_vk_mdl_source}/src/diffuse_shader.cpp"
  "${lite_vk_mdl_source}/src/raster_shader.cpp"
  "${lite_vk_mdl_source}/src/raster_dispatch.cpp"
  "${lite_vk_mdl_source}/src/diffuse_batch.cpp")
add_library(ovr::mdl ALIAS ovr_mdl)
target_include_directories(ovr_mdl PUBLIC "${lite_vk_mdl_source}/include")
target_include_directories(ovr_mdl PRIVATE "${lite_vk_source}/include" "${lite_vk_generated}/mdl")
target_link_libraries(ovr_mdl PRIVATE lite_vk::mdl_sdk_headers PNG::PNG Threads::Threads ${CMAKE_DL_LIBS})
# Preserve the renderer's texture gamma calls when building against MDL SDK 2026.1.
target_compile_definitions(ovr_mdl PRIVATE OVR_MDL_HAVE_PNG=1 MI_NEURAYLIB_DEPRECATED_17_1=1)

ovr_read_material_arena_source(OVR_MATERIAL_ARENA_SOURCE)
ovr_read_texture_filter_source(OVR_TEXTURE_FILTER_SOURCE)
ovr_raw_string_body(OVR_MATERIAL_ARENA_SOURCE ovr_common "${OVR_MATERIAL_ARENA_SOURCE}")
configure_file("${lite_vk_shader_source}/src/common_records.cpp.in"
  "${lite_vk_generated}/shader/common_records.cpp" @ONLY)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
  "${lite_vk_shader_source}/glsl/mdl_runtime.glsl"
  "${lite_vk_shader_source}/glsl/compact_runtime.glsl"
  "${lite_vk_shader_source}/glsl/mdl_resources.glsl")
file(READ "${lite_vk_shader_source}/glsl/mdl_runtime.glsl" OVR_MDL_RUNTIME_SOURCE)
string(PREPEND OVR_MDL_RUNTIME_SOURCE "${OVR_TEXTURE_FILTER_SOURCE}\n")
ovr_raw_string_body(OVR_MDL_RUNTIME_SOURCE ovr_mdl "${OVR_MDL_RUNTIME_SOURCE}")
configure_file("${lite_vk_shader_source}/src/mdl_runtime.cpp.in" "${lite_vk_generated}/shader/mdl_runtime.cpp" @ONLY)
file(READ "${lite_vk_shader_source}/glsl/compact_runtime.glsl" OVR_COMPACT_RUNTIME_SOURCE)
ovr_raw_string_body(OVR_COMPACT_RUNTIME_SOURCE ovr_compact "${OVR_COMPACT_RUNTIME_SOURCE}")
configure_file("${lite_vk_shader_source}/src/compact_runtime.cpp.in"
  "${lite_vk_generated}/shader/compact_runtime.cpp" @ONLY)
file(READ "${lite_vk_shader_source}/glsl/mdl_resources.glsl" OVR_MDL_RESOURCE_SOURCE)
ovr_raw_string_body(OVR_MDL_RESOURCE_SOURCE OVR_MDL "${OVR_MDL_RESOURCE_SOURCE}")
configure_file("${lite_vk_shader_source}/src/mdl_resources.cpp.in"
  "${lite_vk_generated}/shader/mdl_resources.cpp" @ONLY)
add_library(ovr_material_shader STATIC
  "${lite_vk_shader_source}/src/compiler.cpp"
  "${lite_vk_shader_source}/src/precision.cpp"
  "${lite_vk_shader_source}/src/material_pass.cpp"
  "${lite_vk_shader_source}/src/spv_cache.cpp"
  "${lite_vk_generated}/shader/mdl_runtime.cpp"
  "${lite_vk_generated}/shader/compact_runtime.cpp"
  "${lite_vk_generated}/shader/mdl_resources.cpp"
  "${lite_vk_generated}/shader/common_records.cpp")
add_library(ovr::material_shader ALIAS ovr_material_shader)
target_include_directories(ovr_material_shader PUBLIC "${lite_vk_shader_source}/include")
target_link_libraries(ovr_material_shader PRIVATE glslang::glslang
  glslang::glslang-default-resource-limits SPIRV-Tools SPIRV-Headers::SPIRV-Headers Threads::Threads)
