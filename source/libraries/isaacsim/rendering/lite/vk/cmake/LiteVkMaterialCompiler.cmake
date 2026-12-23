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

# The adapter between the runtime material compiler and the Vulkan backend's pass sources, from
# src/backends/vulkan/material-compiler of the patched renderer source. It embeds those sources as text.
set(lite_vk_material_compiler_source "${lite_vk_source}/src/backends/vulkan/material-compiler")
file(GLOB material_sources CONFIGURE_DEPENDS
  "${lite_vk_source}/src/backends/vulkan/shaders/*.glsl"
  "${lite_vk_source}/src/backends/vulkan/shaders/geometry/regional_vertex.glsl"
  "${lite_vk_source}/src/backends/vulkan/shaders/mesh.vert"
  "${lite_vk_source}/src/backends/vulkan/shaders/mesh_minimal.frag"
  "${lite_vk_source}/src/backends/vulkan/shaders/mesh_diffuse_prepare.frag"
  "${lite_vk_source}/src/backends/vulkan/shaders/mesh.frag"
  "${lite_vk_source}/src/backends/vulkan/shaders/mesh_material_prepare.frag"
  "${lite_vk_source}/src/backends/vulkan/shaders/material_resolve.vert"
  "${lite_vk_source}/src/backends/vulkan/shaders/surface_id.vert"
  "${lite_vk_source}/src/backends/vulkan/shaders/surface_id.frag"
  "${lite_vk_source}/src/backends/vulkan/shaders/depth.vert"
  "${lite_vk_source}/src/backends/vulkan/shaders/ao.vert"
  "${lite_vk_source}/src/backends/vulkan/shaders/ao.frag"
  "${lite_vk_source}/src/backends/vulkan/shaders/shadow.vert"
  "${lite_vk_source}/src/backends/vulkan/shaders/shadow.frag"
  "${lite_vk_source}/src/backends/vulkan/shaders/shadow_capture.vert"
  "${lite_vk_source}/src/backends/vulkan/shaders/capture.frag"
  "${lite_vk_source}/src/shaders/*.h"
  "${lite_vk_source}/src/shaders/*.glsl"
  "${lite_vk_source}/include/ovr/detail/*.h")
list(FILTER material_sources EXCLUDE REGEX "/material_programs[.]h$")
# Host validation is not a shader include or a material-cache dependency.
list(FILTER material_sources EXCLUDE REGEX "/material_records[.]h$")
list(FILTER material_sources EXCLUDE REGEX "/(record_updates|record_upload_plan|instance_validation|instance_changes|instance_table|draw_plan_state)[.]h$")
set(OVR_MATERIAL_PASS_SOURCES "")
set(OVR_MATERIAL_PASS_DATA "")
set(_byte_source 0)
foreach(path IN LISTS material_sources)
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${path}")
  file(RELATIVE_PATH name "${lite_vk_source}" "${path}")
  file(READ "${path}" contents)
  string(LENGTH "${contents}" _source_length)
  # MSVC limits one string literal to 65535 bytes (C1091), so a longer source is embedded as a byte array.
  if(_source_length GREATER 65000)
    file(READ "${path}" _hex HEX)
    # Character literals, so bytes above 0x7f need no narrowing conversion.
    string(REGEX REPLACE "([0-9a-f][0-9a-f])" "'\\\\x\\1'," _bytes "${_hex}")
    string(REGEX REPLACE "(('[^']+',){24})" "\\1\n    " _bytes "${_bytes}")
    string(APPEND OVR_MATERIAL_PASS_DATA
      "constexpr char kByteSource${_byte_source}[]{\n    ${_bytes}\n};\n")
    string(APPEND OVR_MATERIAL_PASS_SOURCES
      "    {\"${name}\", std::string_view(kByteSource${_byte_source}, sizeof(kByteSource${_byte_source}))},\n")
    math(EXPR _byte_source "${_byte_source} + 1")
    continue()
  endif()
  string(FIND "${contents}" ")ovr_shader\"" terminator)
  if(NOT terminator EQUAL -1)
    message(FATAL_ERROR "Shader source contains bundle literal terminator: ${name}")
  endif()
  ovr_raw_string_literal(literal ovr_shader "${contents}")
  string(APPEND OVR_MATERIAL_PASS_SOURCES "    {\"${name}\", ${literal}},\n")
endforeach()
configure_file("${CMAKE_CURRENT_LIST_DIR}/MaterialCompilerSources.cpp.in" "${lite_vk_generated}/compiler/sources.cpp" @ONLY)
add_library(ovr_vulkan_material_compiler STATIC
  "${lite_vk_material_compiler_source}/material_compiler.cpp"
  "${lite_vk_material_compiler_source}/retained_programs.cpp"
  "${lite_vk_generated}/compiler/sources.cpp")
target_include_directories(ovr_vulkan_material_compiler PUBLIC "${lite_vk_source}/include")
target_link_libraries(ovr_vulkan_material_compiler PUBLIC ovr::material_shader)
