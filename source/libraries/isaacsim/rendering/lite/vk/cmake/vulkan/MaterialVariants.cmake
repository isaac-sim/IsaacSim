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

# Ordinary and common materials share GLSL sources and the descriptor ABI.
# Compile them separately so ordinary startup does not parse unused evaluators.
set(EMBED_SPIRV ${Python_EXECUTABLE} ${lite_vk_source}/tools/embed_spirv.py
  --material-variants)
set(shader_compile_tools ${lite_vk_source}/tools/shaders/compile_variants.py)
# Coverage/authoring passes do not use the broad lighting dependency list, but
# their fixed-material companions consume the same schema and evaluator. Track
# those inputs explicitly or an incremental build can mix evaluator revisions.
set(common_material_dependencies
  ${lite_vk_source}/include/ovr/detail/material_record_layout.h
  ${lite_vk_source}/src/shaders/material_records.glsl
  ${lite_vk_source}/src/shaders/material_arena.glsl
  ${lite_vk_source}/src/shaders/texture_filter.glsl
  ${lite_vk_source}/include/ovr/detail/udim.h
  ${lite_vk_vulkan_source}/shaders/sparse_udim.glsl
  ${lite_vk_vulkan_source}/shaders/material_image_sample.glsl
  ${lite_vk_vulkan_source}/shaders/common_material.glsl
  ${lite_vk_vulkan_source}/shaders/material_arena_bindings.glsl)
set(material_variant_tools
  ${lite_vk_source}/tools/shaders/compile_variants.py
  ${lite_vk_source}/tools/shaders/material_variants.py)
set(GLSLANG ${Python_EXECUTABLE} ${lite_vk_source}/tools/shaders/compile_variants.py
  --compiler ${GLSLANG} --validator ${SPIRV_VAL} --
  --target-env spirv1.5 -DOVR_COMMON_MATERIAL_RECORDS=1)

function(ovr_index_material_variants)
  # Include late authoring/depth sources as well as the lighting variants.
  get_target_property(headers ovr_backend_vulkan SOURCES)
  list(FILTER headers INCLUDE REGEX "^${CMAKE_CURRENT_BINARY_DIR}/.*[.]h$")
  list(REMOVE_DUPLICATES headers)
  # A manifest also avoids the Windows command-line length limit.
  string(JOIN "\n" header_manifest ${headers})
  set(manifest "${CMAKE_CURRENT_BINARY_DIR}/material_shader_headers.txt")
  file(GENERATE OUTPUT "${manifest}" CONTENT "${header_manifest}\n")
  set(index "${CMAKE_CURRENT_BINARY_DIR}/material_shader_variants.cpp")
  set(stamp "${CMAKE_CURRENT_BINARY_DIR}/material_shader_variants.stamp")
  add_custom_command(OUTPUT ${stamp}
    BYPRODUCTS ${index}
    COMMAND ${Python_EXECUTABLE} ${lite_vk_source}/tools/shaders/material_variants.py
      ${index} --manifest ${manifest}
    COMMAND ${CMAKE_COMMAND} -E touch ${stamp}
    DEPENDS ${headers} ${manifest} ${material_variant_tools} VERBATIM)
  add_custom_target(ovr_vulkan_material_variant_index DEPENDS ${stamp})
  add_dependencies(ovr_vulkan_material_variant_index ovr_vulkan_embedded_shaders)
  add_dependencies(ovr_backend_vulkan ovr_vulkan_material_variant_index)
endfunction()
cmake_language(DEFER CALL ovr_index_material_variants)
