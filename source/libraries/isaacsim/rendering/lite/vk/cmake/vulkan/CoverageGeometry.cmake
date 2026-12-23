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

set(coverage_headers)
foreach(kernel view_cache layers surface_layers capture moments moment_publish hierarchy_work footprint_work footprint_lists composition radiance view_requests draw_work source_mask exclusion diagnostics lighting)
  set(symbol coverage_${kernel}_comp)
  set(header "${CMAKE_CURRENT_BINARY_DIR}/${symbol}.h")
  set(source "${lite_vk_vulkan_source}/shaders/geometry/coverage/${kernel}.comp")
  set(defines)
  set(coverage_kernel_dependencies)
  if(kernel STREQUAL "composition")
    list(APPEND coverage_kernel_dependencies ${lite_vk_vulkan_source}/shaders/geometry/coverage/footprint_opacity.glsl)
  endif()
  if(kernel STREQUAL "radiance")
    list(APPEND coverage_kernel_dependencies ${lite_vk_vulkan_source}/shaders/lighting.glsl)
  endif()
  if(kernel STREQUAL "surface_layers")
    set(source "${lite_vk_vulkan_source}/shaders/geometry/coverage/layers.comp")
    set(defines -DOVR_COVERAGE_SURFACE=1)
  endif()
  add_custom_command(OUTPUT "${header}"
    COMMAND ${GLSLANG} -V --target-env vulkan1.3 ${defines} "${source}"
      -o "${CMAKE_CURRENT_BINARY_DIR}/${symbol}.spv"
    COMMAND ${SPIRV_VAL} --target-env vulkan1.3 "${CMAKE_CURRENT_BINARY_DIR}/${symbol}.spv"
    COMMAND ${EMBED_SPIRV} "${CMAKE_CURRENT_BINARY_DIR}/${symbol}.spv"
      "${header}" ${symbol} --configuration=$<CONFIG>
    DEPENDS "${source}" ${lite_vk_vulkan_source}/shaders/geometry/coverage/source.glsl ${lite_vk_vulkan_source}/shaders/geometry/coverage/light_field.glsl
      ${lite_vk_vulkan_source}/shaders/geometry/coverage/moment_record.glsl ${lite_vk_vulkan_source}/shaders/geometry/coverage/moment_table.glsl ${lite_vk_vulkan_source}/shaders/geometry/coverage/moment_address.glsl ${lite_vk_vulkan_source}/shaders/geometry/coverage/footprint.glsl
      ${coverage_kernel_dependencies}
      ${lite_vk_source}/src/shaders/diffuse_angular.h ${lite_vk_source}/src/shaders/cluster.h
      ${lite_vk_source}/src/shaders/area_light.h ${lite_vk_source}/src/shaders/diffuse_light.h
      ${lite_vk_source}/tools/embed_spirv.py ${shader_compile_tools} VERBATIM)
  list(APPEND coverage_headers "${header}")
endforeach()
foreach(stage capture.vert capture.frag surface.vert surface.frag clear.vert proxy.vert proxy.frag field_proxy.frag source.vert source.frag source_legacy.vert source_legacy.frag display.frag)
  string(REPLACE "." "_" symbol "coverage_${stage}")
  set(source "${lite_vk_vulkan_source}/shaders/geometry/coverage/${stage}")
  set(defines)
  if(stage MATCHES "^source_legacy[.]")
    string(REPLACE "_legacy" "" original "${stage}")
    set(source "${lite_vk_vulkan_source}/shaders/geometry/coverage/${original}")
    set(defines -UOVR_COMMON_MATERIAL_RECORDS)
  elseif(stage STREQUAL "field_proxy.frag")
    set(source "${lite_vk_vulkan_source}/shaders/geometry/coverage/proxy.frag")
    set(defines -DOVR_COVERAGE_LIGHT_FIELD=1)
  elseif(stage STREQUAL "surface.vert")
    set(source "${lite_vk_vulkan_source}/shaders/geometry/coverage/capture.vert")
    set(defines -DOVR_COVERAGE_SURFACE=1)
  elseif(stage STREQUAL "surface.frag")
    set(source "${lite_vk_vulkan_source}/shaders/capture.frag")
    set(defines -DOVR_COVERAGE_SURFACE=1)
  elseif(stage STREQUAL "capture.frag")
    set(source "${lite_vk_vulkan_source}/shaders/capture.frag")
  endif()
  set(header "${CMAKE_CURRENT_BINARY_DIR}/${symbol}.h")
  add_custom_command(OUTPUT "${header}"
    COMMAND ${GLSLANG} -V --target-env vulkan1.3 ${defines} "${source}"
      -o "${CMAKE_CURRENT_BINARY_DIR}/${symbol}.spv"
    COMMAND ${SPIRV_VAL} --target-env vulkan1.3 "${CMAKE_CURRENT_BINARY_DIR}/${symbol}.spv"
    COMMAND ${EMBED_SPIRV} "${CMAKE_CURRENT_BINARY_DIR}/${symbol}.spv"
      "${header}" ${symbol} --configuration=$<CONFIG>
    DEPENDS "${source}" ${lite_vk_vulkan_source}/shaders/opacity.glsl ${lite_vk_vulkan_source}/shaders/surface_instance.glsl ${lite_vk_vulkan_source}/shaders/geometry/coverage/source.glsl ${lite_vk_vulkan_source}/shaders/geometry/coverage/light_field.glsl
      ${lite_vk_source}/src/shaders/diffuse_angular.h ${lite_vk_source}/src/shaders/cluster.h
      ${lite_vk_source}/src/shaders/area_light.h ${lite_vk_source}/src/shaders/diffuse_light.h
      ${lite_vk_vulkan_source}/shaders/lighting.glsl ${lite_vk_vulkan_source}/shaders/minimal_diffuse.glsl
      ${common_material_dependencies} ${material_variant_tools}
      ${lite_vk_source}/tools/embed_spirv.py ${shader_compile_tools} VERBATIM)
  list(APPEND coverage_headers "${header}")
endforeach()
target_sources(ovr_backend_vulkan PRIVATE
  ${lite_vk_vulkan_source}/geometry/coverage/geometry_residency.cpp ${lite_vk_vulkan_source}/geometry/coverage/aggregate_plan.cpp
  ${lite_vk_vulkan_source}/geometry/coverage/source_plan.cpp ${lite_vk_vulkan_source}/geometry/coverage/source_mask.cpp ${lite_vk_vulkan_source}/geometry/coverage/scene.cpp ${lite_vk_vulkan_source}/runtime/coverage.cpp
  ${lite_vk_vulkan_source}/geometry/coverage/exclusion.cpp ${lite_vk_vulkan_source}/geometry/coverage/diagnostics.cpp ${lite_vk_vulkan_source}/geometry/coverage/lighting.cpp
  ${lite_vk_vulkan_source}/geometry/coverage/draw_work.cpp ${lite_vk_vulkan_source}/geometry/coverage/raster.cpp ${lite_vk_vulkan_source}/geometry/coverage/source_raster.cpp
  ${lite_vk_vulkan_source}/geometry/coverage/view_cache.cpp ${lite_vk_vulkan_source}/geometry/coverage/layer_prepare.cpp ${lite_vk_vulkan_source}/geometry/coverage/moment_prepare.cpp
  ${lite_vk_vulkan_source}/geometry/coverage/moment_table.cpp ${lite_vk_vulkan_source}/geometry/coverage/hierarchy_work.cpp ${lite_vk_vulkan_source}/geometry/coverage/footprint_work.cpp ${lite_vk_vulkan_source}/geometry/coverage/footprint_lists.cpp
  ${lite_vk_vulkan_source}/geometry/coverage/capture.cpp ${lite_vk_vulkan_source}/geometry/coverage/residency.cpp ${lite_vk_vulkan_source}/geometry/coverage/view_requests.cpp ${lite_vk_vulkan_source}/geometry/coverage/composition.cpp ${lite_vk_vulkan_source}/geometry/coverage/radiance.cpp ${coverage_headers})
