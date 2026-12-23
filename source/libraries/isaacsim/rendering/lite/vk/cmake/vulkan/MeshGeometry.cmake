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

# Tool support and device support are independent. Old compiler installations
# continue to build the indexed renderer; do not generate unsupported SPIR-V.
include(CheckCXXSourceCompiles)
include(CMakePushCheckState)
cmake_push_check_state(RESET)
set(CMAKE_REQUIRED_INCLUDES "${Vulkan_INCLUDE_DIRS}")
check_cxx_source_compiles("#include <vulkan/vulkan.h>
int main() { VkPhysicalDeviceMeshShaderFeaturesEXT f{}; return int(f.meshShader); }"
  OVR_VULKAN_MESH_HEADERS)
cmake_pop_check_state()
set(mesh_probe_source "${CMAKE_CURRENT_BINARY_DIR}/mesh_probe.mesh")
file(WRITE "${mesh_probe_source}" "#version 460\n#extension GL_EXT_mesh_shader : require\nlayout(local_size_x=32) in;\nlayout(triangles,max_vertices=3,max_primitives=1) out;\nvoid main() { SetMeshOutputsEXT(0,0); }\n")
execute_process(COMMAND ${ovr_glslang_executable} -V --target-env vulkan1.3
  --target-env spirv1.5 "${mesh_probe_source}"
  -o "${CMAKE_CURRENT_BINARY_DIR}/mesh_probe.spv"
  RESULT_VARIABLE mesh_compile_result OUTPUT_VARIABLE mesh_compile_log ERROR_VARIABLE mesh_compile_error)
set(mesh_validate_result 1)
if(mesh_compile_result EQUAL 0)
  execute_process(COMMAND ${SPIRV_VAL} --target-env vulkan1.3
    "${CMAKE_CURRENT_BINARY_DIR}/mesh_probe.spv"
    RESULT_VARIABLE mesh_validate_result OUTPUT_VARIABLE mesh_validate_log ERROR_VARIABLE mesh_validate_error)
endif()
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/mesh_toolchain.log"
  "${mesh_compile_log}${mesh_compile_error}${mesh_validate_log}${mesh_validate_error}")
if(NOT OVR_VULKAN_MESH_HEADERS OR NOT mesh_compile_result EQUAL 0 OR NOT mesh_validate_result EQUAL 0)
  message(STATUS "Optional EXT mesh shaders unavailable in build toolchain (see mesh_toolchain.log)")
  return()
endif()
message(STATUS "EXT mesh shader compilation and validation supported")
target_compile_definitions(ovr_backend_vulkan PRIVATE OVR_VULKAN_MESH=1)
set(mesh_runtime_headers)
foreach(variant surface_opaque surface_coverage fragment)
  set(symbol regional_mesh_${variant})
  set(defines -DOVR_COMMON_MATERIAL_RECORDS=1 -DOVR_MESH_GEOMETRY=1)
  if(variant STREQUAL fragment)
    set(source ${lite_vk_vulkan_source}/shaders/surface_id.frag)
  else()
    set(source ${lite_vk_vulkan_source}/shaders/geometry/mesh/surface.mesh)
    if(variant STREQUAL surface_opaque)
      list(APPEND defines -DOVR_ID_OPAQUE=1)
    endif()
  endif()
  add_custom_command(OUTPUT "${CMAKE_CURRENT_BINARY_DIR}/${symbol}.h"
    COMMAND ${ovr_glslang_executable} -V --target-env vulkan1.3 --target-env spirv1.5
      ${defines} "${source}" -o "${CMAKE_CURRENT_BINARY_DIR}/${symbol}.spv"
    COMMAND ${SPIRV_VAL} --target-env vulkan1.3 "${CMAKE_CURRENT_BINARY_DIR}/${symbol}.spv"
    COMMAND ${Python_EXECUTABLE} "${lite_vk_source}/tools/embed_spirv.py"
      "${CMAKE_CURRENT_BINARY_DIR}/${symbol}.spv" "${CMAKE_CURRENT_BINARY_DIR}/${symbol}.h" ${symbol}
    DEPENDS ${source} ${lite_vk_vulkan_source}/shaders/geometry/regional_vertex.glsl ${lite_vk_vulkan_source}/shaders/surface_instance.glsl
      ${lite_vk_vulkan_source}/shaders/surface_identity.glsl ${lite_vk_vulkan_source}/shaders/opacity.glsl ${common_material_dependencies}
      "${lite_vk_source}/include/ovr/detail/surface_identity_layout.h"
      "${lite_vk_source}/include/ovr/detail/regional_raster_layout.h"
      "${lite_vk_source}/tools/embed_spirv.py" "${ovr_glslang_executable}" "${SPIRV_VAL}" VERBATIM)
  list(APPEND mesh_runtime_headers "${CMAKE_CURRENT_BINARY_DIR}/${symbol}.h")
endforeach()
set(mesh_work_header "${CMAKE_CURRENT_BINARY_DIR}/regional_mesh_work_comp.h")
add_custom_command(OUTPUT "${mesh_work_header}"
  COMMAND ${ovr_glslang_executable} -V --target-env vulkan1.3 --target-env spirv1.5
    "${lite_vk_vulkan_source}/shaders/geometry/mesh/work.comp"
    -o "${CMAKE_CURRENT_BINARY_DIR}/regional_mesh_work_comp.spv"
  COMMAND ${SPIRV_VAL} --target-env vulkan1.3 "${CMAKE_CURRENT_BINARY_DIR}/regional_mesh_work_comp.spv"
  COMMAND ${Python_EXECUTABLE} "${lite_vk_source}/tools/embed_spirv.py"
    "${CMAKE_CURRENT_BINARY_DIR}/regional_mesh_work_comp.spv" "${mesh_work_header}" regional_mesh_work_comp
  DEPENDS ${lite_vk_vulkan_source}/shaders/geometry/mesh/work.comp "${lite_vk_source}/tools/embed_spirv.py"
    "${ovr_glslang_executable}" "${SPIRV_VAL}" VERBATIM)
target_sources(ovr_backend_vulkan PRIVATE ${lite_vk_vulkan_source}/geometry/mesh/capabilities.cpp
  ${lite_vk_vulkan_source}/geometry/mesh/work.cpp ${lite_vk_vulkan_source}/geometry/mesh/scene.cpp ${lite_vk_vulkan_source}/geometry/mesh/raster.cpp
  ${lite_vk_vulkan_source}/runtime/mesh_commands.cpp "${mesh_work_header}" ${mesh_runtime_headers})
