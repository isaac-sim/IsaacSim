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
# GPU-owned transform history; shares the ordinary surface identity ABI.
foreach(motion_variant motion_prepare surface_motion_regional)
  set(motion_source ${motion_variant})
  set(motion_defines)
  set(motion_point_dependencies)
  if(motion_variant STREQUAL "surface_motion_regional")
    set(motion_source surface_motion)
    set(motion_defines -DOVR_REGIONAL_GEOMETRY=1)
    set(motion_point_dependencies ${lite_vk_vulkan_source}/shaders/surface_motion_reconstruct.glsl)
  endif()
  set(motion_header "${CMAKE_CURRENT_BINARY_DIR}/${motion_variant}_comp.h")
  set(motion_spirv "${CMAKE_CURRENT_BINARY_DIR}/${motion_variant}_comp.spv")
  add_custom_command(OUTPUT "${motion_header}"
    COMMAND ${GLSLANG} -V --target-env vulkan1.3 ${motion_defines}
      "${lite_vk_vulkan_source}/shaders/${motion_source}.comp" -o "${motion_spirv}"
    COMMAND ${SPIRV_VAL} --target-env vulkan1.3 "${motion_spirv}"
    COMMAND ${EMBED_SPIRV} "${motion_spirv}" "${motion_header}" ${motion_variant}_comp --configuration=$<CONFIG>
    DEPENDS "${lite_vk_vulkan_source}/shaders/${motion_source}.comp" ${surface_identity_dependencies}
      ${lite_vk_vulkan_source}/shaders/surface_reconstruct.glsl ${motion_point_dependencies}
      ${lite_vk_vulkan_source}/shaders/surface_instance.glsl ${lite_vk_vulkan_source}/shaders/geometry/regional_vertex.glsl
      "${lite_vk_source}/include/ovr/detail/regional_raster_layout.h"
      "${lite_vk_source}/tools/embed_spirv.py" ${shader_compile_tools} VERBATIM)
  target_sources(ovr_backend_vulkan PRIVATE "${motion_header}")
endforeach()
target_sources(ovr_backend_vulkan PRIVATE ${lite_vk_vulkan_source}/temporal/motion.cpp)
set_property(SOURCE ${lite_vk_vulkan_source}/runtime/device.cpp APPEND PROPERTY OBJECT_DEPENDS
  "${CMAKE_CURRENT_BINARY_DIR}/surface_motion_regional_comp.h")
set_property(SOURCE ${lite_vk_vulkan_source}/temporal/motion.cpp APPEND PROPERTY OBJECT_DEPENDS
  "${CMAKE_CURRENT_BINARY_DIR}/motion_prepare_comp.h")
