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

set(transform_headers)
foreach(transform_name instance_transforms instance_transforms_strict instance_transforms_raw)
  set(transform_shader ${CMAKE_CURRENT_BINARY_DIR}/${transform_name}_comp)
  set(transform_source ${lite_vk_vulkan_source}/shaders/scene/${transform_name}.comp)
  set(transform_defines)
  if(transform_name STREQUAL "instance_transforms_raw")
    set(transform_source ${lite_vk_vulkan_source}/shaders/scene/instance_transforms_strict.comp)
    set(transform_defines -DOVR_RAW_FACTORS=1)
  endif()
  set(transform_verify)
  set(transform_verify_dependencies)
  if(NOT transform_name STREQUAL "instance_transforms")
    set(transform_verify COMMAND ${Python_EXECUTABLE} ${lite_vk_source}/tools/verify_factor_spirv.py ${transform_shader}.spv)
    set(transform_verify_dependencies ${lite_vk_source}/tools/verify_factor_spirv.py)
  endif()
  add_custom_command(OUTPUT ${transform_shader}.h
    COMMAND ${GLSLANG} -V --target-env vulkan1.3 ${transform_defines} ${transform_source} -o ${transform_shader}.spv
    COMMAND ${SPIRV_VAL} --target-env vulkan1.3 ${transform_shader}.spv
    ${transform_verify}
    COMMAND ${EMBED_SPIRV} ${transform_shader}.spv ${transform_shader}.h ${transform_name}_comp --configuration=$<CONFIG>
    DEPENDS ${transform_source} ${lite_vk_vulkan_source}/shaders/scene/factor_encoding.glsl ${lite_vk_vulkan_source}/shaders/scene/factor_pair.glsl
      ${lite_vk_source}/tools/embed_spirv.py ${transform_verify_dependencies} ${shader_compile_tools} VERBATIM)
  list(APPEND transform_headers ${transform_shader}.h)
endforeach()
target_sources(ovr_backend_vulkan PRIVATE ${lite_vk_vulkan_source}/scene/instance_transforms.cpp
  ${lite_vk_vulkan_source}/scene/instance_factor_uploads.cpp ${transform_headers})

set(pose_shader ${CMAKE_CURRENT_BINARY_DIR}/instance_pose_transforms_comp)
add_custom_command(OUTPUT ${pose_shader}.h
  COMMAND ${GLSLANG} -V --target-env vulkan1.3 ${lite_vk_vulkan_source}/shaders/scene/instance_pose_transforms.comp -o ${pose_shader}.spv
  COMMAND ${SPIRV_VAL} --target-env vulkan1.3 ${pose_shader}.spv
  COMMAND ${Python_EXECUTABLE} ${lite_vk_source}/tools/verify_factor_spirv.py ${pose_shader}.spv
  COMMAND ${EMBED_SPIRV} ${pose_shader}.spv ${pose_shader}.h instance_pose_transforms_comp --configuration=$<CONFIG>
  DEPENDS ${lite_vk_vulkan_source}/shaders/scene/instance_pose_transforms.comp ${lite_vk_vulkan_source}/shaders/scene/factor_pair.glsl
    ${lite_vk_vulkan_source}/shaders/scene/factor_encoding.glsl ${lite_vk_source}/tools/verify_factor_spirv.py
    ${lite_vk_source}/tools/embed_spirv.py ${shader_compile_tools} VERBATIM)
target_sources(ovr_backend_vulkan PRIVATE ${lite_vk_vulkan_source}/scene/instance_pose_transforms.cpp ${pose_shader}.h)
