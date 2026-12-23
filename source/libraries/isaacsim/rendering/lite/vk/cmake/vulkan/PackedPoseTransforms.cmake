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

# GPU-owned relaxed pose arithmetic and retained source uploads.
set(packed_pose_shader ${CMAKE_CURRENT_BINARY_DIR}/packed_pose_transforms_comp)
add_custom_command(OUTPUT ${packed_pose_shader}.h
  COMMAND ${GLSLANG} -V --target-env vulkan1.3 ${lite_vk_vulkan_source}/shaders/scene/packed_pose_transforms.comp -o ${packed_pose_shader}.spv
  COMMAND ${SPIRV_VAL} --target-env vulkan1.3 ${packed_pose_shader}.spv
  COMMAND ${EMBED_SPIRV} ${packed_pose_shader}.spv ${packed_pose_shader}.h packed_pose_transforms_comp --configuration=$<CONFIG>
  DEPENDS ${lite_vk_vulkan_source}/shaders/scene/packed_pose_transforms.comp ${lite_vk_vulkan_source}/shaders/scene/raster_transform_class.glsl ${lite_vk_source}/tools/embed_spirv.py
    ${shader_compile_tools} VERBATIM)
target_sources(ovr_backend_vulkan PRIVATE ${lite_vk_vulkan_source}/scene/packed_pose_transforms.cpp
  ${lite_vk_vulkan_source}/scene/packed_instance_uploads.cpp ${packed_pose_shader}.h)
