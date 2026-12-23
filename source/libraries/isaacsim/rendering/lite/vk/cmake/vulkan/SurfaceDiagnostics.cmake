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
set(surface_group_headers)
foreach(samples 1 4)
  set(symbol surface_groups_${samples}_comp)
  add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.h
    COMMAND ${GLSLANG} -V --target-env vulkan1.3 -DOVR_SAMPLES=${samples}
      ${lite_vk_vulkan_source}/shaders/diagnostics/surface_groups.comp -o ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.spv
    COMMAND ${SPIRV_VAL} --target-env vulkan1.3 ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.spv
    COMMAND ${EMBED_SPIRV} ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.spv ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.h ${symbol} --configuration=$<CONFIG>
    DEPENDS ${lite_vk_vulkan_source}/shaders/diagnostics/surface_groups.comp ${lite_vk_source}/tools/embed_spirv.py ${shader_compile_tools} VERBATIM)
  list(APPEND surface_group_headers ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.h)
endforeach()
target_sources(ovr_backend_vulkan PRIVATE ${lite_vk_vulkan_source}/diagnostics/surface_groups.cpp ${surface_group_headers})
