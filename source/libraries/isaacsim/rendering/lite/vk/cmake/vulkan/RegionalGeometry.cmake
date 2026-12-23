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

# Portable regional work generation; explicit dependencies avoid rebuilding
# lighting/material shaders when only the geometry scheduler changes.
set(regional_sources ${lite_vk_vulkan_source}/geometry/source_ranges.cpp ${lite_vk_vulkan_source}/compute/program.cpp ${lite_vk_vulkan_source}/geometry/regional_publication.cpp ${lite_vk_vulkan_source}/geometry/regional_residency.cpp ${lite_vk_vulkan_source}/geometry/regional_plan.cpp ${lite_vk_vulkan_source}/geometry/regional_scene.cpp ${lite_vk_vulkan_source}/geometry/regional_scene_selection.cpp ${lite_vk_vulkan_source}/geometry/regional_scene_prototypes.cpp ${lite_vk_vulkan_source}/geometry/regional_scene_tiny_raster.cpp ${lite_vk_vulkan_source}/geometry/regional_tiny_raster.cpp)
set(regional_tiny_headers)
foreach(stage raster.comp compare.comp depth.vert resolve.vert resolve.frag)
  string(REPLACE "." "_" symbol "regional_tiny_${stage}")
  set(source ${lite_vk_vulkan_source}/shaders/geometry/regional_tiny_${stage})
  add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.h
    COMMAND ${GLSLANG} -V --target-env vulkan1.3 ${source} -o ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.spv
    COMMAND ${SPIRV_VAL} --target-env vulkan1.3 ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.spv
    COMMAND ${EMBED_SPIRV} ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.spv ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.h ${symbol} --configuration=$<CONFIG>
    DEPENDS ${source} ${lite_vk_vulkan_source}/shaders/geometry/regional_tiny_common.glsl
      ${lite_vk_source}/tools/embed_spirv.py ${shader_compile_tools} VERBATIM)
  list(APPEND regional_tiny_headers ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.h)
endforeach()
list(APPEND regional_sources ${regional_tiny_headers})
foreach(stage work draw indirect admission triangle_profile)
  set(symbol regional_${stage}_comp)
  add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.h
    COMMAND ${GLSLANG} -V --target-env vulkan1.3 ${lite_vk_vulkan_source}/shaders/geometry/regional_${stage}.comp -o ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.spv
    COMMAND ${SPIRV_VAL} --target-env vulkan1.3 ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.spv
    COMMAND ${EMBED_SPIRV} ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.spv ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.h ${symbol} --configuration=$<CONFIG>
    DEPENDS ${lite_vk_vulkan_source}/shaders/geometry/regional_${stage}.comp ${lite_vk_source}/tools/embed_spirv.py ${shader_compile_tools} VERBATIM)
  list(APPEND regional_sources ${lite_vk_vulkan_source}/geometry/regional_${stage}.cpp ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.h)
endforeach()
# Keep the original eight-binding program available on minimum-limit devices.
set(symbol regional_work_classes_comp)
add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.h
  COMMAND ${GLSLANG} -V --target-env vulkan1.3 -DOVR_REGIONAL_GPU_CLASSES=1 ${lite_vk_vulkan_source}/shaders/geometry/regional_work.comp -o ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.spv
  COMMAND ${SPIRV_VAL} --target-env vulkan1.3 ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.spv
  COMMAND ${EMBED_SPIRV} ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.spv ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.h ${symbol} --configuration=$<CONFIG>
  DEPENDS ${lite_vk_vulkan_source}/shaders/geometry/regional_work.comp ${lite_vk_vulkan_source}/shaders/scene/raster_transform_class.glsl ${lite_vk_source}/tools/embed_spirv.py ${shader_compile_tools} VERBATIM)
list(APPEND regional_sources ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.h)
foreach(variant work_masks work_masks_classes work_masks_hiz work_masks_classes_hiz indirect_masks)
  set(symbol regional_${variant}_comp)
  set(defines -DOVR_REGIONAL_SELECTION_MASKS=1)
  set(source ${lite_vk_vulkan_source}/shaders/geometry/regional_work.comp)
  if(variant MATCHES "^work_masks_classes")
    list(APPEND defines -DOVR_REGIONAL_GPU_CLASSES=1)
  elseif(variant STREQUAL "indirect_masks")
    set(source ${lite_vk_vulkan_source}/shaders/geometry/regional_indirect.comp)
  endif()
  if(variant MATCHES "_hiz$")
    list(APPEND defines -DOVR_REGIONAL_HIZ=1)
  endif()
  add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.h
    COMMAND ${GLSLANG} -V --target-env vulkan1.3 ${defines} ${source} -o ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.spv
    COMMAND ${SPIRV_VAL} --target-env vulkan1.3 ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.spv
    COMMAND ${EMBED_SPIRV} ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.spv ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.h ${symbol} --configuration=$<CONFIG>
    DEPENDS ${source} ${lite_vk_vulkan_source}/shaders/scene/raster_transform_class.glsl ${lite_vk_vulkan_source}/shaders/camera_depth_test.glsl ${lite_vk_source}/tools/embed_spirv.py ${shader_compile_tools} VERBATIM)
  list(APPEND regional_sources ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.h)
endforeach()
set(symbol regional_occlusion_comp)
add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.h
  COMMAND ${GLSLANG} -V --target-env vulkan1.3 ${lite_vk_vulkan_source}/shaders/geometry/regional_occlusion.comp -o ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.spv
  COMMAND ${SPIRV_VAL} --target-env vulkan1.3 ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.spv
  COMMAND ${EMBED_SPIRV} ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.spv ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.h ${symbol} --configuration=$<CONFIG>
  DEPENDS ${lite_vk_vulkan_source}/shaders/geometry/regional_occlusion.comp ${lite_vk_vulkan_source}/shaders/camera_depth_test.glsl ${lite_vk_source}/tools/embed_spirv.py ${shader_compile_tools} VERBATIM)
list(APPEND regional_sources ${lite_vk_vulkan_source}/geometry/regional_occlusion.cpp ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.h)
target_sources(ovr_backend_vulkan PRIVATE ${regional_sources})

# Packed runtime pages keep the standard varying/fragment contracts. Common
# records and grouped 4x reconstruction companions are indexed by the existing
# shader-variant machinery; no public material module or runtime knob is added.
set(regional_runtime_headers)
foreach(variant mesh_vert id_vert id_opaque_vert id_frag ao_vert
                id_provoking_vert id_provoking_opaque_vert id_provoking_frag
                minimal_resolve_display minimal_resolve_hdr
                general_resolve_display general_resolve_hdr)
  set(symbol regional_immutable_${variant})
  set(defines -DOVR_REGIONAL_GEOMETRY=1)
  if(variant MATCHES "provoking")
    list(APPEND defines -DOVR_REGIONAL_PROVOKING=1)
  endif()
  if(variant STREQUAL "mesh_vert")
    set(source ${lite_vk_vulkan_source}/shaders/mesh.vert)
    list(APPEND defines -DOVR_REGIONAL_IMMUTABLE=1 -DOVR_MATERIAL_INSTANCE_BINDINGS=1)
  elseif(variant MATCHES "^id_.*vert$")
    set(source ${lite_vk_vulkan_source}/shaders/surface_id.vert)
    list(APPEND defines -DOVR_REGIONAL_IMMUTABLE=1)
    if(variant MATCHES "_opaque_vert$")
      list(APPEND defines -DOVR_ID_OPAQUE=1)
    endif()
  elseif(variant MATCHES "^id_.*frag$")
    set(source ${lite_vk_vulkan_source}/shaders/surface_id.frag)
  elseif(variant STREQUAL "ao_vert")
    set(source ${lite_vk_vulkan_source}/shaders/ao.vert)
    list(APPEND defines -DOVR_REGIONAL_IMMUTABLE=1 -DOVR_MATERIAL_INSTANCE_BINDINGS=1)
  else()
    set(symbol regional_${variant})
    set(source ${lite_vk_vulkan_source}/shaders/mesh.frag)
    if(variant MATCHES "^minimal")
      set(source ${lite_vk_vulkan_source}/shaders/minimal.frag)
    endif()
    list(APPEND defines -DOVR_SURFACE_RESOLVE=1)
    if(variant MATCHES "_hdr$")
      list(APPEND defines -DOVR_HDR_SCENE_COLOR=1)
    endif()
  endif()
  add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.h
    COMMAND ${GLSLANG} -V --target-env vulkan1.3 ${defines} ${source} -o ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.spv
    COMMAND ${SPIRV_VAL} --target-env vulkan1.3 ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.spv
    COMMAND ${EMBED_SPIRV} ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.spv ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.h ${symbol} --configuration=$<CONFIG>
    DEPENDS ${source} ${lite_vk_vulkan_source}/shaders/geometry/regional_vertex.glsl ${lite_vk_vulkan_source}/shaders/surface_instance.glsl
      ${lite_vk_source}/include/ovr/detail/regional_raster_layout.h
      ${lite_vk_vulkan_source}/shaders/opacity.glsl ${lite_vk_vulkan_source}/shaders/surface_reconstruct.glsl ${common_material_dependencies}
      ${traversal_dependencies} ${lite_vk_source}/tools/embed_spirv.py ${shader_compile_tools} VERBATIM)
  list(APPEND regional_runtime_headers ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.h)
endforeach()
target_sources(ovr_backend_vulkan PRIVATE ${regional_runtime_headers})
add_custom_target(ovr_regional_material_shaders DEPENDS ${regional_runtime_headers})
add_dependencies(ovr_vulkan_embedded_shaders ovr_regional_material_shaders)
