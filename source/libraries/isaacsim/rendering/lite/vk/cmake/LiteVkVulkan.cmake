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

# The Vulkan backend of the renderer and its embedded shaders, from
# src/backends/vulkan of the patched renderer source. Generated headers go to this directory's build directory.
set(lite_vk_vulkan_source "${lite_vk_source}/src/backends/vulkan")

# The Vulkan SDK and GLSL toolchain are private to this implementation.
find_program(GLSLANG glslangValidator PATHS "${ISAACSIM_PUBLIC_DEPS_NATIVE_ROOT}/bin" NO_DEFAULT_PATH REQUIRED)
find_program(SPIRV_VAL spirv-val PATHS "${ISAACSIM_PUBLIC_DEPS_NATIVE_ROOT}/bin" NO_DEFAULT_PATH REQUIRED)
set(ovr_glslang_executable "${GLSLANG}")
# Vulkan 1.3 accepts SPIR-V 1.5. Keep discard as OpKill: newer glslang
# releases can otherwise emit DemoteToHelperInvocation, whose optional device
# feature is not part of this backend's enabled feature set. The explicit
# SPIR-V target is independent of the Vulkan environment selected below.
include(${CMAKE_CURRENT_LIST_DIR}/vulkan/MaterialVariants.cmake)
set(surface_identity_dependencies ${lite_vk_vulkan_source}/shaders/surface_identity.glsl
  "${lite_vk_source}/include/ovr/detail/surface_identity_layout.h")
list(APPEND common_material_dependencies ${lite_vk_vulkan_source}/shaders/cluster_list.glsl ${surface_identity_dependencies} ${lite_vk_vulkan_source}/shaders/shading_frame.glsl)
add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/surface_preview_frag.h
  COMMAND ${GLSLANG} -V --target-env vulkan1.3 ${lite_vk_vulkan_source}/shaders/surface_preview.frag -o ${CMAKE_CURRENT_BINARY_DIR}/surface_preview_frag.spv
  COMMAND ${SPIRV_VAL} --target-env vulkan1.3 ${CMAKE_CURRENT_BINARY_DIR}/surface_preview_frag.spv
  COMMAND ${EMBED_SPIRV} ${CMAKE_CURRENT_BINARY_DIR}/surface_preview_frag.spv ${CMAKE_CURRENT_BINARY_DIR}/surface_preview_frag.h surface_preview_frag --configuration=$<CONFIG>
  DEPENDS ${common_material_dependencies} ${lite_vk_vulkan_source}/shaders/surface_preview.frag ${lite_vk_vulkan_source}/shaders/mesh_inputs.glsl ${lite_vk_vulkan_source}/shaders/surface_reconstruct.glsl ${lite_vk_vulkan_source}/shaders/surface_instance.glsl ${lite_vk_vulkan_source}/shaders/opacity.glsl ${lite_vk_vulkan_source}/shaders/lighting.glsl ${lite_vk_source}/src/shaders/cluster.h ${lite_vk_source}/tools/embed_spirv.py ${shader_compile_tools} VERBATIM)
list(APPEND mesh_headers ${CMAKE_CURRENT_BINARY_DIR}/surface_preview_frag.h)
add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/forward_preview_frag.h
  COMMAND ${GLSLANG} -V --target-env vulkan1.3 -DOVR_FORWARD_PREVIEW=1 ${lite_vk_vulkan_source}/shaders/surface_preview.frag -o ${CMAKE_CURRENT_BINARY_DIR}/forward_preview_frag.spv
  COMMAND ${SPIRV_VAL} --target-env vulkan1.3 ${CMAKE_CURRENT_BINARY_DIR}/forward_preview_frag.spv
  COMMAND ${EMBED_SPIRV} ${CMAKE_CURRENT_BINARY_DIR}/forward_preview_frag.spv ${CMAKE_CURRENT_BINARY_DIR}/forward_preview_frag.h forward_preview_frag --configuration=$<CONFIG>
  DEPENDS ${common_material_dependencies} ${lite_vk_vulkan_source}/shaders/surface_preview.frag ${lite_vk_vulkan_source}/shaders/mesh_inputs.glsl ${lite_vk_vulkan_source}/shaders/opacity.glsl ${lite_vk_vulkan_source}/shaders/lighting.glsl ${lite_vk_source}/src/shaders/cluster.h ${lite_vk_source}/tools/embed_spirv.py ${shader_compile_tools} VERBATIM)
list(APPEND mesh_headers ${CMAKE_CURRENT_BINARY_DIR}/forward_preview_frag.h)
# Minimal modes reuse ordinary material coverage and diffuse lighting, with
# separate forward/visibility resolve and linear-output attachment variants.
foreach(minimal_space forward resolve)
  foreach(minimal_output display hdr)
    set(minimal_symbol minimal_${minimal_space}_${minimal_output})
    set(minimal_defines)
    if(minimal_space STREQUAL "resolve")
      list(APPEND minimal_defines -DOVR_SURFACE_RESOLVE=1)
    endif()
    if(minimal_output STREQUAL "hdr")
      list(APPEND minimal_defines -DOVR_HDR_SCENE_COLOR=1)
    endif()
    add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/${minimal_symbol}.h
      COMMAND ${GLSLANG} -V --target-env vulkan1.3 ${minimal_defines} ${lite_vk_vulkan_source}/shaders/minimal.frag -o ${CMAKE_CURRENT_BINARY_DIR}/${minimal_symbol}.spv
      COMMAND ${SPIRV_VAL} --target-env vulkan1.3 ${CMAKE_CURRENT_BINARY_DIR}/${minimal_symbol}.spv
      COMMAND ${EMBED_SPIRV} ${CMAKE_CURRENT_BINARY_DIR}/${minimal_symbol}.spv ${CMAKE_CURRENT_BINARY_DIR}/${minimal_symbol}.h ${minimal_symbol} --configuration=$<CONFIG>
      DEPENDS ${common_material_dependencies} ${lite_vk_vulkan_source}/shaders/minimal.frag ${lite_vk_vulkan_source}/shaders/cluster_list.glsl ${lite_vk_vulkan_source}/shaders/minimal_diffuse.glsl ${lite_vk_vulkan_source}/shaders/photometric_light.glsl ${lite_vk_vulkan_source}/shaders/far_field_light.glsl ${lite_vk_source}/src/shaders/photometry.h
        ${lite_vk_vulkan_source}/shaders/mesh_inputs.glsl ${lite_vk_vulkan_source}/shaders/surface_reconstruct.glsl ${lite_vk_vulkan_source}/shaders/surface_instance.glsl
        ${lite_vk_vulkan_source}/shaders/opacity.glsl ${lite_vk_vulkan_source}/shaders/lighting.glsl ${lite_vk_source}/src/shaders/cluster.h
        ${lite_vk_source}/src/shaders/area_light.h ${lite_vk_source}/src/shaders/diffuse_light.h ${lite_vk_source}/src/shaders/layer_weight.h
        ${lite_vk_source}/tools/embed_spirv.py ${shader_compile_tools} VERBATIM)
    list(APPEND mesh_headers ${CMAKE_CURRENT_BINARY_DIR}/${minimal_symbol}.h)
  endforeach()
endforeach()
file(GLOB traversal_dependencies CONFIGURE_DEPENDS
  "${lite_vk_source}/src/shaders/*.h"
  "${lite_vk_source}/src/shaders/*.glsl"
  "${lite_vk_vulkan_source}/shaders/*.glsl")
# Only these shared contracts have shader consumers. CPU-only detail headers
# must not trigger recompilation of every lighting/material shader variant.
list(APPEND traversal_dependencies
  "${lite_vk_source}/include/ovr/detail/environment_filter.h"
  "${lite_vk_source}/include/ovr/detail/environment_probe_layout.h"
  "${lite_vk_source}/include/ovr/detail/irradiance_interpolation.h"
  "${lite_vk_source}/include/ovr/detail/lighting_table_layout.h"
  "${lite_vk_source}/include/ovr/detail/material_record_layout.h"
  "${lite_vk_source}/include/ovr/detail/shadow_metadata.h"
  "${lite_vk_source}/include/ovr/detail/surface_identity_layout.h")
# Runtime material composition owns these bindings; static variants do not
# include them. Editing this contract must not rebuild every lighting variant.
list(FILTER traversal_dependencies EXCLUDE REGEX "/material_program\\.glsl$")
# Camera work lists explicitly depend on these private includes below. They do
# not participate in lighting/material traversal and must not rebuild it.
list(FILTER traversal_dependencies EXCLUDE REGEX "/camera_(bounds|tree|lod|depth_test)\\.glsl$")
# Motion-only reconstruction has explicit dependencies on its two consumers.
list(FILTER traversal_dependencies EXCLUDE REGEX "/surface_motion_reconstruct[.]glsl$")
# The material schema and fixed evaluator also belong to ordinary pass sources.
list(FILTER traversal_dependencies EXCLUDE REGEX "/diffuse_receiver_(cache|resolve|pages)\\.glsl$")
# Reflection-only records do not affect ordinary lighting programs.
list(FILTER traversal_dependencies EXCLUDE REGEX "/reflection_(buffer|layout|resources)\\.glsl$")
# Retained direct visibility is an optional consumer, with its own variants.
list(FILTER traversal_dependencies EXCLUDE REGEX "/area_visibility_cache\\.glsl$")
list(FILTER traversal_dependencies EXCLUDE REGEX "/software_packet_visibility\\.glsl$")
# Incident-field math is private to its consumers, not ordinary lighting.
list(FILTER traversal_dependencies EXCLUDE REGEX "/incident_moments(_project)?\\.glsl$")
list(FILTER traversal_dependencies EXCLUDE REGEX "/incident_diffuse_.*\\.glsl$")
list(FILTER traversal_dependencies EXCLUDE REGEX "/diffuse_source_lights\\.glsl$")
list(FILTER traversal_dependencies EXCLUDE REGEX "/diffuse_source_surface\\.glsl$")
list(FILTER traversal_dependencies EXCLUDE REGEX "/software_bounds\\.glsl$")
# These are compute-producer details, not camera/material shader inputs.
list(FILTER traversal_dependencies EXCLUDE REGEX "/diffuse_(dependencies|transport)\\.glsl$")
list(FILTER traversal_dependencies EXCLUDE REGEX "/filterable_area_shadow\\.glsl$")
list(FILTER traversal_dependencies EXCLUDE REGEX "/diffuse_visibility_reuse\\.glsl$")
# Both probe prepare variants declare this dependency explicitly below.
list(FILTER traversal_dependencies EXCLUDE REGEX "/environment_probe_visibility[.]glsl$")
# Compile the same final shading program with an additional linear-radiance
# output. Capture/classification programs keep their existing attachment ABI.
function(ovr_compile_filterable symbol source)
  if(NOT source MATCHES "/mesh[.]frag$" OR "${ARGN}" MATCHES "OVR_SURFACE_COMPUTE|OVR_SURFACE_VISIBILITY_CAPTURE|OVR_SURFACE_VISIBILITY_CLASSIFY|OVR_SURFACE_MATERIAL_CAPTURE|OVR_DIRECT_LIGHT_|-S;comp")
    return()
  endif()
  set(filtered ${symbol}_filterable)
  add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/${filtered}.h
    COMMAND ${GLSLANG} -V --target-env vulkan1.3 ${ARGN} -DOVR_FILTERABLE_AREA_SHADOWS=1 ${source} -o ${CMAKE_CURRENT_BINARY_DIR}/${filtered}.spv
    COMMAND ${SPIRV_VAL} --target-env vulkan1.3 ${CMAKE_CURRENT_BINARY_DIR}/${filtered}.spv
    COMMAND ${EMBED_SPIRV} ${CMAKE_CURRENT_BINARY_DIR}/${filtered}.spv ${CMAKE_CURRENT_BINARY_DIR}/${filtered}.h ${filtered} --configuration=$<CONFIG>
    DEPENDS ${traversal_dependencies} ${lite_vk_vulkan_source}/shaders/filterable_area_shadow.glsl ${lite_vk_vulkan_source}/shaders/reflection_buffer.glsl ${lite_vk_vulkan_source}/shaders/reflection_layout.glsl
      ${lite_vk_vulkan_source}/shaders/diffuse_receiver_cache.glsl ${lite_vk_vulkan_source}/shaders/diffuse_receiver_resolve.glsl ${lite_vk_vulkan_source}/shaders/diffuse_receiver_pages.glsl
      ${source} ${lite_vk_source}/tools/embed_spirv.py ${shader_compile_tools} VERBATIM)
  set(mesh_headers ${mesh_headers} ${CMAKE_CURRENT_BINARY_DIR}/${filtered}.h PARENT_SCOPE)
  set_property(GLOBAL APPEND PROPERTY OVR_FILTERABLE_SHADER_SYMBOLS ${symbol})
endfunction()
# Dense mixed-light shading panels.
function(ovr_compile_panel symbol source)
  add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.h
    COMMAND ${GLSLANG} -V --target-env vulkan1.3 ${ARGN} ${lite_vk_vulkan_source}/${source} -o ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.spv
    COMMAND ${SPIRV_VAL} --target-env vulkan1.3 ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.spv
    COMMAND ${EMBED_SPIRV} ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.spv ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.h ${symbol} --configuration=$<CONFIG>
    DEPENDS ${traversal_dependencies} ${lite_vk_vulkan_source}/${source} ${lite_vk_vulkan_source}/shaders/dense/layout.glsl
      ${lite_vk_vulkan_source}/shaders/filterable_area_shadow.glsl ${lite_vk_vulkan_source}/shaders/dense/bricks.glsl
      ${lite_vk_vulkan_source}/shaders/dense/request.glsl ${lite_vk_vulkan_source}/shaders/dense/build.glsl
      ${lite_vk_source}/tools/embed_spirv.py ${shader_compile_tools} VERBATIM)
  set(mesh_headers ${mesh_headers} ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.h PARENT_SCOPE)
endfunction()
ovr_compile_panel(dense_prepare shaders/dense/prepare.comp)
ovr_compile_panel(dense_residual shaders/dense/residual.comp)
ovr_compile_panel(dense_evaluate shaders/dense/evaluate.comp)
ovr_compile_panel(dense_local shaders/dense/evaluate.comp -DOVR_DENSE_LOCAL=1)
ovr_compile_panel(dense_local_bricks shaders/dense/evaluate.comp -DOVR_DENSE_LOCAL=1 -DOVR_PANEL_BRICKS=1)
ovr_compile_panel(dense_bricks shaders/dense/evaluate.comp -DOVR_PANEL_BRICKS=1)
ovr_compile_panel(dense_brick_request shaders/dense/evaluate.comp -DOVR_PANEL_BRICKS=1 -DOVR_BRICK_REQUEST=1)
ovr_compile_panel(dense_brick_build shaders/dense/evaluate.comp -DOVR_PANEL_BRICKS=1 -DOVR_BRICK_BUILD=1)
ovr_compile_panel(dense_capture shaders/mesh.frag -DOVR_SURFACE_RESOLVE=1 -DOVR_DENSE_CAPTURE=1)
set(panel_defines -DOVR_SURFACE_RESOLVE=1 -DOVR_DENSE_READ=1)
ovr_compile_panel(dense_resolve shaders/mesh.frag ${panel_defines})
list(APPEND panel_defines -DOVR_HDR_SCENE_COLOR=1)
ovr_compile_panel(dense_resolve_hdr shaders/mesh.frag ${panel_defines})
list(APPEND panel_defines -DOVR_FILTERABLE_AREA_SHADOWS=1 -DOVR_DIFFUSE_IRRADIANCE=1 -DOVR_DIFFUSE_VISIBILITY_MASK=1)
ovr_compile_panel(dense_resolve_gi shaders/mesh.frag ${panel_defines})
ovr_compile_panel(dense_resolve_probes shaders/mesh.frag ${panel_defines} -DOVR_ENVIRONMENT_PROBES=1)
ovr_compile_panel(dense_audit shaders/mesh.frag ${panel_defines} -DOVR_ENVIRONMENT_PROBES=1 -DOVR_PANEL_AUDIT=1)
ovr_compile_panel(dense_audit_hdr shaders/mesh.frag -DOVR_SURFACE_RESOLVE=1 -DOVR_HDR_SCENE_COLOR=1 -DOVR_DENSE_READ=1 -DOVR_PANEL_AUDIT=1)
function(ovr_compile_hdr stage source)
  set(symbol ${stage}_hdr)
  set(receiver_dependencies)
  if("${ARGN}" MATCHES "OVR_FILTERABLE_AREA_SHADOWS")
    list(APPEND receiver_dependencies ${lite_vk_vulkan_source}/shaders/filterable_area_shadow.glsl)
  endif()
  if("${ARGN}" MATCHES "OVR_REFLECTION_GUIDES")
    list(APPEND receiver_dependencies ${lite_vk_vulkan_source}/shaders/reflection_buffer.glsl ${lite_vk_vulkan_source}/shaders/reflection_layout.glsl)
  endif()
  if("${ARGN}" MATCHES "OVR_DIFFUSE_RECEIVER_CACHE")
    list(APPEND receiver_dependencies ${lite_vk_vulkan_source}/shaders/diffuse_receiver_cache.glsl ${lite_vk_vulkan_source}/shaders/diffuse_receiver_resolve.glsl)
  endif()
  if("${ARGN}" MATCHES "OVR_DIFFUSE_RECEIVER_PAGES")
    list(APPEND receiver_dependencies ${lite_vk_vulkan_source}/shaders/diffuse_receiver_pages.glsl)
  endif()
  add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.h
    COMMAND ${GLSLANG} -V --target-env vulkan1.3 ${ARGN} -DOVR_HDR_SCENE_COLOR=1 ${source} -o ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.spv
    COMMAND ${SPIRV_VAL} --target-env vulkan1.3 ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.spv
    COMMAND ${EMBED_SPIRV} ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.spv ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.h ${symbol} --configuration=$<CONFIG>
    DEPENDS ${traversal_dependencies} ${receiver_dependencies} ${source} ${lite_vk_source}/tools/embed_spirv.py ${shader_compile_tools} VERBATIM)
  set(mesh_headers ${mesh_headers} ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.h)
  ovr_compile_filterable(${symbol} ${source} ${ARGN} -DOVR_HDR_SCENE_COLOR=1)
  set(mesh_headers ${mesh_headers} PARENT_SCOPE)
  if(source MATCHES "/mesh\\.frag$" AND "${ARGN}" MATCHES "OVR_SURFACE_RESOLVE=1" AND NOT "${ARGN}" MATCHES "OVR_DIFFUSE_RECEIVER_CACHE|OVR_SURFACE_COMPUTE|OVR_FIELD_RAY_QUERY|OVR_SURFACE_VISIBILITY_RECONSTRUCT|OVR_SURFACE_VISIBILITY_QUEUED_RESOLVE|OVR_DIRECT_LIGHT_|OVR_SURFACE_MATERIAL_READ")
    set(area_symbol ${symbol}_area)
    add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/${area_symbol}.h
      COMMAND ${GLSLANG} -V --target-env vulkan1.3 ${ARGN} -DOVR_HDR_SCENE_COLOR=1 -DOVR_AREA_SHADOW_CACHE=1 ${source} -o ${CMAKE_CURRENT_BINARY_DIR}/${area_symbol}.spv
      COMMAND ${SPIRV_VAL} --target-env vulkan1.3 ${CMAKE_CURRENT_BINARY_DIR}/${area_symbol}.spv
      COMMAND ${EMBED_SPIRV} ${CMAKE_CURRENT_BINARY_DIR}/${area_symbol}.spv ${CMAKE_CURRENT_BINARY_DIR}/${area_symbol}.h ${area_symbol} --configuration=$<CONFIG>
      DEPENDS ${traversal_dependencies} ${receiver_dependencies} ${lite_vk_vulkan_source}/shaders/area_visibility_cache.glsl ${source} ${lite_vk_source}/tools/embed_spirv.py ${shader_compile_tools} VERBATIM)
    set(mesh_headers ${mesh_headers} ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.h ${CMAKE_CURRENT_BINARY_DIR}/${area_symbol}.h PARENT_SCOPE)
    set(area_shader_symbols ${area_shader_symbols} ${symbol} PARENT_SCOPE)
  endif()
endfunction()
ovr_compile_hdr(hdr_display_reflection_frag ${lite_vk_vulkan_source}/shaders/hdr_display.frag -DOVR_REFLECTION_GUIDES=1)
foreach(gi_source forward forward_probes forward_probes_radiance resolve resolve_probes resolve_probes_radiance)
  set(gi_defines -DOVR_DIFFUSE_IRRADIANCE=1)
  if(gi_source MATCHES "^resolve")
    list(APPEND gi_defines -DOVR_SURFACE_RESOLVE=1)
  endif()
  if(gi_source MATCHES "probes")
    list(APPEND gi_defines -DOVR_ENVIRONMENT_PROBES=1)
  endif()
  if(gi_source MATCHES "radiance")
    list(APPEND gi_defines -DOVR_ENVIRONMENT_PROBE_RADIANCE=1)
  endif()
  ovr_compile_hdr(frag_${gi_source}_gi ${lite_vk_vulkan_source}/shaders/mesh.frag ${gi_defines})
  ovr_compile_hdr(frag_${gi_source}_gi_cells_profile ${lite_vk_vulkan_source}/shaders/mesh.frag ${gi_defines} -DOVR_DIFFUSE_CELL_PROFILE=1)
  ovr_compile_hdr(frag_${gi_source}_gi_cache ${lite_vk_vulkan_source}/shaders/mesh.frag ${gi_defines} -DOVR_DIFFUSE_RECEIVER_CACHE=1)
  ovr_compile_hdr(frag_${gi_source}_gi_cache_pages ${lite_vk_vulkan_source}/shaders/mesh.frag ${gi_defines} -DOVR_DIFFUSE_RECEIVER_CACHE=1 -DOVR_DIFFUSE_RECEIVER_PAGES=1)
  if(gi_source MATCHES "^resolve")
    ovr_compile_hdr(frag_${gi_source}_gi_mask ${lite_vk_vulkan_source}/shaders/mesh.frag ${gi_defines} -DOVR_DIFFUSE_VISIBILITY_MASK=1)
    # Opaque GI shading owns the same reflection guides as environment-only
    # shading. Transparent forward surfaces keep their existing fallback.
    ovr_compile_hdr(frag_${gi_source}_gi_reflection ${lite_vk_vulkan_source}/shaders/mesh.frag ${gi_defines} -DOVR_REFLECTION_GUIDES=1)
    ovr_compile_hdr(frag_${gi_source}_gi_cells_profile_reflection ${lite_vk_vulkan_source}/shaders/mesh.frag ${gi_defines} -DOVR_DIFFUSE_CELL_PROFILE=1 -DOVR_REFLECTION_GUIDES=1)
    ovr_compile_hdr(frag_${gi_source}_gi_mask_reflection ${lite_vk_vulkan_source}/shaders/mesh.frag ${gi_defines} -DOVR_DIFFUSE_VISIBILITY_MASK=1 -DOVR_REFLECTION_GUIDES=1)
    ovr_compile_hdr(frag_${gi_source}_gi_cache_screen ${lite_vk_vulkan_source}/shaders/mesh.frag ${gi_defines} -DOVR_DIFFUSE_RECEIVER_CACHE=1 -DOVR_DIFFUSE_RECEIVER_SCREEN=1)
  endif()
endforeach()
foreach(area_stage area_moments area_moments_downsample visibility_filterable)
  set(area_source area_moments.comp)
  set(area_defines)
  if(area_stage STREQUAL "area_moments_downsample")
    list(APPEND area_defines -DOVR_AREA_MOMENT_DOWNSAMPLE=1)
  elseif(area_stage STREQUAL "visibility_filterable")
    set(area_source visibility.comp)
    list(APPEND area_defines -DOVR_FILTERABLE_AREA_SHADOWS=1)
  endif()
  set(area_symbol ${area_stage}_comp)
  add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/${area_symbol}.h
    COMMAND ${GLSLANG} -V --target-env vulkan1.3 ${area_defines} ${lite_vk_vulkan_source}/shaders/${area_source} -o ${CMAKE_CURRENT_BINARY_DIR}/${area_symbol}.spv
    COMMAND ${SPIRV_VAL} --target-env vulkan1.3 ${CMAKE_CURRENT_BINARY_DIR}/${area_symbol}.spv
    COMMAND ${EMBED_SPIRV} ${CMAKE_CURRENT_BINARY_DIR}/${area_symbol}.spv ${CMAKE_CURRENT_BINARY_DIR}/${area_symbol}.h ${area_symbol} --configuration=$<CONFIG>
    DEPENDS ${traversal_dependencies} ${lite_vk_vulkan_source}/shaders/filterable_area_shadow.glsl ${lite_vk_vulkan_source}/shaders/${area_source} ${lite_vk_source}/tools/embed_spirv.py ${shader_compile_tools} VERBATIM)
  list(APPEND ao_headers ${CMAKE_CURRENT_BINARY_DIR}/${area_symbol}.h)
endforeach()
foreach(visibility_stage diffuse_visibility diffuse_visibility_profile diffuse_visibility_classify_reuse diffuse_visibility_classify_reuse_profile diffuse_visibility_queued_reuse diffuse_visibility_queued_reuse_profile diffuse_visibility_dispatch diffuse_connectivity_map diffuse_visibility_trace diffuse_visibility_trace_profile diffuse_visibility_trace_rt)
  set(visibility_defines)
  set(visibility_source diffuse_visibility.comp)
  if(visibility_stage STREQUAL "diffuse_visibility_dispatch")
    set(visibility_source diffuse_visibility_dispatch.comp)
  endif()
  if(visibility_stage MATCHES "profile$")
    list(APPEND visibility_defines -DOVR_DIFFUSE_CELL_PROFILE=1)
  endif()
  if(visibility_stage STREQUAL "diffuse_connectivity_map")
    list(APPEND visibility_defines -DOVR_DIFFUSE_CONNECTIVITY_MAP=1)
  endif()
  if(visibility_stage MATCHES "^diffuse_visibility_trace")
    list(APPEND visibility_defines -DOVR_DIFFUSE_VISIBILITY_TRACE=1)
  endif()
  if(visibility_stage STREQUAL "diffuse_visibility_trace_rt")
    list(APPEND visibility_defines -DOVR_GI_RAY_QUERY=1)
  endif()
  if(visibility_stage MATCHES "reuse")
    list(APPEND visibility_defines -DOVR_DIFFUSE_VISIBILITY_REUSE=1)
  endif()
  if(visibility_stage MATCHES "classify")
    list(APPEND visibility_defines -DOVR_DIFFUSE_VISIBILITY_CLASSIFY=1)
  elseif(visibility_stage MATCHES "queued")
    list(APPEND visibility_defines -DOVR_DIFFUSE_VISIBILITY_QUEUED=1)
  endif()
  add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/${visibility_stage}_comp.h
    COMMAND ${GLSLANG} -V --target-env vulkan1.3 ${visibility_defines} ${lite_vk_vulkan_source}/shaders/${visibility_source} -o ${CMAKE_CURRENT_BINARY_DIR}/${visibility_stage}_comp.spv
    COMMAND ${SPIRV_VAL} --target-env vulkan1.3 ${CMAKE_CURRENT_BINARY_DIR}/${visibility_stage}_comp.spv
    COMMAND ${EMBED_SPIRV} ${CMAKE_CURRENT_BINARY_DIR}/${visibility_stage}_comp.spv ${CMAKE_CURRENT_BINARY_DIR}/${visibility_stage}_comp.h ${visibility_stage}_comp --configuration=$<CONFIG>
    DEPENDS ${traversal_dependencies} ${lite_vk_vulkan_source}/shaders/${visibility_source} ${lite_vk_vulkan_source}/shaders/diffuse_visibility_reuse.glsl ${lite_vk_vulkan_source}/shaders/diffuse_connectivity_map.glsl ${lite_vk_source}/tools/embed_spirv.py ${shader_compile_tools} VERBATIM)
  list(APPEND mesh_headers ${CMAKE_CURRENT_BINARY_DIR}/${visibility_stage}_comp.h)
endforeach()
add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/diffuse_receiver_vert.h
  COMMAND ${GLSLANG} -V --target-env vulkan1.3 -DOVR_DIFFUSE_RECEIVER_CACHE=1 ${lite_vk_vulkan_source}/shaders/mesh.vert -o ${CMAKE_CURRENT_BINARY_DIR}/diffuse_receiver_vert.spv
  COMMAND ${SPIRV_VAL} --target-env vulkan1.3 ${CMAKE_CURRENT_BINARY_DIR}/diffuse_receiver_vert.spv
  COMMAND ${EMBED_SPIRV} ${CMAKE_CURRENT_BINARY_DIR}/diffuse_receiver_vert.spv ${CMAKE_CURRENT_BINARY_DIR}/diffuse_receiver_vert.h diffuse_receiver_vert --configuration=$<CONFIG>
  DEPENDS ${lite_vk_vulkan_source}/shaders/mesh.vert ${surface_identity_dependencies} ${lite_vk_source}/tools/embed_spirv.py ${shader_compile_tools} VERBATIM)
add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/diffuse_receiver_update_comp.h
  COMMAND ${GLSLANG} -V --target-env vulkan1.3 ${lite_vk_vulkan_source}/shaders/diffuse_receiver_update.comp -o ${CMAKE_CURRENT_BINARY_DIR}/diffuse_receiver_update_comp.spv
  COMMAND ${SPIRV_VAL} --target-env vulkan1.3 ${CMAKE_CURRENT_BINARY_DIR}/diffuse_receiver_update_comp.spv
  COMMAND ${EMBED_SPIRV} ${CMAKE_CURRENT_BINARY_DIR}/diffuse_receiver_update_comp.spv ${CMAKE_CURRENT_BINARY_DIR}/diffuse_receiver_update_comp.h diffuse_receiver_update_comp --configuration=$<CONFIG>
  DEPENDS ${traversal_dependencies} ${lite_vk_vulkan_source}/shaders/diffuse_receiver_cache.glsl ${lite_vk_vulkan_source}/shaders/diffuse_receiver_update.comp ${lite_vk_source}/tools/embed_spirv.py ${shader_compile_tools} VERBATIM)
list(APPEND mesh_headers ${CMAKE_CURRENT_BINARY_DIR}/diffuse_receiver_vert.h ${CMAKE_CURRENT_BINARY_DIR}/diffuse_receiver_update_comp.h)
add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/diffuse_receiver_update_pages_comp.h
  COMMAND ${GLSLANG} -V --target-env vulkan1.3 -DOVR_DIFFUSE_RECEIVER_PAGES=1 ${lite_vk_vulkan_source}/shaders/diffuse_receiver_update.comp -o ${CMAKE_CURRENT_BINARY_DIR}/diffuse_receiver_update_pages_comp.spv
  COMMAND ${SPIRV_VAL} --target-env vulkan1.3 ${CMAKE_CURRENT_BINARY_DIR}/diffuse_receiver_update_pages_comp.spv
  COMMAND ${EMBED_SPIRV} ${CMAKE_CURRENT_BINARY_DIR}/diffuse_receiver_update_pages_comp.spv ${CMAKE_CURRENT_BINARY_DIR}/diffuse_receiver_update_pages_comp.h diffuse_receiver_update_pages_comp --configuration=$<CONFIG>
  DEPENDS ${traversal_dependencies} ${lite_vk_vulkan_source}/shaders/diffuse_receiver_cache.glsl ${lite_vk_vulkan_source}/shaders/diffuse_receiver_pages.glsl ${lite_vk_vulkan_source}/shaders/diffuse_receiver_update.comp ${lite_vk_source}/tools/embed_spirv.py ${shader_compile_tools} VERBATIM)
list(APPEND mesh_headers ${CMAKE_CURRENT_BINARY_DIR}/diffuse_receiver_update_pages_comp.h)
add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/diffuse_receiver_resolve_comp.h
  COMMAND ${GLSLANG} -V --target-env vulkan1.3 ${lite_vk_vulkan_source}/shaders/diffuse_receiver_resolve.comp -o ${CMAKE_CURRENT_BINARY_DIR}/diffuse_receiver_resolve_comp.spv
  COMMAND ${SPIRV_VAL} --target-env vulkan1.3 ${CMAKE_CURRENT_BINARY_DIR}/diffuse_receiver_resolve_comp.spv
  COMMAND ${EMBED_SPIRV} ${CMAKE_CURRENT_BINARY_DIR}/diffuse_receiver_resolve_comp.spv ${CMAKE_CURRENT_BINARY_DIR}/diffuse_receiver_resolve_comp.h diffuse_receiver_resolve_comp --configuration=$<CONFIG>
  DEPENDS ${traversal_dependencies} ${lite_vk_vulkan_source}/shaders/diffuse_receiver_cache.glsl ${lite_vk_vulkan_source}/shaders/diffuse_receiver_resolve.glsl ${lite_vk_vulkan_source}/shaders/diffuse_receiver_resolve.comp ${lite_vk_source}/tools/embed_spirv.py ${shader_compile_tools} VERBATIM)
list(APPEND mesh_headers ${CMAKE_CURRENT_BINARY_DIR}/diffuse_receiver_resolve_comp.h)
# The default producer has no transport descriptor. Compile the optional
# transport layout separately; specialization alone cannot remove a statically
# referenced storage binding from Vulkan's pipeline-layout requirements.
# Fix execution stages at build time so the driver only compiles their live
# producer code. Keep the original fused shader as an independent parity oracle.
set(diffuse_producer_stages schedule trace source integrate fused)
foreach(producer diffuse_irradiance diffuse_transport)
  foreach(stage IN LISTS diffuse_producer_stages)
    set(producer_defines)
    set(producer_dependencies)
    if(producer STREQUAL "diffuse_transport")
      list(APPEND producer_defines -DOVR_DIFFUSE_TRANSPORT=1)
      list(APPEND producer_dependencies ${lite_vk_vulkan_source}/shaders/diffuse_transport.glsl)
    endif()
    if(NOT stage STREQUAL "fused")
      list(FIND diffuse_producer_stages ${stage} producer_execution)
      list(APPEND producer_defines -Os -DOVR_DIFFUSE_FIXED_EXECUTION=${producer_execution}u)
    endif()
    if(stage STREQUAL "trace" OR stage STREQUAL "source")
      list(APPEND producer_defines -DOVR_DIFFUSE_RAY_STAGE=1)
    endif()
    set(producer_name ${producer}_${stage}_comp)
    add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/${producer_name}.h
      COMMAND ${GLSLANG} -V --target-env vulkan1.3 ${producer_defines} ${lite_vk_vulkan_source}/shaders/diffuse_irradiance_update.comp -o ${CMAKE_CURRENT_BINARY_DIR}/${producer_name}.spv
      COMMAND ${SPIRV_VAL} --target-env vulkan1.3 ${CMAKE_CURRENT_BINARY_DIR}/${producer_name}.spv
      COMMAND ${EMBED_SPIRV} ${CMAKE_CURRENT_BINARY_DIR}/${producer_name}.spv ${CMAKE_CURRENT_BINARY_DIR}/${producer_name}.h ${producer_name} --configuration=$<CONFIG>
      DEPENDS ${traversal_dependencies} ${producer_dependencies} ${lite_vk_vulkan_source}/shaders/diffuse_irradiance_update.comp ${lite_vk_vulkan_source}/shaders/diffuse_source_lights.glsl ${lite_vk_vulkan_source}/shaders/diffuse_source_surface.glsl ${lite_vk_vulkan_source}/shaders/software_bounds.glsl ${lite_vk_vulkan_source}/shaders/diffuse_dependencies.glsl ${lite_vk_vulkan_source}/shaders/lighting.glsl ${lite_vk_source}/tools/embed_spirv.py ${shader_compile_tools} VERBATIM)
    list(APPEND mesh_headers ${CMAKE_CURRENT_BINARY_DIR}/${producer_name}.h)
  endforeach()
endforeach()
foreach(stage frag_surface_visibility_prepared_profile frag_surface_visibility_prepared_reuse_profile surface_visibility_evaluate_prepared_profile surface_visibility_evaluate_prepared_reuse_profile)
  set(shader_defines -DOVR_SURFACE_MATERIAL_READ=1 -DOVR_ENVIRONMENT_TRAVERSAL_PROFILE=1)
  if(stage MATCHES "^frag")
    set(source_shader ${lite_vk_vulkan_source}/shaders/mesh.frag)
    list(APPEND shader_defines -DOVR_SURFACE_RESOLVE=1 -DOVR_SURFACE_VISIBILITY_CAPTURE=1 -DOVR_ENVIRONMENT_TRAVERSAL_STAGE=0)
  else()
    set(source_shader ${lite_vk_vulkan_source}/shaders/surface_visibility_evaluate.comp)
    list(APPEND shader_defines -DOVR_SURFACE_COMPUTE=1 -DOVR_ENVIRONMENT_TRAVERSAL_STAGE=1)
  endif()
  if(stage MATCHES "reuse")
    list(APPEND shader_defines -DOVR_ENVIRONMENT_RESULT_REUSE=1)
  endif()
  list(APPEND mesh_headers ${CMAKE_CURRENT_BINARY_DIR}/${stage}.h)
  add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/${stage}.h
    COMMAND ${GLSLANG} -V --target-env vulkan1.3 ${shader_defines} ${source_shader} -o ${CMAKE_CURRENT_BINARY_DIR}/${stage}.spv
    COMMAND ${SPIRV_VAL} --target-env vulkan1.3 ${CMAKE_CURRENT_BINARY_DIR}/${stage}.spv
    COMMAND ${EMBED_SPIRV} ${CMAKE_CURRENT_BINARY_DIR}/${stage}.spv ${CMAKE_CURRENT_BINARY_DIR}/${stage}.h ${stage} --configuration=$<CONFIG>
    WORKING_DIRECTORY ${lite_vk_vulkan_source}
    DEPENDS ${traversal_dependencies} ${source_shader} ${lite_vk_source}/tools/embed_spirv.py ${shader_compile_tools} VERBATIM)
endforeach()
foreach(stage frag_surface_visibility_prepared_reuse frag_classify_prepared_reuse frag_resolve_direct_raster frag_resolve_queued_prepared_direct_raster frag_resolve_direct_raster_capture frag_resolve_queued_prepared_direct_raster_capture frag_resolve_direct_capture frag_resolve_queued_prepared_direct_capture frag_resolve_direct_read frag_resolve_queued_prepared_direct_read frag_resolve_direct frag_resolve_queued_prepared_direct vert frag frag_msaa frag_ray frag_ray_msaa frag_resolve frag_resolve_ray frag_resolve_visibility frag_resolve_visibility_ray frag_surface_visibility frag_surface_visibility_ray frag_resolve_queued frag_classify frag_material_prepare frag_surface_visibility_prepared frag_surface_visibility_prepared_ray frag_classify_prepared frag_resolve_queued_prepared frag_surface_visibility_prepared_temporal_ray)
  set(source_stage ${stage})
  set(shader_defines)
  if(stage STREQUAL "frag_msaa")
    set(source_stage frag)
    set(shader_defines -DOVR_VISIBILITY_MSAA=1)
  endif()
  if(stage MATCHES "frag_ray")
    set(source_stage frag)
    list(APPEND shader_defines -DOVR_FIELD_RAY_QUERY=1)
    if(stage STREQUAL "frag_ray_msaa")
      list(APPEND shader_defines -DOVR_VISIBILITY_MSAA=1)
    endif()
  endif()
  if(stage MATCHES "frag_resolve")
    set(source_stage frag)
    list(APPEND shader_defines -DOVR_SURFACE_RESOLVE=1)
    if(stage MATCHES "ray$")
      list(APPEND shader_defines -DOVR_FIELD_RAY_QUERY=1)
    endif()
  endif()
  if(stage MATCHES "_direct($|_capture)")
    list(APPEND shader_defines -DOVR_DIRECT_LIGHT_SAMPLING=1)
  endif()
  if(stage MATCHES "_direct_raster")
    list(APPEND shader_defines -DOVR_DIRECT_LIGHT_RASTER_SAMPLING=1)
  endif()
  if(stage MATCHES "_direct(_raster)?_capture$")
    list(APPEND shader_defines -DOVR_DIRECT_LIGHT_CAPTURE=1)
  endif()
  if(stage MATCHES "_direct_read$")
    list(APPEND shader_defines -DOVR_DIRECT_LIGHT_READ=1)
  endif()
  if(stage MATCHES "frag_resolve_visibility")
    list(APPEND shader_defines -DOVR_SURFACE_VISIBILITY_RECONSTRUCT=1)
  endif()
  if(stage MATCHES "frag_resolve_queued")
    list(APPEND shader_defines -DOVR_SURFACE_VISIBILITY_QUEUED_RESOLVE=1)
  endif()
  if(stage MATCHES "frag_classify")
    set(source_stage frag)
    list(APPEND shader_defines -DOVR_SURFACE_RESOLVE=1 -DOVR_SURFACE_VISIBILITY_CLASSIFY=1)
  endif()
  if(stage MATCHES "frag_surface_visibility")
    set(source_stage frag)
    list(APPEND shader_defines -DOVR_SURFACE_RESOLVE=1 -DOVR_SURFACE_VISIBILITY_CAPTURE=1)
    if(stage MATCHES "ray$")
      list(APPEND shader_defines -DOVR_FIELD_RAY_QUERY=1)
    endif()
  endif()
  if(stage MATCHES "temporal")
    list(APPEND shader_defines -DOVR_SURFACE_TEMPORAL=1)
  endif()
  if(stage MATCHES "reuse")
    list(APPEND shader_defines -DOVR_ENVIRONMENT_RESULT_REUSE=1)
  endif()
  if(stage MATCHES "prepared")
    list(APPEND shader_defines -DOVR_SURFACE_MATERIAL_READ=1)
  endif()
  if(stage STREQUAL "frag_material_prepare")
    set(source_stage frag)
    list(APPEND shader_defines -DOVR_SURFACE_RESOLVE=1 -DOVR_SURFACE_MATERIAL_CAPTURE=1)
  endif()
  if(stage MATCHES "temporal")
    set(history_dependencies ${lite_vk_vulkan_source}/shaders/surface_history.glsl)
  else()
    set(history_dependencies)
  endif()
  list(APPEND mesh_headers ${CMAKE_CURRENT_BINARY_DIR}/${stage}.h)
  add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/${stage}.h
    COMMAND ${GLSLANG} -V --target-env vulkan1.3 ${shader_defines} ${lite_vk_vulkan_source}/shaders/mesh.${source_stage} -o ${CMAKE_CURRENT_BINARY_DIR}/${stage}.spv
    COMMAND ${SPIRV_VAL} --target-env vulkan1.3 ${CMAKE_CURRENT_BINARY_DIR}/${stage}.spv
    COMMAND ${EMBED_SPIRV} ${CMAKE_CURRENT_BINARY_DIR}/${stage}.spv ${CMAKE_CURRENT_BINARY_DIR}/${stage}.h ${stage} --configuration=$<CONFIG>
    DEPENDS ${history_dependencies} ${lite_vk_source}/src/shaders/light_shadow.h ${lite_vk_source}/src/shaders/area_shadow.h ${lite_vk_source}/include/ovr/detail/shadow_metadata.h ${lite_vk_source}/src/shaders/area_light.h ${lite_vk_source}/src/shaders/diffuse_light.h ${lite_vk_source}/src/shaders/layer_weight.h ${lite_vk_source}/src/shaders/lighting_lut.h ${lite_vk_source}/include/ovr/detail/lighting_table_layout.h ${lite_vk_source}/src/shaders/cluster.h ${lite_vk_source}/src/shaders/pbr.h ${lite_vk_source}/src/shaders/layer_weight.h ${lite_vk_source}/src/shaders/environment.h ${lite_vk_source}/src/shaders/environment_lobes.h ${lite_vk_source}/include/ovr/detail/environment_filter.h ${lite_vk_source}/include/ovr/detail/irradiance_interpolation.h ${lite_vk_source}/src/shaders/environment_sampling_layout.h ${lite_vk_vulkan_source}/shaders/environment_sampling.glsl ${lite_vk_vulkan_source}/shaders/environment_field.glsl ${lite_vk_vulkan_source}/shaders/lighting.glsl ${lite_vk_vulkan_source}/shaders/cluster_list.glsl ${lite_vk_vulkan_source}/shaders/minimal_diffuse.glsl ${lite_vk_vulkan_source}/shaders/photometric_light.glsl ${lite_vk_vulkan_source}/shaders/far_field_light.glsl ${lite_vk_source}/src/shaders/photometry.h ${lite_vk_vulkan_source}/shaders/opacity.glsl ${lite_vk_vulkan_source}/shaders/environment_visibility.glsl ${lite_vk_vulkan_source}/shaders/probe_reflection.glsl ${lite_vk_vulkan_source}/shaders/material_fresnel.glsl ${lite_vk_vulkan_source}/shaders/screen_specular_occlusion.glsl ${lite_vk_vulkan_source}/shaders/area_specular_ratio.glsl ${lite_vk_vulkan_source}/shaders/mesh.${source_stage} ${lite_vk_source}/tools/embed_spirv.py ${shader_compile_tools} VERBATIM)
  if(source_stage STREQUAL "frag")
    add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/${stage}.h APPEND
      DEPENDS ${common_material_dependencies})
  endif()
  add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/${stage}.h APPEND
    DEPENDS ${surface_identity_dependencies})
  if(stage MATCHES "_direct")
    add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/${stage}.h APPEND
      DEPENDS ${lite_vk_vulkan_source}/shaders/direct_light_sampling.glsl ${lite_vk_vulkan_source}/shaders/direct_light_raster.glsl ${lite_vk_vulkan_source}/shaders/direct_light_random.glsl ${lite_vk_vulkan_source}/shaders/direct_light_signals.glsl ${lite_vk_vulkan_source}/shaders/ray_visibility.glsl)
  endif()
  if(stage MATCHES "ray")
    add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/${stage}.h APPEND
      DEPENDS ${lite_vk_vulkan_source}/shaders/environment_ray_query.glsl ${lite_vk_vulkan_source}/shaders/ray_visibility.glsl)
  endif()
  if(stage MATCHES "frag_resolve|frag_surface_visibility|frag_classify|frag_material_prepare")
    add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/${stage}.h APPEND
      DEPENDS ${lite_vk_vulkan_source}/shaders/surface_reconstruct.glsl ${lite_vk_vulkan_source}/shaders/surface_material.glsl ${lite_vk_vulkan_source}/shaders/surface_visibility_work.glsl ${lite_vk_vulkan_source}/shaders/surface_visibility.glsl ${lite_vk_vulkan_source}/shaders/surface_result_reuse.glsl)
  endif()
  if(source_stage STREQUAL "frag")
    ovr_compile_filterable(${stage} ${lite_vk_vulkan_source}/shaders/mesh.frag ${shader_defines})
  endif()
  if(source_stage STREQUAL "frag" AND NOT shader_defines MATCHES "CAPTURE|CLASSIFY")
    ovr_compile_hdr(${stage} ${lite_vk_vulkan_source}/shaders/mesh.frag ${shader_defines})
    if(stage MATCHES "^frag_resolve")
      ovr_compile_hdr(${stage}_reflection ${lite_vk_vulkan_source}/shaders/mesh.frag ${shader_defines} -DOVR_REFLECTION_GUIDES=1)
    endif()
  endif()
endforeach()
foreach(stage surface_visibility_evaluate_prepared_reuse surface_visibility_dispatch surface_visibility_evaluate surface_visibility_evaluate_ray surface_visibility_evaluate_prepared surface_visibility_evaluate_prepared_ray surface_visibility_evaluate_prepared_temporal_ray)
  set(source_stage ${stage})
  set(shader_defines)
  if(stage MATCHES "_ray$")
    set(source_stage surface_visibility_evaluate)
    list(APPEND shader_defines -DOVR_FIELD_RAY_QUERY=1)
  endif()
  if(stage MATCHES "temporal")
    list(APPEND shader_defines -DOVR_SURFACE_TEMPORAL=1)
  endif()
  if(stage MATCHES "reuse")
    list(APPEND shader_defines -DOVR_ENVIRONMENT_RESULT_REUSE=1)
  endif()
  if(stage MATCHES "prepared")
    set(source_stage surface_visibility_evaluate)
    list(APPEND shader_defines -DOVR_SURFACE_MATERIAL_READ=1 -DOVR_SURFACE_COMPUTE=1)
  endif()
  if(stage MATCHES "temporal")
    set(history_dependencies ${lite_vk_vulkan_source}/shaders/surface_history.glsl)
  else()
    set(history_dependencies)
  endif()
  list(APPEND mesh_headers ${CMAKE_CURRENT_BINARY_DIR}/${stage}.h)
  add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/${stage}.h
    COMMAND ${GLSLANG} -V --target-env vulkan1.3 ${shader_defines} ${lite_vk_vulkan_source}/shaders/${source_stage}.comp -o ${CMAKE_CURRENT_BINARY_DIR}/${stage}.spv
    COMMAND ${SPIRV_VAL} --target-env vulkan1.3 ${CMAKE_CURRENT_BINARY_DIR}/${stage}.spv
    COMMAND ${EMBED_SPIRV} ${CMAKE_CURRENT_BINARY_DIR}/${stage}.spv ${CMAKE_CURRENT_BINARY_DIR}/${stage}.h ${stage} --configuration=$<CONFIG>
    WORKING_DIRECTORY ${lite_vk_vulkan_source}
    DEPENDS ${surface_identity_dependencies} ${lite_vk_vulkan_source}/shaders/surface_result_reuse.glsl ${history_dependencies} ${lite_vk_vulkan_source}/shaders/${source_stage}.comp ${lite_vk_vulkan_source}/shaders/surface_visibility_work.glsl ${lite_vk_vulkan_source}/shaders/surface_material.glsl ${lite_vk_vulkan_source}/shaders/surface_reconstruct.glsl ${lite_vk_vulkan_source}/shaders/environment_visibility.glsl ${lite_vk_vulkan_source}/shaders/environment_field.glsl ${lite_vk_vulkan_source}/shaders/environment_sampling.glsl ${lite_vk_vulkan_source}/shaders/environment_ray_query.glsl ${lite_vk_vulkan_source}/shaders/ray_visibility.glsl ${lite_vk_vulkan_source}/shaders/lighting.glsl
      ${lite_vk_source}/src/shaders/environment.h ${lite_vk_source}/src/shaders/pbr.h ${lite_vk_source}/src/shaders/layer_weight.h ${lite_vk_source}/src/shaders/environment_sampling_layout.h ${lite_vk_source}/include/ovr/detail/environment_filter.h ${lite_vk_source}/include/ovr/detail/irradiance_interpolation.h ${lite_vk_source}/tools/embed_spirv.py ${shader_compile_tools} VERBATIM)
endforeach()
add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/shadow.h
  COMMAND ${GLSLANG} -V --target-env vulkan1.3 ${lite_vk_vulkan_source}/shaders/shadow.vert -o ${CMAKE_CURRENT_BINARY_DIR}/shadow.spv
  COMMAND ${SPIRV_VAL} --target-env vulkan1.3 ${CMAKE_CURRENT_BINARY_DIR}/shadow.spv
  COMMAND ${EMBED_SPIRV} ${CMAKE_CURRENT_BINARY_DIR}/shadow.spv ${CMAKE_CURRENT_BINARY_DIR}/shadow.h shadow --configuration=$<CONFIG>
  DEPENDS ${lite_vk_vulkan_source}/shaders/shadow.vert ${lite_vk_source}/tools/embed_spirv.py ${shader_compile_tools} VERBATIM)
foreach(shader visible_depth.comp edge_aa.comp shadow_range.comp edge_compact.comp reflection_classify.comp reflection_dispatch.comp reflection_trace.comp hdr_display.frag dome_background.frag software_scene_build.comp software_depth_query.comp software_depth_capture.vert software_depth_capture.frag capture_snapshot.comp capture_dependencies.comp shadow_seed.vert shadow_seed.frag capture_cull.comp capture_emit.comp capture.vert shadow_capture.vert capture.frag spatial_resolve.comp spatial_resolve_image.comp camera_compact.comp camera_compact_prefix.comp camera_compact_scatter.comp camera_cull.comp camera_occlusion_cull.comp camera_profile_cull.comp camera_occlusion_profile_cull.comp camera_seed_cull.comp camera_seed_profile_cull.comp camera_tree_cull.comp camera_tree_profile_cull.comp camera_tree_seed_cull.comp camera_tree_seed_profile_cull.comp camera_tree_occlusion_cull.comp camera_tree_occlusion_profile_cull.comp camera_lod_cull.comp camera_lod_profile_cull.comp camera_lod_seed_cull.comp camera_lod_seed_profile_cull.comp camera_lod_occlusion_cull.comp camera_lod_occlusion_profile_cull.comp camera_depth_reduce.comp camera_depth_reduce_msaa.comp surface_id_gpu_opaque.vert surface_id_opaque.vert surface_id_gpu.vert surface_history.comp surface_motion.comp surface_id.vert surface_id.frag surface_id_ao.vert surface_id_ao_gpu.vert surface_id_ao_opaque.vert surface_id_ao_gpu_opaque.vert surface_id_ao.frag material_resolve.vert environment_capture_changes.comp environment_occlusion.comp environment_source_depth.vert environment_sampling.comp environment_field.comp depth.vert visibility_receiver.frag visibility_bounds.comp shadow_tile_sat.comp shadow_tile_classify.comp shadow_reuse_prepare.comp visibility_reuse.comp visibility_tiles.comp visibility.comp visibility_msaa.comp visibility_profile.comp visibility_profile_msaa.comp visibility_ray.comp visibility_ray_msaa.comp visibility_software.comp visibility_software_msaa.comp visibility_software_profile.comp visibility_software_profile_msaa.comp clusters_sort.comp clusters_prefix.comp clusters_groups.comp clusters.comp ao.vert ao.frag ssao.comp ao_blur.comp shadow.frag)
  set(source_shader ${shader})
  set(shader_defines)
  set(shader_extra_dependencies)
  if(shader MATCHES "^camera_.*cull")
    list(APPEND shader_extra_dependencies ${lite_vk_vulkan_source}/shaders/camera_bounds.glsl ${lite_vk_vulkan_source}/shaders/camera_tree.glsl)
  endif()
  if(shader STREQUAL "software_depth_capture.frag")
    set(source_shader software_depth_query.comp)
    list(APPEND shader_defines -S frag -DOVR_SOFTWARE_DEPTH_FRAGMENT=1)
  endif()
  if(shader STREQUAL "spatial_resolve_image.comp")
    set(source_shader spatial_resolve.comp)
    list(APPEND shader_defines -DOVR_SPATIAL_IMAGE_OUTPUT=1)
  endif()
  if(shader STREQUAL "camera_depth_reduce_msaa.comp")
    set(source_shader camera_depth_reduce.comp)
    list(APPEND shader_defines -DOVR_CAMERA_DEPTH_MSAA=1)
  endif()
  if(shader MATCHES "^camera_.*cull[.]comp$")
    set(source_shader camera_cull.comp)
    if(shader MATCHES "occlusion")
      list(APPEND shader_defines -DOVR_CAMERA_OCCLUSION=1)
    endif()
    if(shader MATCHES "seed")
      list(APPEND shader_defines -DOVR_CAMERA_SEED_HISTORY=1)
    endif()
    if(shader MATCHES "tree|lod")
      list(APPEND shader_defines -DOVR_CAMERA_HIERARCHY=1)
    endif()
    if(shader MATCHES "lod")
      list(APPEND shader_defines -DOVR_CAMERA_LOD=1)
    endif()
    if(shader MATCHES "profile")
      list(APPEND shader_defines -DOVR_CAMERA_DIAGNOSTICS=1)
    endif()
  endif()

  if(shader MATCHES "^surface_id.*\\.vert$")
    set(source_shader surface_id.vert)
    if(shader MATCHES "_ao")
      list(APPEND shader_defines -DOVR_ID_AO=1)
    endif()
    if(shader MATCHES "gpu")
      list(APPEND shader_defines -DOVR_GPU_CAMERA_CULL=1)
    endif()
    if(shader MATCHES "opaque")
      list(APPEND shader_defines -DOVR_ID_OPAQUE=1)
    endif()
  endif()
  if(shader STREQUAL "surface_id_ao.frag")
    set(source_shader surface_id.frag)
    list(APPEND shader_defines -DOVR_ID_AO=1)
  endif()
  if(shader MATCHES "^visibility_(profile|msaa|ray|software|reuse|tiles)")
    set(source_shader visibility.comp)
    if(shader MATCHES "msaa")
      list(APPEND shader_defines -DOVR_VISIBILITY_MSAA=1)
    endif()
    if(shader MATCHES "profile")
      list(APPEND shader_defines -DOVR_PROFILE_AREA_SHADOWS=1)
    endif()
    if(shader MATCHES "reuse")
      list(APPEND shader_defines -DOVR_SHADOW_REUSE=1)
    endif()
    if(shader MATCHES "tiles")
      list(APPEND shader_defines -DOVR_SHADOW_TILE_REUSE=1)
    endif()
    if(shader MATCHES "ray")
      list(APPEND shader_defines -DOVR_AREA_SHADOW_RAY_QUERY=1)
    endif()
    if(shader MATCHES "software")
      list(APPEND shader_defines -DOVR_AREA_SHADOW_SOFTWARE=1)
    endif()
  endif()
  string(REPLACE "." "_" symbol ${shader})
  add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.h
    COMMAND ${GLSLANG} -V --target-env vulkan1.3 ${shader_defines} ${lite_vk_vulkan_source}/shaders/${source_shader} -o ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.spv
    COMMAND ${SPIRV_VAL} --target-env vulkan1.3 ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.spv
    COMMAND ${EMBED_SPIRV} ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.spv ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.h ${symbol} --configuration=$<CONFIG>
    DEPENDS ${shader_extra_dependencies} ${lite_vk_vulkan_source}/shaders/surface_instance.glsl ${lite_vk_vulkan_source}/shaders/surface_reconstruct.glsl ${lite_vk_source}/src/shaders/visibility_work.h ${lite_vk_source}/src/shaders/light_shadow.h ${lite_vk_source}/src/shaders/area_shadow.h ${lite_vk_source}/include/ovr/detail/shadow_metadata.h ${lite_vk_source}/src/shaders/area_light.h ${lite_vk_source}/src/shaders/diffuse_light.h ${lite_vk_source}/src/shaders/layer_weight.h ${lite_vk_source}/src/shaders/lighting_lut.h ${lite_vk_source}/include/ovr/detail/lighting_table_layout.h ${lite_vk_source}/src/shaders/cluster.h ${lite_vk_vulkan_source}/shaders/${source_shader} ${lite_vk_source}/src/shaders/environment_sampling_layout.h ${lite_vk_vulkan_source}/shaders/environment_sampling.glsl ${lite_vk_vulkan_source}/shaders/environment_field.glsl ${lite_vk_vulkan_source}/shaders/lighting.glsl ${lite_vk_vulkan_source}/shaders/ao_common.glsl ${lite_vk_vulkan_source}/shaders/opacity.glsl ${lite_vk_source}/tools/embed_spirv.py ${shader_compile_tools} VERBATIM)
  if(source_shader MATCHES "^(ao|capture|shadow|surface_id|visibility_receiver)[.]frag$")
    add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.h APPEND
      DEPENDS ${common_material_dependencies})
  endif()
  add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.h APPEND
    DEPENDS ${surface_identity_dependencies})
  if(shader MATCHES "^reflection_")
    add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.h APPEND
      DEPENDS ${lite_vk_vulkan_source}/shaders/reflection_resources.glsl ${lite_vk_vulkan_source}/shaders/reflection_layout.glsl)
  endif()
  if(shader STREQUAL "surface_history.comp")
    add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.h APPEND
      DEPENDS ${lite_vk_vulkan_source}/shaders/surface_history.glsl ${lite_vk_vulkan_source}/shaders/surface_material.glsl ${lite_vk_vulkan_source}/shaders/surface_visibility_work.glsl)
  endif()
  if(shader STREQUAL "surface_motion.comp")
    add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.h APPEND
      DEPENDS ${lite_vk_vulkan_source}/shaders/surface_motion_reconstruct.glsl)
  endif()
  if(source_shader STREQUAL "camera_cull.comp")
    add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.h APPEND
      DEPENDS ${lite_vk_vulkan_source}/shaders/camera_bounds.glsl ${lite_vk_vulkan_source}/shaders/camera_lod.glsl ${lite_vk_vulkan_source}/shaders/camera_depth_test.glsl)
    # Keep legacy shaders unchanged on devices without the optional ninth
    # storage binding. Classified variants are instantiated only on demand.
    add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/${symbol}_classes.h
      COMMAND ${GLSLANG} -V --target-env vulkan1.3 ${shader_defines} -DOVR_CAMERA_GPU_CLASSES=1
        ${lite_vk_vulkan_source}/shaders/camera_cull.comp -o ${CMAKE_CURRENT_BINARY_DIR}/${symbol}_classes.spv
      COMMAND ${SPIRV_VAL} --target-env vulkan1.3 ${CMAKE_CURRENT_BINARY_DIR}/${symbol}_classes.spv
      COMMAND ${EMBED_SPIRV} ${CMAKE_CURRENT_BINARY_DIR}/${symbol}_classes.spv
        ${CMAKE_CURRENT_BINARY_DIR}/${symbol}_classes.h ${symbol}_classes --configuration=$<CONFIG>
      DEPENDS ${lite_vk_vulkan_source}/shaders/camera_cull.comp ${lite_vk_vulkan_source}/shaders/camera_bounds.glsl ${lite_vk_vulkan_source}/shaders/camera_tree.glsl ${lite_vk_vulkan_source}/shaders/camera_lod.glsl ${lite_vk_vulkan_source}/shaders/camera_depth_test.glsl
        ${lite_vk_vulkan_source}/shaders/scene/raster_transform_class.glsl ${lite_vk_source}/tools/embed_spirv.py ${shader_compile_tools} VERBATIM)
    list(APPEND ao_headers ${CMAKE_CURRENT_BINARY_DIR}/${symbol}_classes.h)
  endif()
  if(shader MATCHES "^reflection_.*[.]comp$")
    add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.h APPEND
      DEPENDS ${lite_vk_vulkan_source}/shaders/reflection_buffer.glsl ${lite_vk_vulkan_source}/shaders/reflection_layout.glsl ${lite_vk_vulkan_source}/shaders/reflection_resources.glsl)
  endif()
  if(shader STREQUAL "reflection_trace.comp")
    add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.h APPEND
      DEPENDS ${lite_vk_source}/src/shaders/sampling/ggx_visible.glsl ${lite_vk_vulkan_source}/shaders/reflection_buffer.glsl)
  endif()
  if(shader MATCHES "^capture_(snapshot|dependencies|cull|emit)[.]comp$")
    add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.h APPEND
      DEPENDS ${lite_vk_vulkan_source}/shaders/capture_input.glsl ${lite_vk_vulkan_source}/shaders/capture_state.glsl)
  elseif(shader STREQUAL "capture.vert" OR shader STREQUAL "shadow_capture.vert")
    add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.h APPEND
      DEPENDS ${lite_vk_vulkan_source}/shaders/capture_input.glsl ${lite_vk_vulkan_source}/shaders/capture_vertex.glsl)
  endif()
  if(source_shader STREQUAL "visibility.comp")
    add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.h APPEND
      DEPENDS ${lite_vk_vulkan_source}/shaders/shadow_sample_profile.glsl ${lite_vk_vulkan_source}/shaders/area_shadow_ray.glsl ${lite_vk_vulkan_source}/shaders/ray_visibility.glsl
        ${lite_vk_vulkan_source}/shaders/software_visibility.glsl ${lite_vk_vulkan_source}/shaders/software_intersection.glsl ${lite_vk_vulkan_source}/shaders/software_scene.glsl
        ${lite_vk_source}/src/shaders/emitter_sampling.h)
  endif()
  if(shader STREQUAL "software_scene_build.comp")
    add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.h APPEND
      DEPENDS ${lite_vk_vulkan_source}/shaders/software_scene.glsl ${lite_vk_vulkan_source}/shaders/software_bounds.glsl)
  endif()
  if(shader STREQUAL "software_depth_query.comp" OR shader STREQUAL "software_depth_capture.frag")
    add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.h APPEND
      DEPENDS ${lite_vk_vulkan_source}/shaders/software_scene.glsl)
  endif()
  if(shader STREQUAL "software_depth_query.comp")
    add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.h APPEND
      DEPENDS ${lite_vk_vulkan_source}/shaders/sparse_udim.glsl)
  endif()
  if(shader STREQUAL "visibility_reuse.comp" OR shader STREQUAL "shadow_reuse_prepare.comp")
    add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.h APPEND
      DEPENDS ${lite_vk_vulkan_source}/shaders/shadow_reuse.glsl ${lite_vk_source}/src/shaders/shadow_reuse_layout.h ${lite_vk_source}/include/ovr/detail/shadow_metadata.h)
  endif()
  if(shader MATCHES "shadow_tile|visibility_tiles")
    add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.h APPEND
      DEPENDS ${lite_vk_vulkan_source}/shaders/shadow_tile_trace.glsl ${lite_vk_source}/src/shaders/shadow_tile_layout.h)
  endif()
  list(APPEND ao_headers ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.h)
endforeach()
foreach(batch_variant visibility_software_batch visibility_software_batch_profile)
  set(batch_defines)
  if(batch_variant MATCHES "profile$")
    list(APPEND batch_defines -DOVR_PROFILE_AREA_SHADOWS=1)
  endif()
  add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/${batch_variant}_comp.h
    COMMAND ${GLSLANG} -V --target-env vulkan1.3 ${batch_defines} ${lite_vk_vulkan_source}/shaders/visibility_software_batch.comp -o ${CMAKE_CURRENT_BINARY_DIR}/${batch_variant}_comp.spv
    COMMAND ${SPIRV_VAL} --target-env vulkan1.3 ${CMAKE_CURRENT_BINARY_DIR}/${batch_variant}_comp.spv
    COMMAND ${EMBED_SPIRV} ${CMAKE_CURRENT_BINARY_DIR}/${batch_variant}_comp.spv ${CMAKE_CURRENT_BINARY_DIR}/${batch_variant}_comp.h ${batch_variant}_comp --configuration=$<CONFIG>
    DEPENDS ${lite_vk_vulkan_source}/shaders/visibility_software_batch.comp ${lite_vk_vulkan_source}/shaders/area_shadow_ray.glsl ${lite_vk_vulkan_source}/shaders/shadow_sample_profile.glsl ${lite_vk_vulkan_source}/shaders/software_visibility.glsl ${lite_vk_vulkan_source}/shaders/software_intersection.glsl ${lite_vk_vulkan_source}/shaders/software_scene.glsl
      ${lite_vk_source}/src/shaders/cluster.h ${lite_vk_source}/src/shaders/emitter_sampling.h ${lite_vk_source}/src/shaders/visibility_work.h
      ${lite_vk_source}/include/ovr/detail/lighting_table_layout.h ${lite_vk_source}/tools/embed_spirv.py ${shader_compile_tools} VERBATIM)
  list(APPEND ao_headers ${CMAKE_CURRENT_BINARY_DIR}/${batch_variant}_comp.h)
endforeach()
add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/surface_receiver_comp.h
  COMMAND ${GLSLANG} -V --target-env vulkan1.3 ${lite_vk_vulkan_source}/shaders/surface_receiver.comp -o ${CMAKE_CURRENT_BINARY_DIR}/surface_receiver_comp.spv
  COMMAND ${SPIRV_VAL} --target-env vulkan1.3 ${CMAKE_CURRENT_BINARY_DIR}/surface_receiver_comp.spv
  COMMAND ${EMBED_SPIRV} ${CMAKE_CURRENT_BINARY_DIR}/surface_receiver_comp.spv ${CMAKE_CURRENT_BINARY_DIR}/surface_receiver_comp.h surface_receiver_comp --configuration=$<CONFIG>
  DEPENDS ${surface_identity_dependencies} ${lite_vk_vulkan_source}/shaders/surface_receiver.comp ${lite_vk_vulkan_source}/shaders/surface_reconstruct.glsl ${lite_vk_vulkan_source}/shaders/lighting.glsl ${lite_vk_source}/tools/embed_spirv.py ${shader_compile_tools} VERBATIM)
list(APPEND ao_headers ${CMAKE_CURRENT_BINARY_DIR}/surface_receiver_comp.h)
foreach(surface_stage surface_receiver_msaa surface_identity_resolve)
  add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/${surface_stage}_frag.h
    COMMAND ${GLSLANG} -V --target-env vulkan1.3 ${lite_vk_vulkan_source}/shaders/${surface_stage}.frag -o ${CMAKE_CURRENT_BINARY_DIR}/${surface_stage}_frag.spv
    COMMAND ${SPIRV_VAL} --target-env vulkan1.3 ${CMAKE_CURRENT_BINARY_DIR}/${surface_stage}_frag.spv
    COMMAND ${EMBED_SPIRV} ${CMAKE_CURRENT_BINARY_DIR}/${surface_stage}_frag.spv ${CMAKE_CURRENT_BINARY_DIR}/${surface_stage}_frag.h ${surface_stage}_frag --configuration=$<CONFIG>
    DEPENDS ${surface_identity_dependencies} ${lite_vk_vulkan_source}/shaders/${surface_stage}.frag ${lite_vk_vulkan_source}/shaders/surface_reconstruct.glsl ${lite_vk_vulkan_source}/shaders/surface_instance.glsl ${lite_vk_vulkan_source}/shaders/lighting.glsl
      ${lite_vk_source}/tools/embed_spirv.py ${shader_compile_tools} VERBATIM)
  list(APPEND ao_headers ${CMAKE_CURRENT_BINARY_DIR}/${surface_stage}_frag.h)
endforeach()
add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/adaptive_shading_comp.h
  COMMAND ${GLSLANG} -V --target-env vulkan1.3 ${lite_vk_vulkan_source}/shaders/adaptive_shading.comp -o ${CMAKE_CURRENT_BINARY_DIR}/adaptive_shading_comp.spv
  COMMAND ${SPIRV_VAL} --target-env vulkan1.3 ${CMAKE_CURRENT_BINARY_DIR}/adaptive_shading_comp.spv
  COMMAND ${EMBED_SPIRV} ${CMAKE_CURRENT_BINARY_DIR}/adaptive_shading_comp.spv ${CMAKE_CURRENT_BINARY_DIR}/adaptive_shading_comp.h adaptive_shading_comp --configuration=$<CONFIG>
  DEPENDS ${surface_identity_dependencies} ${lite_vk_vulkan_source}/shaders/adaptive_shading.comp ${lite_vk_vulkan_source}/shaders/surface_reconstruct.glsl ${lite_vk_source}/include/ovr/detail/lighting_table_layout.h ${lite_vk_source}/tools/embed_spirv.py ${shader_compile_tools} VERBATIM)
list(APPEND ao_headers ${CMAKE_CURRENT_BINARY_DIR}/adaptive_shading_comp.h)
add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/adaptive_shading_dispatch_comp.h
  COMMAND ${GLSLANG} -V --target-env vulkan1.3 ${lite_vk_vulkan_source}/shaders/adaptive_shading_dispatch.comp -o ${CMAKE_CURRENT_BINARY_DIR}/adaptive_shading_dispatch_comp.spv
  COMMAND ${SPIRV_VAL} --target-env vulkan1.3 ${CMAKE_CURRENT_BINARY_DIR}/adaptive_shading_dispatch_comp.spv
  COMMAND ${EMBED_SPIRV} ${CMAKE_CURRENT_BINARY_DIR}/adaptive_shading_dispatch_comp.spv ${CMAKE_CURRENT_BINARY_DIR}/adaptive_shading_dispatch_comp.h adaptive_shading_dispatch_comp --configuration=$<CONFIG>
  DEPENDS ${lite_vk_vulkan_source}/shaders/adaptive_shading_dispatch.comp ${lite_vk_source}/tools/embed_spirv.py ${shader_compile_tools} VERBATIM)
list(APPEND ao_headers ${CMAKE_CURRENT_BINARY_DIR}/adaptive_shading_dispatch_comp.h)
foreach(stage adaptive_resolve_comp adaptive_resolve_probes_comp adaptive_resolve_radiance_comp)
  set(shader_defines -DOVR_SURFACE_COMPUTE=1 -DOVR_SURFACE_RESOLVE=1)
  if(stage MATCHES "probes|radiance")
    list(APPEND shader_defines -DOVR_ENVIRONMENT_PROBES=1)
  endif()
  if(stage MATCHES "radiance")
    list(APPEND shader_defines -DOVR_ENVIRONMENT_PROBE_RADIANCE=1)
  endif()
  list(APPEND mesh_headers ${CMAKE_CURRENT_BINARY_DIR}/${stage}.h)
  add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/${stage}.h
    COMMAND ${GLSLANG} -V --target-env vulkan1.3 -S comp ${shader_defines} ${lite_vk_vulkan_source}/shaders/mesh.frag -o ${CMAKE_CURRENT_BINARY_DIR}/${stage}.spv
    COMMAND ${SPIRV_VAL} --target-env vulkan1.3 ${CMAKE_CURRENT_BINARY_DIR}/${stage}.spv
    COMMAND ${EMBED_SPIRV} ${CMAKE_CURRENT_BINARY_DIR}/${stage}.spv ${CMAKE_CURRENT_BINARY_DIR}/${stage}.h ${stage} --configuration=$<CONFIG>
    DEPENDS ${traversal_dependencies} ${lite_vk_source}/src/shaders/diffuse_light.h ${lite_vk_source}/src/shaders/layer_weight.h ${lite_vk_vulkan_source}/shaders/lighting.glsl ${lite_vk_vulkan_source}/shaders/mesh.frag ${lite_vk_vulkan_source}/shaders/adaptive_shading_resolve.glsl ${lite_vk_source}/tools/embed_spirv.py ${shader_compile_tools} VERBATIM)
  ovr_compile_hdr(${stage} ${lite_vk_vulkan_source}/shaders/mesh.frag -S comp ${shader_defines})
endforeach()
foreach(stage sky_visibility_comp sky_visibility_profile_comp)
  set(sky_defines)
  if(stage STREQUAL "sky_visibility_profile_comp")
    list(APPEND sky_defines -DOVR_PROFILE_SKY_VISIBILITY=1)
  endif()
  add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/${stage}.h
    COMMAND ${GLSLANG} -V --target-env vulkan1.3 ${sky_defines} ${lite_vk_vulkan_source}/shaders/sky_visibility.comp -o ${CMAKE_CURRENT_BINARY_DIR}/${stage}.spv
    COMMAND ${SPIRV_VAL} --target-env vulkan1.3 ${CMAKE_CURRENT_BINARY_DIR}/${stage}.spv
    COMMAND ${EMBED_SPIRV} ${CMAKE_CURRENT_BINARY_DIR}/${stage}.spv ${CMAKE_CURRENT_BINARY_DIR}/${stage}.h ${stage} --configuration=$<CONFIG>
    DEPENDS ${traversal_dependencies} ${lite_vk_vulkan_source}/shaders/sky_visibility.comp ${lite_vk_vulkan_source}/sky_visibility_statistics.h ${lite_vk_source}/tools/embed_spirv.py ${shader_compile_tools} VERBATIM)
  list(APPEND mesh_headers ${CMAKE_CURRENT_BINARY_DIR}/${stage}.h)
endforeach()
foreach(stage frag_probes frag_resolve_probes frag_probes_radiance frag_resolve_probes_radiance frag_resolve_probes_sky)
  set(shader_defines -DOVR_ENVIRONMENT_PROBES=1)
  if(stage MATCHES "radiance")
    list(APPEND shader_defines -DOVR_ENVIRONMENT_PROBE_RADIANCE=1)
  endif()
  if(stage MATCHES "resolve")
    list(APPEND shader_defines -DOVR_SURFACE_RESOLVE=1)
  endif()
  if(stage MATCHES "sky")
    list(APPEND shader_defines -DOVR_SOFTWARE_SKY=1)
  endif()
  list(APPEND mesh_headers ${CMAKE_CURRENT_BINARY_DIR}/${stage}.h)
  add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/${stage}.h
    COMMAND ${GLSLANG} -V --target-env vulkan1.3 ${shader_defines} ${lite_vk_vulkan_source}/shaders/mesh.frag -o ${CMAKE_CURRENT_BINARY_DIR}/${stage}.spv
    COMMAND ${SPIRV_VAL} --target-env vulkan1.3 ${CMAKE_CURRENT_BINARY_DIR}/${stage}.spv
    COMMAND ${EMBED_SPIRV} ${CMAKE_CURRENT_BINARY_DIR}/${stage}.spv ${CMAKE_CURRENT_BINARY_DIR}/${stage}.h ${stage} --configuration=$<CONFIG>
    DEPENDS ${traversal_dependencies} ${lite_vk_source}/src/shaders/diffuse_light.h ${lite_vk_source}/src/shaders/layer_weight.h ${lite_vk_vulkan_source}/shaders/lighting.glsl ${lite_vk_vulkan_source}/shaders/mesh.frag ${lite_vk_source}/tools/embed_spirv.py ${shader_compile_tools} VERBATIM)
  ovr_compile_hdr(${stage} ${lite_vk_vulkan_source}/shaders/mesh.frag ${shader_defines})
    if(stage MATCHES "^frag_resolve")
      ovr_compile_hdr(${stage}_reflection ${lite_vk_vulkan_source}/shaders/mesh.frag ${shader_defines} -DOVR_REFLECTION_GUIDES=1)
    endif()
endforeach()
add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/environment_probe_prepare_comp.h
  COMMAND ${GLSLANG} -V --target-env vulkan1.3 ${lite_vk_vulkan_source}/shaders/environment_probe_prepare.comp -o ${CMAKE_CURRENT_BINARY_DIR}/environment_probe_prepare_comp.spv
  COMMAND ${SPIRV_VAL} --target-env vulkan1.3 ${CMAKE_CURRENT_BINARY_DIR}/environment_probe_prepare_comp.spv
  COMMAND ${EMBED_SPIRV} ${CMAKE_CURRENT_BINARY_DIR}/environment_probe_prepare_comp.spv ${CMAKE_CURRENT_BINARY_DIR}/environment_probe_prepare_comp.h environment_probe_prepare_comp --configuration=$<CONFIG>
  DEPENDS ${traversal_dependencies} ${lite_vk_vulkan_source}/shaders/environment_probe_prepare.comp ${lite_vk_vulkan_source}/shaders/environment_probe_visibility.glsl ${lite_vk_vulkan_source}/shaders/environment_probe_work.glsl ${lite_vk_source}/tools/embed_spirv.py ${shader_compile_tools} VERBATIM)
list(APPEND ao_headers ${CMAKE_CURRENT_BINARY_DIR}/environment_probe_prepare_comp.h)
add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/environment_depth_moments_comp.h
  COMMAND ${GLSLANG} -V --target-env vulkan1.3 ${lite_vk_vulkan_source}/shaders/environment_depth_moments.comp -o ${CMAKE_CURRENT_BINARY_DIR}/environment_depth_moments_comp.spv
  COMMAND ${SPIRV_VAL} --target-env vulkan1.3 ${CMAKE_CURRENT_BINARY_DIR}/environment_depth_moments_comp.spv
  COMMAND ${EMBED_SPIRV} ${CMAKE_CURRENT_BINARY_DIR}/environment_depth_moments_comp.spv ${CMAKE_CURRENT_BINARY_DIR}/environment_depth_moments_comp.h environment_depth_moments_comp --configuration=$<CONFIG>
  DEPENDS ${lite_vk_vulkan_source}/shaders/environment_depth_moments.comp ${lite_vk_source}/tools/embed_spirv.py ${shader_compile_tools} VERBATIM)
list(APPEND ao_headers ${CMAKE_CURRENT_BINARY_DIR}/environment_depth_moments_comp.h)
add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/environment_probe_incremental_comp.h
  COMMAND ${GLSLANG} -V --target-env vulkan1.3 -DOVR_PROBE_INCREMENTAL=1 ${lite_vk_vulkan_source}/shaders/environment_probe_prepare.comp -o ${CMAKE_CURRENT_BINARY_DIR}/environment_probe_incremental_comp.spv
  COMMAND ${SPIRV_VAL} --target-env vulkan1.3 ${CMAKE_CURRENT_BINARY_DIR}/environment_probe_incremental_comp.spv
  COMMAND ${EMBED_SPIRV} ${CMAKE_CURRENT_BINARY_DIR}/environment_probe_incremental_comp.spv ${CMAKE_CURRENT_BINARY_DIR}/environment_probe_incremental_comp.h environment_probe_incremental_comp --configuration=$<CONFIG>
  DEPENDS ${traversal_dependencies} ${lite_vk_vulkan_source}/shaders/environment_probe_prepare.comp ${lite_vk_vulkan_source}/shaders/environment_probe_visibility.glsl ${lite_vk_vulkan_source}/shaders/environment_probe_work.glsl ${lite_vk_source}/tools/embed_spirv.py ${shader_compile_tools} VERBATIM)
list(APPEND ao_headers ${CMAKE_CURRENT_BINARY_DIR}/environment_probe_incremental_comp.h)
add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/area_visibility_cache_comp.h
  COMMAND ${GLSLANG} -V --target-env vulkan1.3 ${lite_vk_vulkan_source}/shaders/area_visibility_cache.comp -o ${CMAKE_CURRENT_BINARY_DIR}/area_visibility_cache_comp.spv
  COMMAND ${SPIRV_VAL} --target-env vulkan1.3 ${CMAKE_CURRENT_BINARY_DIR}/area_visibility_cache_comp.spv
  COMMAND ${EMBED_SPIRV} ${CMAKE_CURRENT_BINARY_DIR}/area_visibility_cache_comp.spv ${CMAKE_CURRENT_BINARY_DIR}/area_visibility_cache_comp.h area_visibility_cache_comp --configuration=$<CONFIG>
  DEPENDS ${traversal_dependencies} ${lite_vk_vulkan_source}/shaders/area_visibility_cache.glsl ${lite_vk_vulkan_source}/shaders/area_visibility_cache.comp ${lite_vk_source}/tools/embed_spirv.py ${shader_compile_tools} VERBATIM)
list(APPEND mesh_headers ${CMAKE_CURRENT_BINARY_DIR}/area_visibility_cache_comp.h)
add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/area_visibility_cache_packet_comp.h
  COMMAND ${GLSLANG} -V --target-env vulkan1.3 -DOVR_AREA_PACKET_TRAVERSAL=1 ${lite_vk_vulkan_source}/shaders/area_visibility_cache.comp -o ${CMAKE_CURRENT_BINARY_DIR}/area_visibility_cache_packet_comp.spv
  COMMAND ${SPIRV_VAL} --target-env vulkan1.3 ${CMAKE_CURRENT_BINARY_DIR}/area_visibility_cache_packet_comp.spv
  COMMAND ${EMBED_SPIRV} ${CMAKE_CURRENT_BINARY_DIR}/area_visibility_cache_packet_comp.spv ${CMAKE_CURRENT_BINARY_DIR}/area_visibility_cache_packet_comp.h area_visibility_cache_packet_comp --configuration=$<CONFIG>
  DEPENDS ${traversal_dependencies} ${lite_vk_vulkan_source}/shaders/area_visibility_cache.glsl ${lite_vk_vulkan_source}/shaders/area_visibility_cache.comp ${lite_vk_vulkan_source}/shaders/software_packet_visibility.glsl ${lite_vk_source}/tools/embed_spirv.py ${shader_compile_tools} VERBATIM)
list(APPEND mesh_headers ${CMAKE_CURRENT_BINARY_DIR}/area_visibility_cache_packet_comp.h)
add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/area_visibility_demand_comp.h
  COMMAND ${GLSLANG} -V --target-env vulkan1.3 ${lite_vk_vulkan_source}/shaders/area_visibility_demand.comp -o ${CMAKE_CURRENT_BINARY_DIR}/area_visibility_demand_comp.spv
  COMMAND ${SPIRV_VAL} --target-env vulkan1.3 ${CMAKE_CURRENT_BINARY_DIR}/area_visibility_demand_comp.spv
  COMMAND ${EMBED_SPIRV} ${CMAKE_CURRENT_BINARY_DIR}/area_visibility_demand_comp.spv ${CMAKE_CURRENT_BINARY_DIR}/area_visibility_demand_comp.h area_visibility_demand_comp --configuration=$<CONFIG>
  DEPENDS ${traversal_dependencies} ${lite_vk_vulkan_source}/shaders/area_visibility_cache.glsl ${lite_vk_vulkan_source}/shaders/area_visibility_demand.comp ${lite_vk_source}/tools/embed_spirv.py ${shader_compile_tools} VERBATIM)
list(APPEND mesh_headers ${CMAKE_CURRENT_BINARY_DIR}/area_visibility_demand_comp.h)
# Temporal accumulation of ray-traced rectangle visibility.
add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/area_shadow_temporal_comp.h
  COMMAND ${GLSLANG} -V --target-env vulkan1.3 ${lite_vk_vulkan_source}/shaders/area_shadow_temporal.comp -o ${CMAKE_CURRENT_BINARY_DIR}/area_shadow_temporal_comp.spv
  COMMAND ${SPIRV_VAL} --target-env vulkan1.3 ${CMAKE_CURRENT_BINARY_DIR}/area_shadow_temporal_comp.spv
  COMMAND ${EMBED_SPIRV} ${CMAKE_CURRENT_BINARY_DIR}/area_shadow_temporal_comp.spv ${CMAKE_CURRENT_BINARY_DIR}/area_shadow_temporal_comp.h area_shadow_temporal_comp --configuration=$<CONFIG>
  DEPENDS ${lite_vk_vulkan_source}/shaders/area_shadow_temporal.comp ${lite_vk_source}/tools/embed_spirv.py ${shader_compile_tools} VERBATIM)
list(APPEND mesh_headers ${CMAKE_CURRENT_BINARY_DIR}/area_shadow_temporal_comp.h)
set(area_shader_header "#pragma once\n#include <span>\n#include <cstdint>\n#include <stdexcept>\n")
foreach(symbol IN LISTS area_shader_symbols)
  string(APPEND area_shader_header "#include \"${symbol}.h\"\n#include \"${symbol}_area.h\"\n")
endforeach()
string(APPEND area_shader_header "namespace ovr::detail {\ninline std::span<const uint32_t> areaVisibilityShader(const uint32_t* source) {\n")
foreach(symbol IN LISTS area_shader_symbols)
  string(APPEND area_shader_header "  if(source==${symbol}_spv)return ${symbol}_area_spv;\n")
endforeach()
string(APPEND area_shader_header "  throw std::logic_error(\"Unsupported retained area-visibility shading variant\");\n}\n}\n")
file(GENERATE OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/area_visibility_shaders.h CONTENT "${area_shader_header}")
get_property(filterable_symbols GLOBAL PROPERTY OVR_FILTERABLE_SHADER_SYMBOLS)
list(REMOVE_DUPLICATES filterable_symbols)
set(filterable_header "#pragma once\n#include <span>\n#include <stdexcept>\n")
foreach(symbol IN LISTS filterable_symbols)
  string(APPEND filterable_header "#include \"${symbol}.h\"\n#include \"${symbol}_filterable.h\"\n")
endforeach()
string(APPEND filterable_header "namespace ovr::detail {\ninline std::span<const uint32_t> filterableAreaShadowShader(const uint32_t* code) {\n")
foreach(symbol IN LISTS filterable_symbols)
  string(APPEND filterable_header "  if(code==${symbol}_spv)return ${symbol}_filterable_spv;\n")
endforeach()
string(APPEND filterable_header "  throw std::logic_error(\"Unsupported filterable area-shadow shader variant\");\n}\n}\n")
file(GENERATE OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/filterable_area_shader_variants.h CONTENT "${filterable_header}")
set(renderer_sources
  ${CMAKE_CURRENT_BINARY_DIR}/material_shader_variants.cpp
  ${lite_vk_vulkan_source}/renderer.cpp
  ${lite_vk_vulkan_source}/pipeline_cache.cpp
  ${lite_vk_vulkan_source}/runtime/ao_commands.cpp
  ${lite_vk_vulkan_source}/runtime/camera_commands.cpp
  ${lite_vk_vulkan_source}/runtime/color_commands.cpp
  ${lite_vk_vulkan_source}/runtime/regional_commands.cpp
  ${lite_vk_vulkan_source}/runtime/commands.cpp
  ${lite_vk_vulkan_source}/runtime/environment_commands.cpp
  ${lite_vk_vulkan_source}/runtime/output_commands.cpp
  ${lite_vk_vulkan_source}/runtime/shadow_commands.cpp
  ${lite_vk_vulkan_source}/runtime/visibility_commands.cpp
  ${lite_vk_vulkan_source}/runtime/debug_output.cpp
  ${lite_vk_vulkan_source}/runtime/depth_capture.cpp
  ${lite_vk_vulkan_source}/runtime/device.cpp
  ${lite_vk_vulkan_source}/runtime/device_lifetime.cpp
  ${lite_vk_vulkan_source}/runtime/host_byte_pool.cpp
  ${lite_vk_vulkan_source}/runtime/dma_buf_image.cpp
  ${lite_vk_vulkan_source}/runtime/environment.cpp
  ${lite_vk_vulkan_source}/runtime/environment_changes.cpp
  ${lite_vk_vulkan_source}/runtime/environment_occlusion.cpp
  ${lite_vk_vulkan_source}/runtime/frame_submission.cpp
  ${lite_vk_vulkan_source}/runtime/geometry.cpp
  ${lite_vk_vulkan_source}/runtime/gpu_timing.cpp
  ${lite_vk_vulkan_source}/runtime/lighting_resources.cpp
  ${lite_vk_vulkan_source}/runtime/dense_lighting.cpp
  ${lite_vk_vulkan_source}/runtime/materials.cpp
  ${lite_vk_vulkan_source}/runtime/memory.cpp
  ${lite_vk_vulkan_source}/runtime/instance_upload.cpp
  ${lite_vk_vulkan_source}/runtime/output.cpp
  ${lite_vk_vulkan_source}/runtime/views.cpp
  ${lite_vk_vulkan_source}/runtime/pipelines.cpp
  ${lite_vk_vulkan_source}/runtime/policy.cpp
  ${lite_vk_vulkan_source}/runtime/readback.cpp
  ${lite_vk_vulkan_source}/runtime/selection.cpp
  ${lite_vk_vulkan_source}/runtime/spatial_output.cpp
  ${lite_vk_vulkan_source}/runtime/textures.cpp)
add_library(ovr_backend_vulkan STATIC ${renderer_sources} ${lite_vk_vulkan_source}/edge_compact.cpp ${lite_vk_vulkan_source}/area_visibility_cache.cpp ${lite_vk_vulkan_source}/area_shadow_temporal.cpp ${lite_vk_vulkan_source}/diffuse_irradiance_field.cpp ${lite_vk_vulkan_source}/diffuse_receiver_cache.cpp ${lite_vk_vulkan_source}/adaptive_shading.cpp ${lite_vk_vulkan_source}/shadow_tile_work.cpp ${lite_vk_vulkan_source}/shadow_reuse_audit.cpp ${lite_vk_vulkan_source}/spatial_resolve.cpp ${lite_vk_vulkan_source}/camera_occlusion.cpp ${lite_vk_vulkan_source}/runtime/visible_depth.cpp ${lite_vk_vulkan_source}/runtime/edge_aa.cpp ${lite_vk_vulkan_source}/runtime/shadow_range.cpp ${lite_vk_vulkan_source}/camera_work.cpp ${lite_vk_vulkan_source}/camera_batch.cpp ${lite_vk_vulkan_source}/camera_geometry.cpp ${lite_vk_vulkan_source}/camera_lod.cpp ${lite_vk_vulkan_source}/direct_lighting.cpp ${lite_vk_vulkan_source}/ray_scene.cpp ${lite_vk_vulkan_source}/software_scene.cpp ${lite_vk_vulkan_source}/sky_visibility.cpp ${lite_vk_vulkan_source}/visibility_buffer.cpp ${lite_vk_vulkan_source}/visibility_resolve.cpp ${lite_vk_vulkan_source}/surface_visibility.cpp ${lite_vk_vulkan_source}/surface_history.cpp ${ao_headers} ${mesh_headers}
  ${CMAKE_CURRENT_BINARY_DIR}/shadow.h)
include(${CMAKE_CURRENT_LIST_DIR}/vulkan/Motion.cmake)
# Order header generation before compilation, including a clean parallel build.
# Compiler dependencies then rebuild only actual consumers: an unrelated GI
# compute edit must not reparse every embedded graphics binary in pipelines.cpp.
add_custom_target(ovr_vulkan_embedded_shaders DEPENDS ${ao_headers} ${mesh_headers})
add_dependencies(ovr_backend_vulkan ovr_vulkan_embedded_shaders)
set_property(SOURCE ${lite_vk_vulkan_source}/runtime/device.cpp APPEND PROPERTY OBJECT_DEPENDS
  "${CMAKE_CURRENT_BINARY_DIR}/surface_motion_comp.h"
  "${CMAKE_CURRENT_BINARY_DIR}/surface_receiver_comp.h")
set_property(SOURCE ${lite_vk_vulkan_source}/runtime/environment.cpp APPEND PROPERTY OBJECT_DEPENDS
  "${CMAKE_CURRENT_BINARY_DIR}/environment_field_comp.h"
  "${CMAKE_CURRENT_BINARY_DIR}/environment_sampling_comp.h")
set_property(SOURCE ${lite_vk_vulkan_source}/runtime/environment_changes.cpp APPEND PROPERTY OBJECT_DEPENDS
  "${CMAKE_CURRENT_BINARY_DIR}/environment_capture_changes_comp.h")
set_property(SOURCE ${lite_vk_vulkan_source}/runtime/environment_occlusion.cpp APPEND PROPERTY OBJECT_DEPENDS
  "${CMAKE_CURRENT_BINARY_DIR}/environment_occlusion_comp.h")
target_sources(ovr_backend_vulkan PRIVATE ${lite_vk_vulkan_source}/material_storage.cpp ${lite_vk_vulkan_source}/materials/dependencies.cpp ${lite_vk_vulkan_source}/environment_probe_grid.cpp ${lite_vk_vulkan_source}/diffuse_receiver_resolve.cpp ${lite_vk_vulkan_source}/filterable_area_shadows.cpp ${lite_vk_vulkan_source}/environment_depth_moments.cpp)
set(incident_headers)
foreach(shader incident_diffuse_prepare incident_diffuse_prepare_compact incident_diffuse_evaluate incident_diffuse_grid)
  set(incident_source ${shader})
  set(incident_flags)
  if(shader STREQUAL "incident_diffuse_prepare_compact")
    set(incident_source incident_diffuse_prepare)
    set(incident_flags -DOVR_INCIDENT_COMPACT=1)
  endif()
  add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/${shader}_comp.h
    COMMAND ${GLSLANG} -V --target-env vulkan1.3 ${incident_flags} ${lite_vk_vulkan_source}/shaders/${incident_source}.comp -o ${CMAKE_CURRENT_BINARY_DIR}/${shader}_comp.spv
    COMMAND ${SPIRV_VAL} --target-env vulkan1.3 ${CMAKE_CURRENT_BINARY_DIR}/${shader}_comp.spv
    COMMAND ${EMBED_SPIRV} ${CMAKE_CURRENT_BINARY_DIR}/${shader}_comp.spv ${CMAKE_CURRENT_BINARY_DIR}/${shader}_comp.h ${shader}_comp --configuration=$<CONFIG>
    DEPENDS ${traversal_dependencies} ${lite_vk_vulkan_source}/shaders/${incident_source}.comp ${lite_vk_vulkan_source}/shaders/incident_diffuse_layout.glsl ${lite_vk_vulkan_source}/shaders/incident_moments.glsl ${lite_vk_vulkan_source}/shaders/incident_moments_project.glsl ${lite_vk_source}/tools/embed_spirv.py ${shader_compile_tools} VERBATIM)
  list(APPEND incident_headers ${CMAKE_CURRENT_BINARY_DIR}/${shader}_comp.h)
endforeach()
add_library(ovr_incident_diffuse STATIC ${lite_vk_vulkan_source}/incident_diffuse_field.cpp ${lite_vk_vulkan_source}/incident_diffuse_grid.cpp ${incident_headers})
target_include_directories(ovr_incident_diffuse PRIVATE ${CMAKE_CURRENT_BINARY_DIR})
target_link_libraries(ovr_incident_diffuse PUBLIC ovr_contract Vulkan::Vulkan)
set_target_properties(ovr_incident_diffuse PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_compile_options(ovr_incident_diffuse PRIVATE
  $<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-Wall -Wextra -Wpedantic -Wno-missing-field-initializers>)
target_link_libraries(ovr_backend_vulkan PRIVATE ovr_incident_diffuse)
target_sources(ovr_backend_vulkan PRIVATE ${lite_vk_vulkan_source}/diffuse_visibility_pass.cpp)
target_sources(ovr_backend_vulkan PRIVATE ${lite_vk_vulkan_source}/hdr_scene_color.cpp ${lite_vk_vulkan_source}/hdr_display.cpp ${lite_vk_vulkan_source}/dome_background.cpp ${lite_vk_vulkan_source}/screen_reflections.cpp)
target_sources(ovr_backend_vulkan PRIVATE ${lite_vk_vulkan_source}/environment_capture_regions.cpp)
target_sources(ovr_backend_vulkan PRIVATE ${lite_vk_vulkan_source}/capture_work.cpp)
target_sources(ovr_backend_vulkan PRIVATE ${lite_vk_vulkan_source}/software_depth_query.cpp)
target_sources(ovr_backend_vulkan PRIVATE ${lite_vk_vulkan_source}/software_depth_capture.cpp)
target_include_directories(ovr_backend_vulkan PRIVATE ${CMAKE_CURRENT_BINARY_DIR}
  ${lite_vk_vulkan_source} ${lite_vk_source}/src)
# Backend headers include the shared GI host headers, so their includers see its include directory.
target_link_libraries(ovr_backend_vulkan PUBLIC ovr_contract ovr_diffuse_gi PRIVATE ovr_photometry Vulkan::Vulkan ovr_ltc_tables ovr_geometry ovr_material_records ovr_instance_factors)
set_target_properties(ovr_backend_vulkan PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_compile_options(ovr_backend_vulkan PRIVATE
  $<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-Wall -Wextra -Wpedantic -Wno-missing-field-initializers>)

# Visible-surface authoring queries share the rasterizer's integer ID convention.
add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/selection_query_comp.h
  COMMAND ${GLSLANG} -V --target-env vulkan1.3 ${lite_vk_vulkan_source}/shaders/selection_query.comp -o ${CMAKE_CURRENT_BINARY_DIR}/selection_query_comp.spv
  COMMAND ${SPIRV_VAL} --target-env vulkan1.3 ${CMAKE_CURRENT_BINARY_DIR}/selection_query_comp.spv
  COMMAND ${EMBED_SPIRV} ${CMAKE_CURRENT_BINARY_DIR}/selection_query_comp.spv ${CMAKE_CURRENT_BINARY_DIR}/selection_query_comp.h selection_query_comp --configuration=$<CONFIG>
  DEPENDS ${surface_identity_dependencies} ${lite_vk_vulkan_source}/shaders/selection_query.comp ${lite_vk_source}/tools/embed_spirv.py ${shader_compile_tools} VERBATIM)
target_sources(ovr_backend_vulkan PRIVATE ${lite_vk_vulkan_source}/selection_query.cpp ${CMAKE_CURRENT_BINARY_DIR}/selection_query_comp.h)
add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/selection_id_frag.h
  COMMAND ${GLSLANG} -V --target-env vulkan1.3 -DOVR_SELECTION_ID=1 ${lite_vk_vulkan_source}/shaders/surface_id.frag -o ${CMAKE_CURRENT_BINARY_DIR}/selection_id_frag.spv
  COMMAND ${SPIRV_VAL} --target-env vulkan1.3 ${CMAKE_CURRENT_BINARY_DIR}/selection_id_frag.spv
  COMMAND ${EMBED_SPIRV} ${CMAKE_CURRENT_BINARY_DIR}/selection_id_frag.spv ${CMAKE_CURRENT_BINARY_DIR}/selection_id_frag.h selection_id_frag --configuration=$<CONFIG>
  DEPENDS ${common_material_dependencies} ${lite_vk_vulkan_source}/shaders/surface_id.frag ${lite_vk_vulkan_source}/shaders/opacity.glsl ${lite_vk_source}/tools/embed_spirv.py ${shader_compile_tools} VERBATIM)
target_sources(ovr_backend_vulkan PRIVATE ${CMAKE_CURRENT_BINARY_DIR}/selection_id_frag.h)

add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/selection_outline_comp.h
  COMMAND ${GLSLANG} -V --target-env vulkan1.3 ${lite_vk_vulkan_source}/shaders/selection_outline.comp -o ${CMAKE_CURRENT_BINARY_DIR}/selection_outline_comp.spv
  COMMAND ${SPIRV_VAL} --target-env vulkan1.3 ${CMAKE_CURRENT_BINARY_DIR}/selection_outline_comp.spv
  COMMAND ${EMBED_SPIRV} ${CMAKE_CURRENT_BINARY_DIR}/selection_outline_comp.spv ${CMAKE_CURRENT_BINARY_DIR}/selection_outline_comp.h selection_outline_comp --configuration=$<CONFIG>
  DEPENDS ${lite_vk_vulkan_source}/shaders/selection_outline.comp ${lite_vk_source}/tools/embed_spirv.py ${shader_compile_tools} VERBATIM)
target_sources(ovr_backend_vulkan PRIVATE ${lite_vk_vulkan_source}/selection_outline.cpp ${CMAKE_CURRENT_BINARY_DIR}/selection_outline_comp.h)

# Portable lines are triangles generated by the vertex shader, not wide lines.
foreach(stage vert frag)
  set(symbol debug_lines_${stage})
  add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.h
    COMMAND ${GLSLANG} -V --target-env vulkan1.3 ${lite_vk_vulkan_source}/shaders/debug_lines.${stage} -o ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.spv
    COMMAND ${SPIRV_VAL} --target-env vulkan1.3 ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.spv
    COMMAND ${EMBED_SPIRV} ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.spv ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.h ${symbol} --configuration=$<CONFIG>
    DEPENDS ${lite_vk_vulkan_source}/shaders/debug_lines.${stage} ${lite_vk_source}/tools/embed_spirv.py ${shader_compile_tools} VERBATIM)
  target_sources(ovr_backend_vulkan PRIVATE ${CMAKE_CURRENT_BINARY_DIR}/${symbol}.h)
endforeach()
target_sources(ovr_backend_vulkan PRIVATE ${lite_vk_vulkan_source}/debug_lines.cpp)

add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/wireframe_vert.h
  COMMAND ${GLSLANG} -V --target-env vulkan1.3 -DOVR_WIREFRAME=1 ${lite_vk_vulkan_source}/shaders/debug_lines.vert -o ${CMAKE_CURRENT_BINARY_DIR}/wireframe_vert.spv
  COMMAND ${SPIRV_VAL} --target-env vulkan1.3 ${CMAKE_CURRENT_BINARY_DIR}/wireframe_vert.spv
  COMMAND ${EMBED_SPIRV} ${CMAKE_CURRENT_BINARY_DIR}/wireframe_vert.spv ${CMAKE_CURRENT_BINARY_DIR}/wireframe_vert.h wireframe_vert --configuration=$<CONFIG>
  DEPENDS ${lite_vk_vulkan_source}/shaders/debug_lines.vert ${lite_vk_source}/tools/embed_spirv.py ${shader_compile_tools} VERBATIM)
target_sources(ovr_backend_vulkan PRIVATE ${CMAKE_CURRENT_BINARY_DIR}/wireframe_vert.h)
include(${CMAKE_CURRENT_LIST_DIR}/LiteVkMaterialCompiler.cmake)

# The compact diffuse path shares lighting math, but owns its material targets.
add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/deferred_diffuse_frag.h
  COMMAND ${GLSLANG} -V --target-env vulkan1.3 ${lite_vk_vulkan_source}/shaders/deferred_diffuse.frag -o ${CMAKE_CURRENT_BINARY_DIR}/deferred_diffuse_frag.spv
  COMMAND ${SPIRV_VAL} --target-env vulkan1.3 ${CMAKE_CURRENT_BINARY_DIR}/deferred_diffuse_frag.spv
  COMMAND ${EMBED_SPIRV} ${CMAKE_CURRENT_BINARY_DIR}/deferred_diffuse_frag.spv ${CMAKE_CURRENT_BINARY_DIR}/deferred_diffuse_frag.h deferred_diffuse_frag --configuration=$<CONFIG>
  DEPENDS ${lite_vk_vulkan_source}/shaders/deferred_diffuse.frag ${lite_vk_vulkan_source}/shaders/cluster_list.glsl ${lite_vk_vulkan_source}/shaders/minimal_diffuse.glsl ${lite_vk_vulkan_source}/shaders/photometric_light.glsl ${lite_vk_vulkan_source}/shaders/far_field_light.glsl ${lite_vk_source}/src/shaders/photometry.h ${lite_vk_vulkan_source}/shaders/lighting.glsl
    ${lite_vk_source}/src/shaders/cluster.h ${lite_vk_source}/src/shaders/area_light.h
    ${lite_vk_source}/src/shaders/diffuse_light.h ${lite_vk_source}/src/shaders/layer_weight.h ${lite_vk_source}/tools/embed_spirv.py ${shader_compile_tools} VERBATIM)
target_sources(ovr_backend_vulkan PRIVATE ${lite_vk_vulkan_source}/deferred_diffuse.cpp ${CMAKE_CURRENT_BINARY_DIR}/deferred_diffuse_frag.h)
foreach(compact_stage classify evaluate resolve compose)
  if(compact_stage STREQUAL "compose")
    set(compact_extension frag)
  else()
    set(compact_extension comp)
  endif()
  set(compact_symbol compact_diffuse_${compact_stage})
  add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/${compact_symbol}.h
    COMMAND ${GLSLANG} -V --target-env vulkan1.3 ${lite_vk_vulkan_source}/shaders/${compact_symbol}.${compact_extension} -o ${CMAKE_CURRENT_BINARY_DIR}/${compact_symbol}.spv
    COMMAND ${SPIRV_VAL} --target-env vulkan1.3 ${CMAKE_CURRENT_BINARY_DIR}/${compact_symbol}.spv
    COMMAND ${EMBED_SPIRV} ${CMAKE_CURRENT_BINARY_DIR}/${compact_symbol}.spv ${CMAKE_CURRENT_BINARY_DIR}/${compact_symbol}.h ${compact_symbol} --configuration=$<CONFIG>
    DEPENDS ${lite_vk_vulkan_source}/shaders/${compact_symbol}.${compact_extension} ${lite_vk_vulkan_source}/shaders/compact_diffuse_inputs.glsl ${lite_vk_vulkan_source}/shaders/compact_diffuse_record.glsl
      ${lite_vk_vulkan_source}/shaders/compact_diffuse_control.glsl ${lite_vk_vulkan_source}/shaders/compact_diffuse_history.glsl ${lite_vk_vulkan_source}/shaders/lighting.glsl ${lite_vk_vulkan_source}/shaders/cluster_list.glsl ${lite_vk_vulkan_source}/shaders/minimal_diffuse.glsl ${lite_vk_vulkan_source}/shaders/photometric_light.glsl ${lite_vk_vulkan_source}/shaders/far_field_light.glsl ${lite_vk_source}/src/shaders/photometry.h
      ${lite_vk_source}/src/shaders/cluster.h ${lite_vk_source}/src/shaders/area_light.h
      ${lite_vk_source}/src/shaders/diffuse_light.h ${lite_vk_source}/src/shaders/layer_weight.h ${lite_vk_source}/tools/embed_spirv.py ${shader_compile_tools} VERBATIM)
  target_sources(ovr_backend_vulkan PRIVATE ${CMAKE_CURRENT_BINARY_DIR}/${compact_symbol}.h)
endforeach()
target_sources(ovr_backend_vulkan PRIVATE ${lite_vk_vulkan_source}/compact_diffuse.cpp)

include(${CMAKE_CURRENT_LIST_DIR}/vulkan/RegionalGeometry.cmake)
include(${CMAKE_CURRENT_LIST_DIR}/vulkan/MeshGeometry.cmake)
include(${CMAKE_CURRENT_LIST_DIR}/vulkan/CoverageGeometry.cmake)
include(${CMAKE_CURRENT_LIST_DIR}/vulkan/SceneTransforms.cmake)
include(${CMAKE_CURRENT_LIST_DIR}/vulkan/PackedPoseTransforms.cmake)
include(${CMAKE_CURRENT_LIST_DIR}/vulkan/SurfaceDiagnostics.cmake)
