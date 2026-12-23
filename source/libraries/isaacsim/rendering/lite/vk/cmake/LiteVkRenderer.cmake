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

# The renderer's static libraries and the provider bridge that implements the OVRTX C ABI, from the patched renderer
# source (its src, include and materials directories). The settings module and the provider library
# itself are in CMakeLists.txt.

add_library(ovr_contract INTERFACE)
target_include_directories(ovr_contract INTERFACE "${lite_vk_source}/include")
add_library(ovr_material_records STATIC ${lite_vk_source}/src/core/material_records.cpp)

add_library(ovr_instance_factors STATIC ${lite_vk_source}/src/core/instance_factors.cpp ${lite_vk_source}/src/core/instance_packed_source.cpp
  ${lite_vk_source}/src/core/instance_pose_analysis.cpp
  ${lite_vk_source}/src/core/instance_transform_source.cpp ${lite_vk_source}/src/core/factor_admission.cpp
  ${lite_vk_source}/src/core/transform_class_state.cpp ${lite_vk_source}/src/core/parallel_ranges.cpp
  ${lite_vk_source}/src/core/instance_pose_bounds.cpp ${lite_vk_source}/src/core/instance_pose_source.cpp)

# Admission uses directed interval bounds and temporarily saves and restores the caller's floating-point environment,
# so the optimizer must honor those boundaries.
set_source_files_properties(${lite_vk_source}/src/core/factor_admission.cpp
  ${lite_vk_source}/src/core/transform_class_state.cpp
  ${lite_vk_source}/src/core/instance_pose_bounds.cpp
  ${lite_vk_source}/src/core/instance_pose_source.cpp ${lite_vk_source}/src/core/instance_packed_source.cpp ${lite_vk_source}/src/core/instance_pose_analysis.cpp
  PROPERTIES COMPILE_OPTIONS
  "$<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-fno-fast-math;-frounding-math;-ffp-contract=off>;$<$<CXX_COMPILER_ID:MSVC>:/fp:strict>")

add_library(ovr_geometry STATIC ${lite_vk_source}/src/geometry/mesh.cpp ${lite_vk_source}/src/geometry/edges.cpp ${lite_vk_source}/src/geometry/boundaries.cpp ${lite_vk_source}/src/geometry/coverage.cpp
  ${lite_vk_source}/src/geometry/lod.cpp ${lite_vk_source}/src/geometry/lod_input.cpp ${lite_vk_source}/src/geometry/lod_queue.cpp ${lite_vk_source}/src/geometry/lod_cache.cpp
  ${lite_vk_source}/src/geometry/regional_lod.cpp ${lite_vk_source}/src/geometry/regional_boundaries.cpp
  ${lite_vk_source}/src/geometry/regional_storage.cpp ${lite_vk_source}/src/geometry/regional_error.cpp
  ${lite_vk_source}/src/geometry/regional_upload.cpp
  ${lite_vk_source}/src/geometry/hierarchy.cpp)

# Host side of the software ray scene and the scene-probe GI field.
add_library(ovr_diffuse_gi STATIC ${lite_vk_source}/src/lighting/diffuse_probe_schedule.cpp
  ${lite_vk_source}/src/geometry/software_scene_records.cpp)
target_link_libraries(ovr_diffuse_gi PUBLIC ovr_contract)
target_include_directories(ovr_diffuse_gi PUBLIC "${lite_vk_source}/src")

add_library(ovr_photometry STATIC ${lite_vk_source}/src/lighting/photometric_resources.cpp)

add_library(ov_raster STATIC ${lite_vk_source}/src/core/renderer.cpp ${lite_vk_source}/src/core/backend_factory.cpp ${lite_vk_source}/src/core/normal_texture.cpp ${lite_vk_source}/src/core/debug_shapes.cpp)

add_library(ovr_environment STATIC ${lite_vk_source}/src/core/environment.cpp)

target_link_libraries(ovr_material_records PUBLIC ovr_contract)
target_link_libraries(ovr_instance_factors PUBLIC ovr_contract PRIVATE Threads::Threads)
# The cluster LOD builder is meshoptimizer's header-only demo code, which regional_lod.cpp implements.
target_include_directories(ovr_geometry SYSTEM PRIVATE "${ISAACSIM_PUBLIC_DEPS_INCLUDE_DIR}/meshoptimizer-clusterlod")
target_link_libraries(ovr_geometry PUBLIC ovr_contract PRIVATE meshoptimizer::meshoptimizer Threads::Threads)
target_link_libraries(ovr_photometry PUBLIC ovr_contract)
target_link_libraries(ovr_environment PUBLIC ovr_contract PRIVATE Threads::Threads)
target_link_libraries(ov_raster PUBLIC ovr_contract ovr_instance_factors PRIVATE ovr_environment ovr_photometry)

# Reference GGX LTC tables, embedded as data so the renderer needs no data path at run time.
set(lite_vk_ltc_tables "${ISAACSIM_PUBLIC_DEPS_ROOT}/share/ltc-tables")
set(ltc_data "${CMAKE_CURRENT_BINARY_DIR}/ltc_data.h")
add_custom_command(OUTPUT "${ltc_data}"
  COMMAND ${CMAKE_COMMAND} -DINPUT=${lite_vk_ltc_tables} -DOUTPUT=${ltc_data}
          -P "${CMAKE_CURRENT_LIST_DIR}/EmbedLtc.cmake"
  DEPENDS "${lite_vk_ltc_tables}/ltc_1.dds" "${lite_vk_ltc_tables}/ltc_2.dds"
          "${CMAKE_CURRENT_LIST_DIR}/EmbedLtc.cmake" VERBATIM)
add_library(ovr_ltc_tables STATIC
  "${lite_vk_source}/src/lighting/ltc_tables.cpp"
  "${lite_vk_source}/src/lighting/lighting_tables.cpp"
  "${lite_vk_source}/src/lighting/environment_lobes.cpp"
  "${ltc_data}")
target_include_directories(ovr_ltc_tables PRIVATE "${CMAKE_CURRENT_BINARY_DIR}")
target_link_libraries(ovr_ltc_tables PUBLIC ovr_contract PRIVATE ovr_environment)

include("${CMAKE_CURRENT_LIST_DIR}/LiteVkMaterialSource.cmake")
include("${CMAKE_CURRENT_LIST_DIR}/LiteVkMaterials.cmake")
include("${CMAKE_CURRENT_LIST_DIR}/LiteVkVulkan.cmake")
target_link_libraries(ov_raster PRIVATE ovr_backend_vulkan)
target_compile_definitions(ov_raster PRIVATE OVR_BACKEND_VULKAN=1)

# The renderer side of the provider: scene translation and the renderer functions the provider core calls, against the
# OVRTX, OVStage and OmniClient public headers. The core itself is isaacsim-rendering-provider-core.
set(_scene "${lite_vk_source}/src/provider/compat/ovgl")
set(_collector "${lite_vk_source}/src/provider/scene_reader.cpp")
set(_mesh_soup "${lite_vk_source}/src/provider/mesh_soup.cpp")
set(_point_instancer "${lite_vk_source}/src/provider/point_instancer.cpp")
set(_skinning "${lite_vk_source}/src/provider/skinning.cpp")
set(_skinning_header "${lite_vk_source}/src/provider/usd_skinning.h")
add_library(ovr_provider_bridge STATIC
    # Translate retained scene records and material completions to the renderer.
    ${lite_vk_source}/src/provider/renderer_adapter.cpp
    # This renderer offers no extension tables of its own.
    ${lite_vk_source}/src/provider/renderer_extension.cpp
    ${lite_vk_source}/src/provider/adapter/support.cpp
    ${lite_vk_source}/src/provider/adapter/material_worker.cpp
    ${lite_vk_source}/src/provider/adapter/sparse_diffuse.cpp
    ${lite_vk_source}/src/provider/adapter/lighting.cpp
    ${lite_vk_source}/src/provider/lighting/photometry.cpp
    ${lite_vk_source}/src/lighting/ies_profile.cpp
    ${lite_vk_source}/src/provider/adapter/materials.cpp
    ${lite_vk_source}/src/provider/adapter/lifetime.cpp
    ${lite_vk_source}/src/provider/adapter/scene_build.cpp
    ${lite_vk_source}/src/provider/scene/point_instance_transforms.cpp
    ${lite_vk_source}/src/provider/images/rgba8.cpp
    ${lite_vk_source}/src/provider/images/decode_cache.cpp
    ${lite_vk_source}/src/provider/images/sparse_tiles.cpp
    # Public OVStage scene interpretation; serialized scratch has one owner.
    ${_collector}
    ${lite_vk_source}/src/provider/scene/collection/state.cpp
    ${lite_vk_source}/src/provider/scene/collection/attributes.cpp
    ${lite_vk_source}/src/provider/scene/collection/material_acquisition.cpp
    ${lite_vk_source}/src/provider/scene/collection/mesh_acquisition.cpp
    ${lite_vk_source}/src/provider/scene/collection/scene_structure.cpp
    ${lite_vk_source}/src/provider/scene/collection/deformation_acquisition.cpp
    ${lite_vk_source}/src/provider/scene/collection/scene_acquisition.cpp
    ${lite_vk_source}/src/provider/scene/collection/material_properties.cpp
    ${lite_vk_source}/src/provider/scene/collection/display_properties.cpp
    ${lite_vk_source}/src/provider/scene/collection/material_coordinates.cpp
    ${lite_vk_source}/src/provider/scene/collection/materials.cpp
    ${lite_vk_source}/src/provider/scene/collection/textures.cpp
    ${lite_vk_source}/src/provider/scene/collection/geometry.cpp
    ${lite_vk_source}/src/provider/scene/collection/gaussians.cpp
    ${lite_vk_source}/src/provider/scene/collection/lights.cpp
    ${lite_vk_source}/src/provider/scene/collection/mdl_presets.cpp
    ${_mesh_soup}
    ${_skinning} ${_skinning_header} ${_scene}/ovgl_usdz.cpp
    ${_scene}/ovgl_asset_io.cpp ${_scene}/ovgl_udim.cpp ${lite_vk_source}/src/provider/images/udim_coverage.cpp
    ${_scene}/ovgl_udim_decode.cpp ${_point_instancer}
    ${_scene}/gl_core/gl_log.c ${_scene}/gl_core/stb_impl.c)
# The fallback environment and the BRDF lookup table, embedded so the provider needs no data files beside itself. The
# generated definitions replace the renderer source's src/provider/lighting/embedded_assets.cpp, which embeds nothing.
set(lite_vk_embedded_data "${CMAKE_CURRENT_BINARY_DIR}/generated/provider/embedded_assets.cpp")
add_custom_command(OUTPUT "${lite_vk_embedded_data}"
  COMMAND "${Python_EXECUTABLE}" "${CMAKE_CURRENT_LIST_DIR}/EmbedProviderData.py"
          "${lite_vk_source}/src/provider/lighting/fallback_environment.bin"
          "${lite_vk_source}/src/provider/lighting/brdf_lut.bin" "${lite_vk_embedded_data}"
  DEPENDS "${CMAKE_CURRENT_LIST_DIR}/EmbedProviderData.py"
          "${lite_vk_source}/src/provider/lighting/fallback_environment.bin"
          "${lite_vk_source}/src/provider/lighting/brdf_lut.bin"
  VERBATIM)
target_sources(ovr_provider_bridge PRIVATE
    "${lite_vk_embedded_data}"
    # EXR environments; TinyEXR decodes with zlib.
    "${lite_vk_source}/src/provider/lighting/environment.cpp"
    "${lite_vk_source}/src/provider/lighting/fallback_asset.cpp"
    "${lite_vk_source}/src/provider/lighting/environment_image.cpp"
    # MDL materials.
    "${lite_vk_source}/src/provider/scene/collection/direct_material.cpp"
    "${lite_vk_source}/src/provider/materials/material_scene.cpp"
    "${lite_vk_source}/src/provider/materials/resident_materials.cpp"
    "${lite_vk_source}/src/provider/materials/material_system.cpp"
    "${lite_vk_source}/src/provider/materials/program_cache.cpp"
    "${lite_vk_source}/src/provider/materials/stage_material_reader.cpp"
    "${lite_vk_source}/src/provider/materials/material_upload.cpp")
# The MDL runtime the provider loads: the mdl directory beside a relocated provider, else this SDK in the build tree.
set(MDLSDK_LIBRARY "${lite_vk_mdl_sdk_runtime}/libmdl_sdk${CMAKE_SHARED_LIBRARY_SUFFIX}")
set(MDLSDK_DISTILLER_LIBRARY "${lite_vk_mdl_sdk_runtime}/mdl_distiller${CMAKE_SHARED_LIBRARY_SUFFIX}")
set(MDLSDK_IMAGE_LIBRARY "${lite_vk_mdl_sdk_runtime}/nv_openimageio${CMAKE_SHARED_LIBRARY_SUFFIX}")
set(_ovr_mdl_build_provider_path "${lite_vk_provider_build_path}")
configure_file("${lite_vk_source}/src/provider/materials/mdl_config.h.in"
  "${CMAKE_CURRENT_BINARY_DIR}/generated/provider/mdl_config.h" @ONLY)
target_include_directories(ovr_provider_bridge PRIVATE
    # An OVRTX SDK bundle can also contain OVStage headers. The linked OVStage package must win for those types and
    # API-version guards.
    $<TARGET_PROPERTY:ovstage::ovstage,INTERFACE_INCLUDE_DIRECTORIES> "${lite_vk_ovrtx_include}"
    "${lite_vk_omni_client_include}"
    "${_scene}"
    "${lite_vk_source}/src" "${lite_vk_source}/src/provider"
    "${lite_vk_source}/src/provider/source"
    "${lite_vk_source}/src/provider/compat/backend"
    "${lite_vk_source}/src/provider/lighting"
    "${CMAKE_CURRENT_BINARY_DIR}/generated/provider")
target_include_directories(ovr_provider_bridge SYSTEM PRIVATE "${ISAACSIM_PUBLIC_DEPS_INCLUDE_DIR}/tinyexr")
target_compile_definitions(ovr_provider_bridge PRIVATE OVR_BUILD_MDL=1)
target_link_libraries(ovr_provider_bridge
    PUBLIC isaacsim-rendering-provider-core ov_raster Threads::Threads ${CMAKE_DL_LIBS}
    PRIVATE ovr_geometry ovr_material_records ovr_vulkan_material_compiler ovr::mdl meshoptimizer::meshoptimizer
        PNG::PNG ZLIB::ZLIB ovstage::ovstage stb::image)
if(WIN32)
    target_link_libraries(ovr_provider_bridge PRIVATE winhttp)
endif()

# Pixi supplies stb_image and libpng under their own include names; these forward the names the renderer source uses.
set(lite_vk_include_shims "${CMAKE_CURRENT_BINARY_DIR}/include-shims")
file(CONFIGURE OUTPUT "${lite_vk_include_shims}/gl_core/stb_image.h" CONTENT "#include <stb_image.h>\n")
file(CONFIGURE OUTPUT "${lite_vk_include_shims}/ovr_png/png.h" CONTENT "#include <png.h>\n")
target_include_directories(ovr_provider_bridge PRIVATE "${lite_vk_include_shims}")
target_include_directories(ovr_mdl PRIVATE "${lite_vk_include_shims}")
