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

# The provider core that the source-built renderer providers share: the OVRTX C ABI, stage attachment, change
# ingestion and the stage readers, from the patched renderer source. A provider links it whole with a renderer adapter
# that defines the functions the core calls on its renderer (src/provider/renderer_interface.h and the headers it
# names), so stage handling is the same for every renderer.
set(rendering_provider_ovrtx_include "${ISAACSIM_NATIVE_RUNTIME_DEPS_DIR}/ovrtx/include")
set(rendering_provider_omni_client_include "${ISAACSIM_TARGET_DEPS_DIR}/omni_client_library/include")
foreach(required IN ITEMS
        "${rendering_provider_ovrtx_include}/ovrtx/ovrtx_types.h"
        "${ISAACSIM_NATIVE_RUNTIME_DEPS_DIR}/ovstage/lib/cmake/ovstage"
        "${rendering_provider_omni_client_include}/OmniClient.h")
    if(NOT EXISTS "${required}")
        message(FATAL_ERROR "The renderer providers require ${required}. Run the library build without --no-pull.")
    endif()
endforeach()
# The renderer source supports one public API pair: the released OVRTX 0.7 with the released OVStage 0.4.
file(STRINGS "${rendering_provider_ovrtx_include}/ovrtx/ovrtx_types.h" rendering_provider_ovrtx_version
    REGEX "^#define OVRTX_VERSION_(MAJOR|MINOR) [0-9]+$")
string(REGEX REPLACE "[^;]* ([0-9]+);[^;]* ([0-9]+)" "\\1.\\2" rendering_provider_ovrtx_version
    "${rendering_provider_ovrtx_version}")
if(NOT rendering_provider_ovrtx_version STREQUAL "0.7")
    message(FATAL_ERROR "The provider core requires OVRTX 0.7 headers, found ${rendering_provider_ovrtx_version}")
endif()
set(rendering_provider_ovstage_version 0.4.0)
# isaacsim.usd.ovstage imports ovstage::ovstage, so read the version from the package itself.
include("${ISAACSIM_NATIVE_RUNTIME_DEPS_DIR}/ovstage/lib/cmake/ovstage/ovstage_version.cmake")
if(NOT OVSTAGE_VERSION VERSION_EQUAL rendering_provider_ovstage_version)
    message(FATAL_ERROR
        "The provider core built against OVRTX ${rendering_provider_ovrtx_version} requires OVStage "
        "${rendering_provider_ovstage_version}, found ${OVSTAGE_VERSION}")
endif()

set(_provider "${rendering_renderer_source}/src/provider")
add_library(isaacsim-rendering-provider-core STATIC
    # Public C ABI, handle ownership, validation and extension dispatch.
    ${_provider}/api.cpp
    ${_provider}/api/bindings.cpp
    ${_provider}/api/error.cpp
    ${_provider}/api/extensions.cpp
    ${_provider}/api/frames.cpp
    ${_provider}/api/queries.cpp
    ${_provider}/api/read.cpp
    ${_provider}/api/selection.cpp
    ${_provider}/api/support.cpp
    ${_provider}/api/usd.cpp
    ${_provider}/api/write.cpp
    ${_provider}/python_dlpack.cpp
    # Stage attachment, changes, retained records and product scheduling.
    ${_provider}/stage_backend.cpp
    ${_provider}/stage/attributes.cpp
    ${_provider}/stage/backend_preparation.cpp
    ${_provider}/stage/census.cpp
    ${_provider}/stage/direct_scene.cpp
    ${_provider}/stage/discovery.cpp
    ${_provider}/stage/journal_ingestion.cpp
    ${_provider}/stage/mirror.cpp
    ${_provider}/stage/owned_stage.cpp
    ${_provider}/stage/product_render.cpp
    ${_provider}/stage/product_settings.cpp
    ${_provider}/stage/prototype_worlds.cpp
    ${_provider}/stage/runtime_abi.cpp
    ${_provider}/stage/selection.cpp
    ${_provider}/stage/sensor_schedule.cpp
    ${_provider}/stage/snapshot_layouts.cpp
    ${_provider}/stage/snapshots.cpp
    ${_provider}/stage/stage_inputs.cpp
    ${_provider}/stage/transforms.cpp
    ${_provider}/stage/usd.cpp
    ${_provider}/stage/world_snapshot.cpp
    # Stage readers.
    ${_provider}/source/attribute_reader.cpp
    ${_provider}/source/numeric_snapshot_read.cpp
    ${_provider}/source/path_snapshot.cpp
    ${_provider}/source/product_acquisition.cpp
    ${_provider}/source/scene_read_context.cpp
)
# Renderer adapters compile against the same headers the core calls them through.
target_include_directories(isaacsim-rendering-provider-core PUBLIC
    # An OVRTX SDK bundle can also contain OVStage headers. The linked OVStage package must win for those types and
    # API-version guards.
    $<TARGET_PROPERTY:ovstage::ovstage,INTERFACE_INCLUDE_DIRECTORIES>
    "${rendering_provider_ovrtx_include}"
    "${rendering_provider_omni_client_include}"
    "${rendering_renderer_source}/include"
    "${rendering_renderer_source}/src"
    "${_provider}"
    "${_provider}/source"
    "${_provider}/compat/ovgl"
    "${_provider}/compat/backend"
    "${_provider}/lighting"
)
target_compile_features(isaacsim-rendering-provider-core PUBLIC cxx_std_20)
# Its internal extern "C" functions throw to C++ callers that catch, which MSVC's default /EHsc assumes they never do.
target_compile_options(isaacsim-rendering-provider-core PUBLIC $<$<COMPILE_LANG_AND_ID:CXX,MSVC>:/EHc->)
set_target_properties(isaacsim-rendering-provider-core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_link_libraries(isaacsim-rendering-provider-core PUBLIC ovstage::ovstage Threads::Threads ${CMAKE_DL_LIBS})
# The core's profiling regions load the optional collector through isaacsim.common.profiling, which every provider then
# links.
target_link_libraries(isaacsim-rendering-provider-core PRIVATE ${ISAACSIM_INSTRUMENTATION_TARGET})
