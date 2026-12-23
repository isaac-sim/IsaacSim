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

isaacsim_add_python_module(NAME isaacsim.application_runtime.runtime)
if(ISAACSIM_ENABLE_PYTHON)
    if(NOT ISAACSIM_ELECTRON_DIST)
        message(FATAL_ERROR
            "The application runtime requires an Electron distribution. Use ./build.sh libraries or build.bat "
            "libraries to install it through Pixi, and set ISAACSIM_ELECTRON_DIST to the Pixi build prefix's electron "
            "directory if this build tree previously disabled runtime packaging.")
    endif()
    file(TO_CMAKE_PATH "${ISAACSIM_ELECTRON_DIST}" electron_dist)
    include("${CMAKE_CURRENT_SOURCE_DIR}/VerifyElectronPayload.cmake")
    set(runtime_install "${ISAACSIM_PYTHON_INSTALL_DIR}/isaacsim/application_runtime/runtime")
    isaacsim_get_python_stage_dir(python_stage_dir)
    set(runtime_stage "${python_stage_dir}/isaacsim/application_runtime/runtime")
    file(GLOB_RECURSE electron_inputs CONFIGURE_DEPENDS "${electron_dist}/*")
    file(GENERATE OUTPUT "${CMAKE_CURRENT_BINARY_DIR}/electron-inputs.txt" CONTENT "${electron_inputs}")
    # The payload is staged per configuration, so its stamp lives in the module's per-configuration output directory.
    isaacsim_get_module_names(isaacsim.application_runtime.runtime
        runtime_target runtime_alias runtime_path runtime_output_dir)
    set(payload_stamp "${runtime_output_dir}/electron-payload.stamp")
    isaacsim_get_python_stage_target(isaacsim.application_runtime.runtime
        python_package_stage_target python_package_stage_stamp)
    add_custom_command(OUTPUT "${payload_stamp}" "${runtime_stage}/electron/version"
        COMMAND ${CMAKE_COMMAND} -E make_directory "${runtime_output_dir}"
        COMMAND ${CMAKE_COMMAND} "-Delectron_dist=${electron_dist}"
            -P "${CMAKE_CURRENT_SOURCE_DIR}/VerifyElectronPayload.cmake"
        COMMAND ${CMAKE_COMMAND} -E rm -rf "${runtime_stage}/electron"
        COMMAND ${CMAKE_COMMAND} -E copy_directory "${electron_dist}" "${runtime_stage}/electron"
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "${CMAKE_CURRENT_SOURCE_DIR}/ELECTRON-LICENSES.txt" "${runtime_stage}/electron/ELECTRON-LICENSES.txt"
        COMMAND ${CMAKE_COMMAND} -E touch "${payload_stamp}"
        DEPENDS ${electron_inputs} "${CMAKE_CURRENT_LIST_FILE}"
            "${CMAKE_CURRENT_BINARY_DIR}/electron-inputs.txt"
            "${python_package_stage_stamp}"
            VerifyElectronPayload.cmake VerifyElectronLicenses.cmake ELECTRON-LICENSES.txt
            "${CMAKE_CURRENT_SOURCE_DIR}/../package.json"
            "${electron_license_dir}/Electron-LICENSE.txt" "${electron_license_dir}/LICENSES.chromium.html"
            "${electron_license_dir}/windows/LICENSES.chromium.html"
            "${electron_license_dir}/electron-version.txt"
        VERBATIM)
    add_custom_target(stage-isaacsim-application-runtime-payload ALL
        DEPENDS "${payload_stamp}" "${runtime_stage}/electron/version")
    add_dependencies(stage-isaacsim-application-runtime-payload ${python_package_stage_target})
    add_dependencies(isaacsim_application_runtime-python-build stage-isaacsim-application-runtime-payload)
    # Restored CI build artifacts retain the staged payload, but not the original Pixi environment.
    # Validate that payload again before installing so incomplete artifacts fail clearly.
    install(CODE
        "set(electron_dist \"${runtime_stage}/electron\")
include(\"${CMAKE_CURRENT_SOURCE_DIR}/VerifyElectronPayload.cmake\")"
        COMPONENT isaacsim_application_runtime-python)
    # Cached Electron inputs can contain build files from the dependency recipe.
    install(
        DIRECTORY "${runtime_stage}/electron/"
        DESTINATION "${runtime_install}/electron"
        USE_SOURCE_PERMISSIONS
        COMPONENT isaacsim_application_runtime-python
        PATTERN ".source_info.json" EXCLUDE
        PATTERN "build_env.bat" EXCLUDE
        PATTERN "build_env.sh" EXCLUDE
        PATTERN "conda_build.bat" EXCLUDE
        PATTERN "conda_build.log" EXCLUDE
        PATTERN "conda_build.sh" EXCLUDE
    )
    install(FILES "${CMAKE_CURRENT_SOURCE_DIR}/ELECTRON-LICENSES.txt"
        DESTINATION "${runtime_install}/electron" COMPONENT isaacsim_application_runtime-python)
    option(ISAACSIM_APPLICATION_TEXTURE_TRANSPORT "Build the Linux Electron texture bridge" ON)
    if(ISAACSIM_APPLICATION_TEXTURE_TRANSPORT AND LINUX)
        find_path(ISAACSIM_APPLICATION_NODE_INCLUDE_DIR node_api.h
            HINTS "$ENV{ISAACSIM_PIXI_BUILD_PREFIX}/include/node" REQUIRED)
        add_library(isaacsim-application-textures MODULE src/TextureTransport.cpp)
        target_include_directories(isaacsim-application-textures PRIVATE "${ISAACSIM_APPLICATION_NODE_INCLUDE_DIR}")
        target_compile_definitions(isaacsim-application-textures PRIVATE NAPI_VERSION=8)
        set_target_properties(isaacsim-application-textures PROPERTIES
            PREFIX "" SUFFIX ".node" OUTPUT_NAME texture_transport
            LIBRARY_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/textures")
        set(bridge "$<TARGET_FILE:isaacsim-application-textures>")
        add_custom_target(build-isaacsim-application-textures DEPENDS isaacsim-application-textures)
        add_dependencies(stage-isaacsim-application-runtime-payload build-isaacsim-application-textures)
        add_custom_command(TARGET stage-isaacsim-application-runtime-payload POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_if_different "${bridge}" "${runtime_stage}/texture_transport.node")
        install(FILES "${bridge}" DESTINATION "${runtime_install}" COMPONENT isaacsim_application_runtime-python)
    else()
        # Reconfiguring without the bridge must not leave an old developer payload behind.
        file(REMOVE "${runtime_stage}/texture_transport.node")
    endif()
endif()
