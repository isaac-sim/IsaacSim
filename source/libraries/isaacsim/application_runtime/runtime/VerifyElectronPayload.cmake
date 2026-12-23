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

if(WIN32)
    set(electron_executable electron.exe)
elseif(APPLE)
    message(FATAL_ERROR "Desktop wheels currently support Linux and Windows; macOS bundles need separate packaging")
else()
    set(electron_executable electron)
endif()
set(required_payload ${electron_executable} LICENSE LICENSES.chromium.html version
    chrome_100_percent.pak chrome_200_percent.pak icudtl.dat resources.pak
    v8_context_snapshot.bin locales/en-US.pak resources/default_app.asar)
if(WIN32)
    list(APPEND required_payload ffmpeg.dll d3dcompiler_47.dll dxcompiler.dll dxil.dll
        vk_swiftshader.dll vulkan-1.dll vk_swiftshader_icd.json)
else()
    list(APPEND required_payload chrome_crashpad_handler chrome-sandbox libffmpeg.so
        libvk_swiftshader.so libvulkan.so.1 vk_swiftshader_icd.json)
endif()
foreach(required IN LISTS required_payload)
    if(NOT EXISTS "${electron_dist}/${required}" OR IS_DIRECTORY "${electron_dist}/${required}")
        message(FATAL_ERROR "ISAACSIM_ELECTRON_DIST is missing ${required}: ${electron_dist}")
    endif()
    file(SIZE "${electron_dist}/${required}" payload_size)
    if(payload_size EQUAL 0)
        message(FATAL_ERROR "Electron payload is empty: ${required}")
    endif()
endforeach()
file(READ "${CMAKE_CURRENT_LIST_DIR}/../package.json" runtime_metadata)
string(JSON expected_electron_version GET "${runtime_metadata}" electronVersion)
file(READ "${electron_dist}/version" electron_version)
string(STRIP "${electron_version}" electron_version)
if(NOT electron_version STREQUAL expected_electron_version)
    message(FATAL_ERROR "Desktop packaging requires Electron ${expected_electron_version}, found ${electron_version}")
endif()
set(electron_license_dir "${CMAKE_CURRENT_LIST_DIR}/../licenses")
include("${CMAKE_CURRENT_LIST_DIR}/VerifyElectronLicenses.cmake")
