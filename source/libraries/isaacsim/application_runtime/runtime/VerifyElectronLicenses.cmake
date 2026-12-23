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

# Keep this callable with cmake -P so missing, empty and stale notices can be tested without a full build.
foreach(name IN ITEMS LICENSE LICENSES.chromium.html version)
    if(name STREQUAL "LICENSE")
        set(snapshot_name Electron-LICENSE.txt)
    elseif(name STREQUAL "version")
        set(snapshot_name electron-version.txt)
    elseif(WIN32 AND name STREQUAL "LICENSES.chromium.html")
        set(snapshot_name "windows/LICENSES.chromium.html")
    else()
        set(snapshot_name "${name}")
    endif()
    set(upstream "${electron_dist}/${name}")
    set(snapshot "${electron_license_dir}/${snapshot_name}")
    foreach(path IN ITEMS "${upstream}" "${snapshot}")
        if(NOT EXISTS "${path}" OR IS_DIRECTORY "${path}")
            message(FATAL_ERROR "Electron license input is missing: ${path}")
        endif()
        file(SIZE "${path}" size)
        if(size EQUAL 0)
            message(FATAL_ERROR "Electron license input is empty: ${path}")
        endif()
    endforeach()
    file(SHA256 "${upstream}" upstream_hash)
    file(SHA256 "${snapshot}" snapshot_hash)
    if(NOT upstream_hash STREQUAL snapshot_hash)
        message(FATAL_ERROR
            "Electron license snapshot differs from runtime: ${name}. "
            "Review and refresh application_runtime/licenses for this Electron distribution.")
    endif()
endforeach()
