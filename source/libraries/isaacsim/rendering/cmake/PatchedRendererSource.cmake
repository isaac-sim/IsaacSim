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

# Copy the unmodified renderer source into the build tree and apply patches/series there, at configure time.
# The copy is redone only when a source file, the series or a patch changes, and files whose patched content is
# unchanged keep their timestamps, so a reconfigure rebuilds only what the patches changed.
function(rendering_patch_source source_dir patch_dir output_dir)
    find_package(Git REQUIRED)
    file(GLOB_RECURSE source_files RELATIVE "${source_dir}" CONFIGURE_DEPENDS "${source_dir}/*")
    list(SORT source_files)
    file(STRINGS "${patch_dir}/series" patches REGEX "^[^#]")
    set(inputs "${patch_dir}/series")
    foreach(patch IN LISTS patches)
        list(APPEND inputs "${patch_dir}/${patch}")
    endforeach()
    # The glob reconfigures when files appear or disappear; these reconfigure when a file's content changes.
    list(TRANSFORM source_files PREPEND "${source_dir}/" OUTPUT_VARIABLE source_paths)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${inputs} ${source_paths})

    set(manifest "")
    foreach(input IN LISTS inputs)
        file(SHA256 "${input}" digest)
        string(APPEND manifest "${input} ${digest}\n")
    endforeach()
    foreach(file IN LISTS source_files)
        file(SHA256 "${source_dir}/${file}" digest)
        string(APPEND manifest "${file} ${digest}\n")
    endforeach()
    string(SHA256 manifest_digest "${manifest}")
    set(stamp "${output_dir}.stamp")
    if(EXISTS "${stamp}" AND IS_DIRECTORY "${output_dir}")
        file(READ "${stamp}" previous_digest)
        if(previous_digest STREQUAL manifest_digest)
            return()
        endif()
    endif()

    message(STATUS "Applying renderer source patches to ${output_dir}")
    set(staging "${output_dir}.staging")
    file(REMOVE_RECURSE "${staging}")
    file(MAKE_DIRECTORY "${staging}")
    file(COPY "${source_dir}/" DESTINATION "${staging}")
    # Inside a repository, git apply skips paths outside the current directory without failing; the build tree usually
    # is inside one, so stop repository discovery at the staging directory.
    get_filename_component(staging_parent "${staging}" DIRECTORY)
    foreach(patch IN LISTS patches)
        execute_process(
            COMMAND "${CMAKE_COMMAND}" -E env "GIT_CEILING_DIRECTORIES=${staging_parent}"
                "${GIT_EXECUTABLE}" apply --whitespace=nowarn "${patch_dir}/${patch}"
            WORKING_DIRECTORY "${staging}"
            RESULT_VARIABLE result
            ERROR_VARIABLE error)
        if(NOT result EQUAL 0)
            message(FATAL_ERROR "Renderer source patch ${patch} does not apply to ${source_dir}:\n${error}")
        endif()
    endforeach()

    file(GLOB_RECURSE patched_files RELATIVE "${staging}" "${staging}/*")
    file(GLOB_RECURSE previous_files RELATIVE "${output_dir}" "${output_dir}/*")
    foreach(file IN LISTS previous_files)
        if(NOT file IN_LIST patched_files)
            file(REMOVE "${output_dir}/${file}")
        endif()
    endforeach()
    foreach(file IN LISTS patched_files)
        get_filename_component(directory "${output_dir}/${file}" DIRECTORY)
        file(MAKE_DIRECTORY "${directory}")
        file(COPY_FILE "${staging}/${file}" "${output_dir}/${file}" ONLY_IF_DIFFERENT)
    endforeach()
    file(REMOVE_RECURSE "${staging}")
    file(WRITE "${stamp}" "${manifest_digest}")
endfunction()
