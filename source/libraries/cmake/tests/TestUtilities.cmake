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

# Shared assertions for the CMake helper test scripts.

include_guard(GLOBAL)

# Runs COMMAND and fails unless it exits non-zero with output that matches <expected_message>.
# CMake wraps long diagnostics, so runs of whitespace in the output match a single space.
function(isaacsim_test_expect_failure label expected_message)
    cmake_parse_arguments(PARSE_ARGV 2 ARG "" "" "COMMAND")
    if(NOT ARG_COMMAND OR ARG_UNPARSED_ARGUMENTS)
        message(FATAL_ERROR "isaacsim_test_expect_failure(${label}) requires only COMMAND <command> [<arg>...]")
    endif()
    execute_process(
        COMMAND ${ARG_COMMAND}
        RESULT_VARIABLE result
        OUTPUT_VARIABLE output
        ERROR_VARIABLE error
    )
    string(CONCAT combined_output "${output}" "${error}")
    if(result EQUAL 0)
        message(FATAL_ERROR "${label} unexpectedly succeeded:\n${combined_output}")
    endif()
    string(REGEX REPLACE "[ \t\r\n]+" " " normalized_output "${combined_output}")
    if(NOT normalized_output MATCHES "${expected_message}")
        message(FATAL_ERROR "${label} failed without matching '${expected_message}':\n${combined_output}")
    endif()
endfunction()

# Re-runs the calling script with -DTEST_CASE=<test_case> and expects it to fail with <expected_message>.
function(isaacsim_test_expect_case_failure test_case expected_message)
    isaacsim_test_expect_failure("${test_case}" "${expected_message}"
        COMMAND "${CMAKE_COMMAND}" "-DTEST_CASE=${test_case}" -P "${CMAKE_CURRENT_LIST_FILE}"
    )
endfunction()

# Links <link> to the directory <target>: a junction on Windows, a symbolic link elsewhere.
function(isaacsim_test_link_directory link target)
    if(CMAKE_HOST_WIN32)
        file(TO_NATIVE_PATH "${link}" native_link)
        file(TO_NATIVE_PATH "${target}" native_target)
        execute_process(COMMAND cmd /c mklink /J "${native_link}" "${native_target}"
            COMMAND_ERROR_IS_FATAL ANY OUTPUT_QUIET)
    else()
        file(CREATE_LINK "${target}" "${link}" SYMBOLIC)
    endif()
endfunction()
