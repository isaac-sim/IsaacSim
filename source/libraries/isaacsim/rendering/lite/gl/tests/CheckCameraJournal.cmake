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

cmake_minimum_required(VERSION 3.26...4.3)

if(NOT DEFINED TEST_EXECUTABLE OR NOT EXISTS "${TEST_EXECUTABLE}")
    message(FATAL_ERROR "TEST_EXECUTABLE must name the built OpenGL test executable")
endif()

function(check_camera_journal_modes test_case expected_full expected_incremental)
    execute_process(
        COMMAND "${CMAKE_COMMAND}" -E env OVR_PROFILE_NATIVE_PHASES=1 "${TEST_EXECUTABLE}" "--test-case=${test_case}"
        RESULT_VARIABLE result
        OUTPUT_VARIABLE output
        ERROR_VARIABLE diagnostics
        TIMEOUT 60
    )
    if(NOT "${result}" STREQUAL "0")
        message(FATAL_ERROR "${test_case} failed (${result}):\n${output}\n${diagnostics}")
    endif()

    # The provider core reports each render as a physics journal step (OVRJOURNAL ... entries=) or as the scene change
    # it read (OVRSCENECHANGE): full reads rebuild the scene; journal, transform and changed-value steps keep it.
    # All counts are required: an absent/renamed/skipped test or missing profiling output must fail.
    string(REGEX MATCHALL "OVRSCENECHANGE ordinal=[0-9]+ mode=full " full_steps "${diagnostics}")
    string(REGEX MATCHALL "OVRJOURNAL ordinal=[0-9]+ entries=|OVRSCENECHANGE ordinal=[0-9]+ mode=(transform|delta) "
        incremental_steps "${diagnostics}")
    list(LENGTH full_steps full_count)
    list(LENGTH incremental_steps incremental_count)
    if(NOT full_count EQUAL expected_full OR NOT incremental_count EQUAL expected_incremental)
        message(FATAL_ERROR
            "${test_case}: expected ${expected_full} full and ${expected_incremental} incremental renders, got "
            "${full_count} and ${incremental_count}.\n${output}\n${diagnostics}"
        )
    endif()
endfunction()

# The full renders include the fresh twin renders each comparison takes.
check_camera_journal_modes("Camera navigation remains coherent across physics journal frames" 20 14)

check_camera_journal_modes("Mixed camera hierarchies stay incremental and match a full rebuild" 12 12)
