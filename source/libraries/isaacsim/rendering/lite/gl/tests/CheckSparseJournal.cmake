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

# The render modes the provider core reports, one per render, in order: a physics journal step (OVRJOURNAL ...
# entries=) is "incremental", as are transform and changed-value reads (OVRSCENECHANGE mode=transform or delta); full
# reads rebuild the scene, and unchanged frames read nothing.
function(render_modes diagnostics out)
    string(REGEX MATCHALL "OVRJOURNAL ordinal=[0-9]+ entries=|OVRSCENECHANGE ordinal=[0-9]+ mode=[a-z]+ " lines
        "${diagnostics}")
    set(modes)
    foreach(line IN LISTS lines)
        if(line MATCHES "^OVRJOURNAL" OR line MATCHES "mode=(transform|delta) $")
            list(APPEND modes incremental)
        else()
            string(REGEX REPLACE "OVRSCENECHANGE ordinal=[0-9]+ mode=([a-z]+) " "\\1" mode "${line}")
            list(APPEND modes "${mode}")
        endif()
    endforeach()
    set(${out} "${modes}" PARENT_SCOPE)
endfunction()

function(check_modes test_case)
    set(expected_modes ${ARGN})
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
    render_modes("${diagnostics}" actual_modes)
    if(NOT "${actual_modes}" STREQUAL "${expected_modes}")
        message(FATAL_ERROR
            "${test_case}: expected render modes ${expected_modes}, got ${actual_modes}.\n${output}\n${diagnostics}"
        )
    endif()
endfunction()

# Count the complete reads (OVRSCENEACQUIRE), including those whose snapshot diff then renders as a delta, of the
# subcases of a test case that the filters select, one per level. They must run, alone, and every window must fold its
# values into the mirror (no fold_refused), so the frames come from the windows' reads rather than a complete pull.
function(check_acquisitions test_case expected)
    set(subcase_filters)
    foreach(subcase IN LISTS ARGN)
        list(APPEND subcase_filters "--subcase=${subcase}")
    endforeach()
    execute_process(
        COMMAND "${CMAKE_COMMAND}" -E env OVR_PROFILE_NATIVE_PHASES=1 "${TEST_EXECUTABLE}" "--test-case=${test_case}"
                ${subcase_filters} --success
        RESULT_VARIABLE result
        OUTPUT_VARIABLE output
        ERROR_VARIABLE diagnostics
        TIMEOUT 60
    )
    if(NOT "${result}" STREQUAL "0")
        message(FATAL_ERROR "${test_case} / ${ARGN} failed (${result}):\n${output}\n${diagnostics}")
    endif()
    if(NOT output MATCHES "test cases: *1 \\| *1 passed")
        message(FATAL_ERROR "${test_case} / ${ARGN} did not run:\n${output}")
    endif()
    # doctest names the innermost subcase that ran.
    if(ARGN)
        list(GET ARGN -1 innermost)
        string(FIND "${output}" "${innermost}" subcase_ran)
        if(subcase_ran EQUAL -1)
            message(FATAL_ERROR "${test_case} / ${ARGN} did not run:\n${output}")
        endif()
    endif()
    if(diagnostics MATCHES "fold_refused")
        message(FATAL_ERROR "${test_case} / ${ARGN}: a window refused its fold:\n${diagnostics}")
    endif()
    string(REGEX MATCHALL "OVRSCENEACQUIRE ordinal=" acquisitions "${diagnostics}")
    list(LENGTH acquisitions actual)
    if(NOT actual EQUAL expected)
        message(FATAL_ERROR
            "${test_case} / ${ARGN}: expected ${expected} complete reads, got ${actual}.\n${output}\n${diagnostics}")
    endif()
endfunction()

# Each comparison with a fresh twin stage adds a full render. "Sparse physics journals preserve authored edits across
# scheduler gaps" still fails in the OpenGL test suite and is left out until it passes, so no sequence here comes from a
# failing render.
check_modes("Journal descendants respect reset boundaries and authored changes"
    full incremental full incremental full incremental full incremental full incremental full incremental full
    incremental full incremental full
)
check_modes("Authored poses remain incremental between physics journal activations"
    full incremental full incremental full incremental full incremental full incremental full incremental full
    incremental full incremental full incremental full incremental full full incremental full incremental full
    incremental full incremental full incremental full incremental full incremental full incremental full incremental
    full incremental full
)
check_modes("Unsupported authored edits between physics activations retain full discovery"
    full incremental full full full incremental full full full incremental incremental full full incremental
    incremental full full incremental full full full incremental full full
)
check_modes("A full rebuild preserves a teleport newer than the physics journal"
    full incremental full full full incremental full full
)
check_modes("Sparse journals combine coherent canonical transform aliases"
    full incremental full incremental full incremental full incremental full incremental full full full incremental full
)
check_modes("Descendant poses after physics journals preserve newer authority"
    full incremental incremental full full incremental incremental full
)
check_modes("Follows continuous producer poses published with transform journals"
    full incremental incremental incremental full
)
check_modes("Certified journal windows move instance proxy bodies like a new renderer"
    full unchanged incremental incremental incremental full
)
check_modes("A prototype transform change leaves its instances where their proxies' worlds place them"
    full incremental full
)
check_modes("An instance root move after a prototype transform change moves its proxies like a new renderer"
    full incremental incremental full full
)

execute_process(
    COMMAND "${CMAKE_COMMAND}" -E env OVR_TRANSFORM_JOURNAL=0 OVR_PROFILE_NATIVE_PHASES=1 "${TEST_EXECUTABLE}"
            "--test-case=Journal bodies with published poses stay on the change window"
    RESULT_VARIABLE covered_result
    OUTPUT_VARIABLE covered_output
    ERROR_VARIABLE covered_diagnostics
    TIMEOUT 60
)
render_modes("${covered_diagnostics}" covered_modes)
if(NOT "${covered_result}" STREQUAL "0" OR NOT "${covered_modes}" STREQUAL "full;incremental;full")
    message(FATAL_ERROR
        "Covered journal windows: expected full;incremental;full, got ${covered_modes} (${covered_result}).\n"
        "${covered_output}\n${covered_diagnostics}"
    )
endif()

# A window that its stage input record certifies complete in range history reads only its history. The renderer reads
# the stage completely when it starts, and for the first window, whose record is the stage's first; the fresh renderer
# reads it once more. A write without range history in each window makes each of them reread the stage instead; a
# rendered frame, a write of no scene input, does not.
check_acquisitions("A window complete in range history renders its value edits like a new renderer" 3
    "following the renderer's previous step")
check_acquisitions("A window complete in range history renders its value edits like a new renderer" 3
    "with the renderer's frame in the window")
check_acquisitions("A window complete in range history renders its value edits like a new renderer" 5
    "with a write without range history in the window")
# Each of the eight frames compares with a fresh renderer, and the renderer reads the stage when it starts and on the five
# frames that change structure: the record's first appearance, the world state's first value after it, the clone, the
# clone's first value and the removal. The other three frames read only their changes, under every notification contract
# and also without standard updates.
foreach(contract IN ITEMS "complete stage notifications" "a large scene whose automatic contract trusts notifications"
                          "incomplete stage notifications")
    foreach(updates IN ITEMS "after the standard update of each frame" "without standard updates")
        check_acquisitions("Frames follow a clone with its edits and removal like a new renderer" 14 "${contract}"
            "${updates}")
    endforeach()
endforeach()
# The first window reads the stage for its record's first appearance; the next two take the declared journal path.
check_acquisitions("Certified journal windows move instance proxy bodies like a new renderer" 3)
# So do the windows of several bodies, or, with declarations off, each of their two journal windows reads the stage
# completely instead.
check_acquisitions("Certified journal windows move several bodies and the instances below them like a new renderer" 3
    "declared from the journal")
check_acquisitions("Certified journal windows move several bodies and the instances below them like a new renderer" 5
    "read completely when declarations are off")
