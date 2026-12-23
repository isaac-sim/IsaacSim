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

# Compiles small translation units against the profiling macros in both instrumentation modes. Correct use must
# compile without warnings; misuse (missing or empty name, unbraced body, wrong name or modes type) must fail in both
# modes with the expected diagnostic.

if(NOT COMPILER OR NOT INCLUDE_DIRECTORIES OR NOT WORK_DIRECTORY)
    message(FATAL_ERROR "Profiling macro contract inputs were not provided")
endif()
string(REPLACE "|" ";" include_directories "${INCLUDE_DIRECTORIES}")
list(REMOVE_ITEM include_directories "")
list(REMOVE_DUPLICATES include_directories)

string(CONCAT header
    "#include <isaacsim/common/profiling/Profiling.hpp>\n"
    "#include <string>\n"
    "#include <utility>\n"
    "struct Packed\n{\n    unsigned bits : 8;\n};\n"
    "enum class ScopedModes\n{\n    eNvtx = 4\n};\n"
)
# Each case body declares its function-local category, then uses the region macro.
set(category "    ISAACSIM_PROFILE_CATEGORY(category, \"isaacsim.test\");\n")
set(region "ISAACSIM_PROFILE_REGION(category, OVPC_INSTRUMENT_NVTX")
# Locals that only feed the modes or name must stay used when instrumentation is compiled out.
string(CONCAT accepted
    "void f(const char* p)\n{\n${category}"
    "    ${region}, \"a\"); ${region}, \"b\");\n"
    "    {\n        ${region}, \"c\");\n    }\n"
    "    const char* label = p;\n    ${region}, label);\n"
    "    const unsigned modes = OVPC_INSTRUMENT_NVTX;\n    ISAACSIM_PROFILE_REGION(category, modes, \"d\");\n"
    "    const Packed packed{ OVPC_INSTRUMENT_NVTX };\n    ISAACSIM_PROFILE_REGION(category, packed.bits, \"e\");\n"
    "    ${region}, std::string{ \"operation\", 9 });\n    ${region}, __func__);\n"
    "    const auto [boundModes, boundName] = std::pair<unsigned, const char*>{ OVPC_INSTRUMENT_NVTX, p };\n"
    "    ISAACSIM_PROFILE_REGION(category, boundModes, boundName);\n"
    "    auto nested = [&]()\n    {\n        ${region}, label);\n    };\n    nested();\n}\n"
)

# Each rejected case must fail through the guard or argument check, matched by its diagnostic.
set(rejected_cases)
function(add_rejected_case name statement diagnostic)
    if(ARGC GREATER 3)
        message(FATAL_ERROR "Rejected profiling macro case ${name} has extra arguments: ${ARGN}")
    endif()
    if(diagnostic STREQUAL "")
        message(FATAL_ERROR "Rejected profiling macro case ${name} has no expected diagnostic")
    endif()
    if(name STREQUAL "accepted" OR name IN_LIST rejected_cases)
        message(FATAL_ERROR "Rejected profiling macro case name ${name} is reserved or already used")
    endif()
    list(APPEND rejected_cases "${name}")
    set(rejected_cases "${rejected_cases}" PARENT_SCOPE)
    set(rejected_body_${name} "void f(bool b)\n{\n${category}${statement}}\n" PARENT_SCOPE)
    set(rejected_diagnostic_${name} "${diagnostic}" PARENT_SCOPE)
endfunction()
set(name_guard "requires a name")
set(scope_guard "isaacsim_profile_region_requires_braced_scope_")
add_rejected_case(no-name "    ${region});\n" "${name_guard}")
add_rejected_case(empty-name "    ${region}, );\n" "${name_guard}")
add_rejected_case(unbraced-if "    if (b)\n        ${region}, \"a\");\n" "${scope_guard}")
add_rejected_case(unbraced-else "    if (b)\n    {\n    }\n    else\n        ${region}, \"a\");\n" "${scope_guard}")
add_rejected_case(unbraced-for "    for (int i = 0; i < 1; ++i)\n        ${region}, \"a\");\n" "${scope_guard}")
add_rejected_case(wrong-name-type "    ${region}, 42);\n" "ProfilingName")
add_rejected_case(wrong-modes-type
    "    ISAACSIM_PROFILE_REGION(category, ScopedModes::eNvtx, \"a\");\n"
    "ScopedModes[^\n]*uint32_t|uint32_t[^\n]*ScopedModes"
)

if(COMPILER_FRONTEND STREQUAL "MSVC" OR COMPILER_ID STREQUAL "MSVC")
    set(syntax_only /nologo /std:c++17 /EHsc /Zs)
    set(strict /W4 /WX)
    set(define_flag /D)
    set(include_flag /I)
else()
    # Without source snippets, the expected text can only come from the diagnostic itself.
    if(COMPILER_ID MATCHES "Clang")
        set(syntax_only -std=c++17 -fsyntax-only -fno-caret-diagnostics)
    else()
        set(syntax_only -std=c++17 -fsyntax-only -fno-diagnostics-show-caret)
    endif()
    set(strict -Wall -Wextra -Wpedantic -Werror)
    set(define_flag -D)
    set(include_flag -I)
endif()
set(include_arguments)
foreach(directory IN LISTS include_directories)
    list(APPEND include_arguments "${include_flag}${directory}")
endforeach()

file(MAKE_DIRECTORY "${WORK_DIRECTORY}")

# Collector headers from another major or minor version, searched first, must fail the version pin.
find_file(collector_header ovperf_collector/ovperf_collector.h
    PATHS ${include_directories} NO_DEFAULT_PATH NO_CACHE REQUIRED
)
get_filename_component(collector_header_directory "${collector_header}" DIRECTORY)
file(READ "${collector_header}" collector_header_text)
foreach(component IN ITEMS major minor)
    string(TOUPPER "${component}" component_macro)
    set(skewed_root "${WORK_DIRECTORY}/skewed-collector-${component}")
    file(COPY "${collector_header_directory}/" DESTINATION "${skewed_root}/ovperf_collector")
    string(REGEX REPLACE "#define OVPC_VERSION_${component_macro} [0-9]+" "#define OVPC_VERSION_${component_macro} 999"
        skewed_header_text "${collector_header_text}"
    )
    if(skewed_header_text STREQUAL collector_header_text)
        message(FATAL_ERROR "Unable to change OVPC_VERSION_${component_macro} in ${collector_header}")
    endif()
    file(WRITE "${skewed_root}/ovperf_collector/ovperf_collector.h" "${skewed_header_text}")
    add_rejected_case(collector-${component}-skew "    ${region}, \"a\");\n" "differ from the major/minor version")
    set(rejected_includes_collector-${component}-skew "${include_flag}${skewed_root}")
endforeach()
set(failures "")
foreach(enabled IN ITEMS 0 1)
    foreach(test_case IN ITEMS accepted ${rejected_cases})
        if(test_case STREQUAL "accepted")
            set(body "${accepted}")
            set(expect_success TRUE)
            set(flags ${strict})
        else()
            set(body "${rejected_body_${test_case}}")
            set(expect_success FALSE)
            set(flags)
        endif()
        set(source "${WORK_DIRECTORY}/${test_case}-${enabled}.cpp")
        file(WRITE "${source}" "${header}${body}")
        execute_process(
            COMMAND "${COMPILER}" ${syntax_only} ${flags} "${define_flag}OVPC_ENABLE_INSTRUMENTATION=${enabled}"
                ${rejected_includes_${test_case}} ${include_arguments} "${source}"
            RESULT_VARIABLE result
            OUTPUT_VARIABLE output
            ERROR_VARIABLE output
        )
        if(NOT result MATCHES "^[0-9]+$")
            message(FATAL_ERROR "Could not run ${COMPILER}: ${result}")
        endif()
        # Keep the raw output beside the source; FATAL_ERROR rewraps long lines.
        set(log "${WORK_DIRECTORY}/${test_case}-${enabled}.log")
        file(WRITE "${log}" "${output}")
        if(expect_success AND NOT result EQUAL 0)
            string(APPEND failures
                "${test_case} (OVPC_ENABLE_INSTRUMENTATION=${enabled}) failed to compile; see ${log}\n"
            )
        elseif(NOT expect_success AND result EQUAL 0)
            string(APPEND failures "${test_case} (OVPC_ENABLE_INSTRUMENTATION=${enabled}) compiled but must not\n")
        elseif(NOT expect_success AND NOT output MATCHES "${rejected_diagnostic_${test_case}}")
            string(APPEND failures
                "${test_case} (OVPC_ENABLE_INSTRUMENTATION=${enabled}) failed (result ${result}) "
                "without '${rejected_diagnostic_${test_case}}'; see ${log}\n"
            )
        endif()
    endforeach()
endforeach()

if(NOT failures STREQUAL "")
    message(FATAL_ERROR "${failures}")
endif()
