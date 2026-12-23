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

find_package(Carbonite REQUIRED MODULE)

isaacsim_add_module(
    NAME isaacsim.common.logging
    EXPORT_HEADER isaacsim/common/logging/Export.h
    EXPORT_MACRO ISAACSIM_COMMON_LOGGING_API
    PUBLIC_C_HEADERS
        isaacsim/common/logging/Logging.h
        isaacsim/common/logging/LoggingHost.h
    PUBLIC_CPP_HEADERS
        isaacsim/common/logging/Logging.hpp
        isaacsim/common/logging/details/LogMacros.hpp
    PUBLIC_C_SYMBOLS_FILE abi/c-api.symbols
    SOURCES
        src/CApi.cpp
        src/details/CarboniteBackend.hpp
        src/details/CarboniteBackend.cpp
        src/details/LoggingHostInternal.hpp
        src/Logging.cpp
    PRIVATE_DEPENDENCIES
        carb::static
)

# The SDK is self-contained: consumers receive the exact header-only fmt version used by the public C++ templates.
isaacsim_add_bundled_headers(MODULE isaacsim.common.logging
    DIRECTORY fmt
    REQUIRED_HEADER format.h
    LICENSE "${ISAACSIM_LIBRARIES_DIR}/licenses/fmt-LICENSE.rst"
    LICENSE_NAME fmt-LICENSE.txt
)
target_compile_definitions(isaacsim-common-logging PUBLIC FMT_HEADER_ONLY=1)

target_compile_definitions(isaacsim-common-logging PRIVATE
    CARB_STATIC_PLUGIN_BUILD=1
    CARB_PLUGIN_CLIENT_NAME=isaacsim_common_logging
    carb_ErrorApi=carb_ErrorApi_latest
    carb_Framework=carb_Framework_latest
    carb_filesystem_IFileSystem=carb_filesystem_IFileSystem_latest
    carb_logging_ILogging=carb_logging_ILogging_latest
)
if(LINUX)
    target_link_options(isaacsim-common-logging PRIVATE "-Wl,--exclude-libs,ALL")
endif()

isaacsim_add_cpp_tests(
    MODULE isaacsim.common.logging
    SOURCES
        tests/cpp/Logging.cpp
    LABELS
        threading
)

isaacsim_add_c_tests(
    MODULE isaacsim.common.logging
    SOURCES
        tests/c/Logging.cpp
)

if(BUILD_TESTING)
    # Mirrors isaacsim_add_cpp_tests for a test that needs a process of its own.
    function(_isaacsim_common_logging_add_isolated_test test_target source)
        isaacsim_get_module_names(isaacsim.common.logging module_target module_alias module_path module_output_dir)
        add_executable(${test_target} "${_ISAACSIM_DOCTEST_MAIN_SOURCE}" ${source})
        isaacsim_apply_build_options(${test_target})
        target_compile_features(${test_target} PRIVATE cxx_std_17)
        target_link_libraries(${test_target} PRIVATE ${module_target} doctest::doctest)
        target_include_directories(${test_target} PRIVATE "${ISAACSIM_LIBRARIES_DIR}/testing/cpp")
        set_target_properties(${test_target} PROPERTIES
            RUNTIME_OUTPUT_DIRECTORY "${module_output_dir}/tests"
            BUILD_RPATH "${module_output_dir}/lib"
        )
        isaacsim_stage_windows_test_runtime(${test_target} ${module_target})
        add_test(NAME ${test_target} COMMAND ${test_target})
        set_tests_properties(${test_target} PROPERTIES
            LABELS "unit;cpp;isaacsim.common.logging"
            TIMEOUT 30
        )
        isaacsim_configure_windows_test_environment(${test_target} "${module_output_dir}")
    endfunction()

    # Host selection is process-wide and permanent, so it needs a separate executable.
    _isaacsim_common_logging_add_isolated_test(tests-host-isaacsim-common-logging tests/cpp/Host.cpp)
    # ELF symbol interposition lets the executable inject failure into the shared library's allocation.
    if(LINUX)
        _isaacsim_common_logging_add_isolated_test(
            tests-allocation-isaacsim-common-logging tests/cpp/AllocationFailure.cpp)
    endif()
    # The host test borrows a Carbonite ILogging table and submits from a second thread.
    target_compile_definitions(tests-host-isaacsim-common-logging PRIVATE
        carb_logging_ILogging=carb_logging_ILogging_latest
    )
    target_include_directories(tests-host-isaacsim-common-logging SYSTEM PRIVATE
        "$<TARGET_PROPERTY:carb::static,INTERFACE_INCLUDE_DIRECTORIES>"
    )
    target_link_libraries(tests-host-isaacsim-common-logging PRIVATE Threads::Threads)
    set_property(TEST tests-host-isaacsim-common-logging APPEND PROPERTY LABELS threading)

    set_tests_properties(tests-c-isaacsim-common-logging PROPERTIES
        LABELS "unit;c;integration;backend;isaacsim.common.logging"
        PASS_REGULAR_EXPRESSION "\\[isaacsim.test.c\\] isaacsim-c-report-probe"
    )
    add_test(
        NAME tests-c-report-isaacsim-common-logging
        COMMAND $<TARGET_FILE:tests-c-isaacsim-common-logging>
            "--test-case=Report writes to standard output and submits to Carbonite"
    )
    set_tests_properties(tests-c-report-isaacsim-common-logging PROPERTIES
        LABELS "unit;c;integration;stdout;isaacsim.common.logging"
        PASS_REGULAR_EXPRESSION "\\[isaacsim.test.c\\] isaacsim-c-report-probe"
    )
    add_test(
        NAME tests-carbonite-backend-isaacsim-common-logging
        COMMAND $<TARGET_FILE:tests-isaacsim-common-logging>
            "--test-case=First submission initializes the standalone Carbonite backend"
    )
    string(CONCAT isaacsim_logging_output_test_pattern
        "\\[[0-9][0-9]*ms\\] "
        "\\[Warning\\] \\[isaacsim.test.backend\\] isaacsim-carbonite-backend-probe"
    )
    set_tests_properties(tests-carbonite-backend-isaacsim-common-logging PROPERTIES
        LABELS "integration;backend;isaacsim.common.logging"
        PASS_REGULAR_EXPRESSION "${isaacsim_logging_output_test_pattern}"
    )
    add_test(
        NAME tests-report-isaacsim-common-logging
        COMMAND $<TARGET_FILE:tests-isaacsim-common-logging>
            "--test-case=Report writes to standard output and submits to Carbonite"
    )
    set_tests_properties(tests-report-isaacsim-common-logging PROPERTIES
        LABELS "unit;integration;stdout;isaacsim.common.logging"
        PASS_REGULAR_EXPRESSION "\\[isaacsim.test.report\\] isaacsim-cpp-formatted-result-42"
    )
    if(WIN32)
        foreach(test_name IN ITEMS
            tests-c-report-isaacsim-common-logging
            tests-carbonite-backend-isaacsim-common-logging
            tests-report-isaacsim-common-logging
        )
            set_property(TEST ${test_name} APPEND PROPERTY
                ENVIRONMENT_MODIFICATION
                    "PATH=path_list_prepend:$<TARGET_FILE_DIR:isaacsim-common-logging>"
            )
        endforeach()
    endif()
endif()

isaacsim_add_nanobind(
    MODULE isaacsim.common.logging
    SOURCES bindings/python/Bindings.cpp
)

isaacsim_add_python_tests(
    MODULE isaacsim.common.logging
    REQUIRES_BINDINGS
    LABELS
        threading
)
