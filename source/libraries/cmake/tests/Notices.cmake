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

include("${CMAKE_CURRENT_LIST_DIR}/TestUtilities.cmake")

set(test_root "${CMAKE_CURRENT_BINARY_DIR}/notices-test")
file(REMOVE_RECURSE "${test_root}")
file(MAKE_DIRECTORY "${test_root}/source/licenses/sub")
file(WRITE "${test_root}/source/licenses/a-LICENSE.txt" "a\n")
file(WRITE "${test_root}/source/licenses/b-LICENSE.txt" "b\n")
# A fake OmniClient package and a plugin tree whose library carries its build string.
set(omniclient_build "2.75.1-release.7540+gl.d3c5c5b8")
file(MAKE_DIRECTORY "${test_root}/deps/omni_client_library/include"
    "${test_root}/deps/omni_client_library/PACKAGE-LICENSES")
file(WRITE "${test_root}/deps/omni_client_library/include/OmniClientVersion.h"
    "#define OMNICLIENT_BUILD_STRING \"${omniclient_build}\"\n")
foreach(extension IN ITEMS txt zip)
    file(WRITE "${test_root}/deps/omni_client_library/PACKAGE-LICENSES/omniverse client library-LICENSES.${extension}"
        "omniclient\n")
endforeach()
file(WRITE "${test_root}/source/CMakeLists.txt" [=[
cmake_minimum_required(VERSION 3.26...4.3)
project(Notices NONE)
include("${HELPER_DIR}/IsaacSimModuleCore.cmake")
include("${HELPER_DIR}/IsaacSimPackage.cmake")
set(CMAKE_INSTALL_DATADIR share)
set(ISAACSIM_TARGET_DEPS_DIR "${DEPS_DIR}")
set(CMAKE_SHARED_LIBRARY_SUFFIX .so)
set_property(GLOBAL PROPERTY ISAACSIM_GROUP_NAMES "notices;bundler")
set(licenses "${CMAKE_CURRENT_SOURCE_DIR}/licenses")
# Each case authors its own plugin tree.
set(plugins "${CMAKE_CURRENT_BINARY_DIR}/plugins")
file(MAKE_DIRECTORY "${plugins}/omni.client.lib")

if(TEST_CASE STREQUAL "valid")
    isaacsim_add_notice(GROUP notices RUNTIME PYTHON FILE "${licenses}/a-LICENSE.txt")
    # The same file through another spelling is the same declaration.
    isaacsim_add_notice(GROUP notices RUNTIME FILE "${licenses}/sub/../a-LICENSE.txt")
    isaacsim_add_notice(GROUP notices DEVELOPMENT FILE "${licenses}/b-LICENSE.txt" NAME "b renamed.txt")
    get_property(runtime_names GLOBAL PROPERTY ISAACSIM_GROUP_notices_RUNTIME_NOTICE_NAMES)
    get_property(python_names GLOBAL PROPERTY ISAACSIM_GROUP_notices_PYTHON_NOTICE_NAMES)
    get_property(development_names GLOBAL PROPERTY ISAACSIM_GROUP_notices_DEVELOPMENT_NOTICE_NAMES)
    if(NOT runtime_names STREQUAL "a-LICENSE.txt" OR NOT python_names STREQUAL "a-LICENSE.txt"
       OR NOT development_names STREQUAL "b renamed.txt")
        message(FATAL_ERROR "Unexpected notices: ${runtime_names} | ${python_names} | ${development_names}")
    endif()
    _isaacsim_install_notices(notices RUNTIME notices-runtime)
    _isaacsim_install_notices(notices DEVELOPMENT notices-development)
    _isaacsim_install_notices(notices PYTHON notices-python notices-python-variant)
elseif(TEST_CASE STREQUAL "omniclient")
    file(WRITE "${plugins}/omni.client.lib/libomniclient.so"
        "${OMNICLIENT_BUILD}\n")
    isaacsim_add_bundled_omniclient_notices(GROUP bundler PLUGINS "${plugins}")
    get_property(names GLOBAL PROPERTY ISAACSIM_GROUP_bundler_RUNTIME_NOTICE_NAMES)
    if(NOT names STREQUAL "OmniClient-LICENSES.txt;OmniClient-LICENSES.zip")
        message(FATAL_ERROR "Unexpected OmniClient notices: ${names}")
    endif()
elseif(TEST_CASE STREQUAL "no-omniclient")
    isaacsim_add_bundled_omniclient_notices(GROUP bundler PLUGINS "${CMAKE_CURRENT_SOURCE_DIR}/licenses")
    get_property(names GLOBAL PROPERTY ISAACSIM_GROUP_bundler_RUNTIME_NOTICE_NAMES)
    if(names)
        message(FATAL_ERROR "A plugin tree without OmniClient declared notices: ${names}")
    endif()
elseif(TEST_CASE STREQUAL "omniclient-mismatch")
    file(WRITE "${plugins}/omni.client.lib/libomniclient.so"
        "2.74.0-release.7316+gl.ec99a64b\n")
    isaacsim_add_bundled_omniclient_notices(GROUP bundler PLUGINS "${plugins}")
elseif(TEST_CASE STREQUAL "omniclient-twice")
    file(MAKE_DIRECTORY "${plugins}/other")
    foreach(directory IN ITEMS omni.client.lib other)
        file(WRITE "${plugins}/${directory}/libomniclient.so" "${OMNICLIENT_BUILD}\n")
    endforeach()
    isaacsim_add_bundled_omniclient_notices(GROUP bundler PLUGINS "${plugins}")
elseif(TEST_CASE STREQUAL "unknown-argument")
    isaacsim_add_notice(GROUP notices RUNTIME FILE "${licenses}/a-LICENSE.txt" COMPONENT other)
elseif(TEST_CASE STREQUAL "missing-group")
    isaacsim_add_notice(RUNTIME FILE "${licenses}/a-LICENSE.txt")
elseif(TEST_CASE STREQUAL "no-package")
    isaacsim_add_notice(GROUP notices FILE "${licenses}/a-LICENSE.txt")
elseif(TEST_CASE STREQUAL "unregistered-group")
    isaacsim_add_notice(GROUP elsewhere RUNTIME FILE "${licenses}/a-LICENSE.txt")
elseif(TEST_CASE STREQUAL "missing-file")
    isaacsim_add_notice(GROUP notices RUNTIME FILE "${licenses}/missing.txt")
elseif(TEST_CASE STREQUAL "directory")
    isaacsim_add_notice(GROUP notices RUNTIME FILE "${licenses}/sub")
elseif(TEST_CASE STREQUAL "path-name")
    isaacsim_add_notice(GROUP notices RUNTIME FILE "${licenses}/a-LICENSE.txt" NAME "../a.txt")
elseif(TEST_CASE STREQUAL "dot-name")
    isaacsim_add_notice(GROUP notices RUNTIME FILE "${licenses}/a-LICENSE.txt" NAME "..")
elseif(TEST_CASE STREQUAL "list-name")
    isaacsim_add_notice(GROUP notices RUNTIME FILE "${licenses}/a-LICENSE.txt" NAME "a[1].txt")
elseif(TEST_CASE STREQUAL "conflicting-file")
    isaacsim_add_notice(GROUP notices RUNTIME FILE "${licenses}/a-LICENSE.txt" NAME same.txt)
    isaacsim_add_notice(GROUP notices RUNTIME FILE "${licenses}/b-LICENSE.txt" NAME same.txt)
elseif(TEST_CASE STREQUAL "after-finalize")
    set_property(GLOBAL PROPERTY ISAACSIM_MODULES_FINALIZED TRUE)
    isaacsim_add_notice(GROUP notices RUNTIME FILE "${licenses}/a-LICENSE.txt")
else()
    message(FATAL_ERROR "Unknown case ${TEST_CASE}")
endif()
]=])

set(configure_command "${CMAKE_COMMAND}" -S "${test_root}/source"
    "-DHELPER_DIR=${CMAKE_CURRENT_LIST_DIR}/.." "-DDEPS_DIR=${test_root}/deps"
    "-DOMNICLIENT_BUILD=${omniclient_build}")
foreach(case IN ITEMS valid omniclient no-omniclient)
    execute_process(COMMAND ${configure_command} -B "${test_root}/build-${case}" "-DTEST_CASE=${case}"
        COMMAND_ERROR_IS_FATAL ANY)
endforeach()

# Each package kind installs its notices under share/licenses/<group> with the declared name.
set(installed "${test_root}/installed")
foreach(component IN ITEMS runtime development python python-variant)
    execute_process(COMMAND "${CMAKE_COMMAND}" --install "${test_root}/build-valid"
        --prefix "${installed}/${component}" --component "notices-${component}"
        COMMAND_ERROR_IS_FATAL ANY OUTPUT_QUIET)
endforeach()
foreach(expected IN ITEMS runtime/share/licenses/notices/a-LICENSE.txt
                          "development/share/licenses/notices/b renamed.txt"
                          python/share/licenses/notices/a-LICENSE.txt
                          python-variant/share/licenses/notices/a-LICENSE.txt)
    if(NOT EXISTS "${installed}/${expected}")
        message(FATAL_ERROR "Notice was not installed: ${expected}")
    endif()
endforeach()
file(GLOB_RECURSE runtime_files RELATIVE "${installed}/runtime" "${installed}/runtime/*")
if(NOT runtime_files STREQUAL "share/licenses/notices/a-LICENSE.txt")
    message(FATAL_ERROR "The runtime package carries unexpected notices: ${runtime_files}")
endif()

# Case and expected diagnostic pairs.
set(notice_cases
    omniclient-mismatch "pin the bundled build"
    omniclient-twice "more than one OmniClient library"
    unknown-argument "received unknown arguments"
    missing-group "requires GROUP and FILE"
    no-package "names no package"
    unregistered-group "group is not registered"
    missing-file "notice file does not exist"
    directory "notice file does not exist"
    path-name "must be a plain file name"
    dot-name "must be a plain file name"
    list-name "must be a plain file name"
    conflicting-file "is declared from both"
    after-finalize "must precede isaacsim_finalize_modules"
)
while(notice_cases)
    list(POP_FRONT notice_cases case expected)
    isaacsim_test_expect_failure("Notice case ${case}" "${expected}"
        COMMAND ${configure_command} -B "${test_root}/build-${case}" "-DTEST_CASE=${case}")
endwhile()
file(REMOVE_RECURSE "${test_root}")
