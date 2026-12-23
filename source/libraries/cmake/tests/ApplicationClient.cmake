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

set(test_root "${CMAKE_CURRENT_BINARY_DIR}/application-client-test")
set(project_dir "${test_root}/project")
file(REMOVE_RECURSE "${test_root}")
file(MAKE_DIRECTORY "${project_dir}/client" "${test_root}/bin")
file(COPY "${CMAKE_CURRENT_LIST_DIR}/../../isaacsim/application/client/CMakeLists.txt"
    DESTINATION "${project_dir}/client")
file(WRITE "${project_dir}/CMakeLists.txt" [=[
cmake_minimum_required(VERSION 3.26...4.3)
project(ApplicationClient NONE)
set(CMAKE_HOST_WIN32 "${TEST_WINDOWS_HOST}")
set(ISAACSIM_ENABLE_PYTHON ON)
set(ISAACSIM_REPO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}")
set(ISAACSIM_PYTHON_INSTALL_DIR python)
function(isaacsim_add_python_module)
    add_custom_target(stage-isaacsim-application-client-python-package)
    add_custom_target(isaacsim_application-python-build)
endfunction()
function(isaacsim_add_python_tests)
endfunction()
function(isaacsim_get_python_stage_dir output)
    set(${output} "${CMAKE_BINARY_DIR}/python" PARENT_SCOPE)
endfunction()
# Configuration and unrelated builds must not discover or invoke npm.
function(find_program variable)
    message(FATAL_ERROR "Unexpected configure-time tool lookup: ${variable}")
endfunction()
add_subdirectory(client)
add_custom_target(unrelated-library)
]=])

foreach(windows_host ON OFF)
    execute_process(COMMAND "${CMAKE_COMMAND}"
        -S "${project_dir}" -B "${test_root}/build-${windows_host}" -G Ninja
        "-DTEST_WINDOWS_HOST=${windows_host}" "-DCMAKE_PROGRAM_PATH=${test_root}/bin"
        COMMAND_ERROR_IS_FATAL ANY)
    execute_process(COMMAND "${CMAKE_COMMAND}" --build "${test_root}/build-${windows_host}" --target unrelated-library
        COMMAND_ERROR_IS_FATAL ANY)
endforeach()

# Model a downstream CI job: only the build tree contains compiled resources,
# and the fresh source checkout has no client/dist directory or node_modules.
set(build_dir "${test_root}/build-OFF")
set(resources "python/isaacsim/application/client/resources")
set(payloads package.json electron/main.cjs renderer/core/app.js renderer/index.html renderer/styles/app.css)
foreach(payload IN LISTS payloads)
    file(WRITE "${build_dir}/${resources}/${payload}" "compiled ${payload}\n")
endforeach()
execute_process(COMMAND "${CMAKE_COMMAND}" --install "${build_dir}"
    --prefix "${test_root}/installed" --component isaacsim_application-python
    COMMAND_ERROR_IS_FATAL ANY)
foreach(payload IN LISTS payloads)
    file(READ "${test_root}/installed/${resources}/${payload}" installed_content)
    if(NOT installed_content STREQUAL "compiled ${payload}\n")
        message(FATAL_ERROR "Installed client resource differs from staged payload: ${payload}")
    endif()
endforeach()

# Missing staged resources must still fail installation, rather than silently
# producing an application wheel with no client.
file(REMOVE_RECURSE "${build_dir}/${resources}")
isaacsim_test_expect_failure("Client installation without staged resources"
    "file INSTALL cannot find .*/resources/electron"
    COMMAND "${CMAKE_COMMAND}" --install "${build_dir}"
        --prefix "${test_root}/missing-stage" --component isaacsim_application-python)

# Exercise the build-time dependency bootstrap without network access. The npm
# fixture models ci replacing node_modules while preserving the Pixi runtime.
set(client_repo "${test_root}/client-repo")
file(MAKE_DIRECTORY "${client_repo}")
file(WRITE "${client_repo}/package.json" "{}")
file(WRITE "${client_repo}/package-lock.json" "{}")
file(WRITE "${client_repo}/pixi/electron/runtime" "electron")
file(WRITE "${test_root}/npm.cmake" [=[
if(ACTION STREQUAL "ci")
    file(APPEND installs "install\n")
    file(REMOVE_RECURSE node_modules)
    if(EXISTS fail-install)
        message(FATAL_ERROR "Simulated npm install failure")
    endif()
    file(WRITE node_modules/typescript/package.json "{}")
    file(WRITE node_modules/electron/electron.d.ts "// Electron types")
elseif(ACTION STREQUAL "run")
    if(NOT EXISTS pixi/electron/runtime)
        message(FATAL_ERROR "Electron executable was lost during dependency preparation")
    endif()
    file(APPEND builds "build\n")
else()
    message(FATAL_ERROR "Unexpected npm command: ${ACTION}")
endif()
]=])
if(CMAKE_HOST_WIN32)
    set(npm_fixture "${test_root}/npm.cmd")
    file(WRITE "${npm_fixture}" "@\"${CMAKE_COMMAND}\" -DACTION=%1 -P \"${test_root}/npm.cmake\"\r\n")
else()
    set(npm_fixture "${test_root}/npm")
    file(WRITE "${npm_fixture}" "#!/bin/sh\nexec \"${CMAKE_COMMAND}\" -DACTION=\"$1\" -P \"${test_root}/npm.cmake\"\n")
    file(CHMOD "${npm_fixture}" PERMISSIONS OWNER_READ OWNER_WRITE OWNER_EXECUTE)
endif()
set(client_build_command "${CMAKE_COMMAND}"
    "-Dapplication_npm=${npm_fixture}" "-DCLIENT_REPO_ROOT=${client_repo}"
    -P "${CMAKE_CURRENT_LIST_DIR}/../../isaacsim/application/client/tools/BuildClient.cmake")
foreach(scenario clean repeat lock-change incomplete cleaned-again)
    if(scenario STREQUAL "lock-change")
        file(APPEND "${client_repo}/package-lock.json" "\n")
    elseif(scenario STREQUAL "incomplete")
        file(REMOVE_RECURSE "${client_repo}/node_modules/typescript")
    elseif(scenario STREQUAL "cleaned-again")
        file(REMOVE_RECURSE "${client_repo}/node_modules")
    endif()
    execute_process(COMMAND ${client_build_command} COMMAND_ERROR_IS_FATAL ANY)
endforeach()
file(STRINGS "${client_repo}/installs" installs)
file(STRINGS "${client_repo}/builds" builds)
list(LENGTH installs install_count)
list(LENGTH builds build_count)
if(NOT install_count EQUAL 4 OR NOT build_count EQUAL 5)
    message(FATAL_ERROR "Expected four installs and five builds; got ${install_count} and ${build_count}")
endif()

# Failed installs must not leave a stamp that suppresses the next attempt.
file(APPEND "${client_repo}/package.json" "\n")
file(WRITE "${client_repo}/fail-install" "")
isaacsim_test_expect_failure("Failed dependency installation" "Simulated npm install failure"
    COMMAND ${client_build_command})
if(EXISTS "${client_repo}/node_modules/.isaacsim-client-dependencies.stamp")
    message(FATAL_ERROR "Failed dependency installation was recorded as successful")
endif()
file(REMOVE "${client_repo}/fail-install")
execute_process(COMMAND ${client_build_command} COMMAND_ERROR_IS_FATAL ANY)

# Without an explicit npm, the build looks up the platform's npm launcher (npm.cmd on Windows). CMAKE_PROGRAM_PATH
# puts the fixture ahead of an npm that the environment provides.
file(STRINGS "${client_repo}/builds" builds)
list(LENGTH builds builds_before_lookup)
execute_process(
    COMMAND "${CMAKE_COMMAND}" "-DCMAKE_PROGRAM_PATH=${test_root}" "-DCLIENT_REPO_ROOT=${client_repo}"
        -P "${CMAKE_CURRENT_LIST_DIR}/../../isaacsim/application/client/tools/BuildClient.cmake"
    COMMAND_ERROR_IS_FATAL ANY
)
file(STRINGS "${client_repo}/builds" builds)
list(LENGTH builds builds_after_lookup)
math(EXPR expected_builds "${builds_before_lookup} + 1")
if(NOT builds_after_lookup EQUAL expected_builds)
    message(FATAL_ERROR "The PATH npm lookup did not run the npm fixture")
endif()

file(REMOVE_RECURSE "${test_root}")
