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

isaacsim_add_group(NAME isaacsim_application
    MODULES isaacsim.application.host isaacsim.application.client)
foreach(dependency IN ITEMS common usd simulation context server_simulation rendering viewports client application_runtime)
    isaacsim_add_group_dependency(GROUP isaacsim_application DEPENDS_ON isaacsim_${dependency})
endforeach()
add_subdirectory(host)
add_subdirectory(client)

# Runtime tests complement the mandatory client compilation in the Python build.
if(ISAACSIM_ENABLE_PYTHON)
    add_custom_target(check-isaacsim-application
        COMMAND "${CMAKE_CTEST_COMMAND}" --test-dir "${CMAKE_BINARY_DIR}" --output-on-failure --no-tests=error
            -R "^tests-python-isaacsim-application-(host|client)$"
        COMMAND "${CMAKE_COMMAND}" -P "${CMAKE_CURRENT_SOURCE_DIR}/client/tools/RunClientTests.cmake"
        DEPENDS isaacsim_application-python-build
        USES_TERMINAL VERBATIM)
    add_custom_target(check-isaacsim-application-browser
        COMMAND "${CMAKE_COMMAND}" -DTEST_MODE=browser
            -P "${CMAKE_CURRENT_SOURCE_DIR}/client/tools/RunClientTests.cmake"
        USES_TERMINAL VERBATIM)
endif()
