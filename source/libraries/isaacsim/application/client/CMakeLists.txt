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

isaacsim_add_python_module(NAME isaacsim.application.client)
isaacsim_add_python_tests(MODULE isaacsim.application.client)
if(ISAACSIM_ENABLE_PYTHON)
    set(client_dist "${CMAKE_CURRENT_SOURCE_DIR}/dist")
    # Resolve tools only when this target is built. Unrelated library groups need no npm.
    # Prepare missing or changed dependencies only when the client is built.
    add_custom_target(build-isaacsim-application-client
        COMMAND "${CMAKE_COMMAND}" "-DCLIENT_REPO_ROOT=${ISAACSIM_REPO_ROOT}"
            -P "${CMAKE_CURRENT_SOURCE_DIR}/tools/BuildClient.cmake"
        WORKING_DIRECTORY "${ISAACSIM_REPO_ROOT}"
        USES_TERMINAL VERBATIM
    )
    isaacsim_get_python_stage_dir(python_stage_dir)
    set(client_stage "${python_stage_dir}/isaacsim/application/client/resources")
    set(client_install "${ISAACSIM_PYTHON_INSTALL_DIR}/isaacsim/application/client/resources")
    add_custom_target(stage-isaacsim-application-client-resources ALL
        COMMAND ${CMAKE_COMMAND} -E rm -rf "${client_stage}"
        COMMAND ${CMAKE_COMMAND} -E make_directory "${client_stage}"
        COMMAND ${CMAKE_COMMAND} -E copy_directory "${client_dist}/electron" "${client_stage}/electron"
        COMMAND ${CMAKE_COMMAND} -E copy_directory "${client_dist}/renderer" "${client_stage}/renderer"
        # Installed applications compile against this package; see sdk-package.json.
        COMMAND ${CMAKE_COMMAND} -E copy "${CMAKE_CURRENT_SOURCE_DIR}/sdk-package.json" "${client_stage}/package.json"
        DEPENDS stage-isaacsim-application-client-python-package build-isaacsim-application-client
        VERBATIM)
    add_dependencies(isaacsim_application-python-build stage-isaacsim-application-client-resources)
    # CI consumers retain the build tree, but start with a fresh source checkout.
    foreach(client_directory IN ITEMS electron renderer)
        install(DIRECTORY "${client_stage}/${client_directory}/" DESTINATION "${client_install}/${client_directory}"
            COMPONENT isaacsim_application-python)
    endforeach()
    install(FILES "${client_stage}/package.json" DESTINATION "${client_install}" COMPONENT isaacsim_application-python)
endif()
