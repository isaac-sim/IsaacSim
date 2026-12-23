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

isaacsim_add_group(
    NAME isaacsim_physics_engines_newton
    MODULES isaacsim.physics_engines.newton
)
foreach(dependency IN ITEMS common physics usd physics_engines)
    isaacsim_add_group_dependency(GROUP isaacsim_physics_engines_newton DEPENDS_ON isaacsim_${dependency})
endforeach()

isaacsim_add_python_module(
    NAME isaacsim.physics_engines.newton
    REQUIRES_BINDINGS
)

isaacsim_add_python_tests(
    MODULE isaacsim.physics_engines.newton
    REQUIRES_BINDINGS
    TEST_SUPPORT isaacsim.physics.manager
    TEST_DEPENDENCIES
        stage-isaacsim-client-prims-python
        stage-isaacsim-common-interfaces-python
        stage-isaacsim-context-local-python
        stage-isaacsim-context-remote-python
        stage-isaacsim-context-usd-python
        stage-isaacsim-physics_engines-physx-python
        stage-isaacsim-server-simulation-python
        stage-isaacsim-simulation-python
        stage-isaacsim-transport-grpc-python
    RESOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../physics/manager/resources/tests"
    TIMEOUT 3600
    # One suite of independent scenario x solver x device tests; workers share the GPU on the validated platform.
    WORKERS 4
)

set(_newton_python_test tests-python-isaacsim-physics_engines-newton)
if(TEST ${_newton_python_test})
    set_property(TEST ${_newton_python_test} PROPERTY COST 1000)
    # Overlap backend startup on the validated Linux x86_64 platform.
    if(NOT ISAACSIM_CONCURRENT_TEST_PROCESSES_SUPPORTED)
        set_property(TEST ${_newton_python_test} PROPERTY RESOURCE_LOCK physics_backend)
    endif()
endif()
