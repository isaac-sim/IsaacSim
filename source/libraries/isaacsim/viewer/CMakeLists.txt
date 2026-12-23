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

isaacsim_add_group(NAME isaacsim_viewer MODULES isaacsim.viewer)
foreach(dependency IN ITEMS application common simulation viewports)
    isaacsim_add_group_dependency(GROUP isaacsim_viewer DEPENDS_ON isaacsim_${dependency})
endforeach()

isaacsim_add_python_module(NAME isaacsim.viewer REQUIRES_BINDINGS)
# The joined viewer control test runs a host and a joined viewer process over loopback gRPC, and writes sensor output
# frames with isaacsim.sensors.outputs.
isaacsim_add_python_tests(
    MODULE isaacsim.viewer
    REQUIRES_BINDINGS
    TIMEOUT 120
    TEST_DEPENDENCIES
        stage-isaacsim-context-local-python
        stage-isaacsim-context-remote-python
        stage-isaacsim-sensors-outputs-python
        stage-isaacsim-server-simulation-python
        stage-isaacsim-transport-grpc-python)

if(WIN32 AND TEST tests-python-isaacsim-viewer)
    set_property(TEST tests-python-isaacsim-viewer PROPERTY RUN_SERIAL TRUE)
endif()
