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

isaacsim_add_python_module(NAME isaacsim.application.host REQUIRES_BINDINGS)
# The suite needs no GPU. The viewport frame tests render with OpenGL, so they run in a test of their own that needs
# a GPU, with the exclusive graphics access on Windows that tests/TestScheduling.cmake of isaacsim.rendering.lite.gl
# gives OpenGL's tests.
# Live manipulation and inspection tests step a real PhysX scene; the host itself does not import physics.
isaacsim_add_python_tests(
    MODULE isaacsim.application.host
    REQUIRES_BINDINGS
    TEST_DEPENDENCIES
        stage-isaacsim-physics-manager-python
        stage-isaacsim-physics_engines-physx-python
    TIMEOUT 300
    ISOLATED_FILES test_viewport_frames.py
)
if(WIN32 AND TEST tests-python-isaacsim-application-host-viewport_frames)
    set_property(TEST tests-python-isaacsim-application-host-viewport_frames PROPERTY RUN_SERIAL TRUE)
endif()
