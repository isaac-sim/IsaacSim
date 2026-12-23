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

if(WIN32)
    # Apply Windows graphics isolation to every entry point that renders through the OpenGL renderer, including
    # wrappers that start the native test executable in child processes. The Vulkan instance placement test runs that
    # executable against Vulkan's provider instead, under Vulkan's renderer lock.
    foreach(opengl_test IN ITEMS
            tests-isaacsim-rendering-lite-gl
            tests-isaacsim-rendering-lite-gl-camera-journal
            tests-isaacsim-rendering-lite-gl-sparse-journal
            tests-python-isaacsim-rendering-lite-gl)
        if(TEST ${opengl_test})
            set_property(TEST ${opengl_test} PROPERTY RUN_SERIAL TRUE)
        endif()
    endforeach()
endif()
