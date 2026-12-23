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

isaacsim_add_python_module(
    NAME isaacsim.robot_motion.pink
    REQUIRES_BINDINGS
)

isaacsim_add_python_tests(
    MODULE isaacsim.robot_motion.pink
    REQUIRES_BINDINGS
)

if(BUILD_TESTING AND ISAACSIM_ENABLE_PYTHON AND ISAACSIM_ENABLE_PYTHON_BINDINGS)
    # CTest uses the build-driver interpreter with the runtime on PYTHONPATH.
    # Python does not process the runtime's cmeel.pth in that layout.
    file(GLOB pink_cmeel_site_packages
        "${ISAACSIM_PYTHON_RUNTIME_DEPS_DIR}/cmeel.prefix/lib/python*/site-packages"
    )
    if(NOT pink_cmeel_site_packages)
        message(FATAL_ERROR
            "Pink tests require Pinocchio's cmeel.prefix site-packages in the runtime environment. Install the locked "
            "runtime dependencies first.")
    endif()
    foreach(site_packages IN LISTS pink_cmeel_site_packages)
        set_property(TEST tests-python-isaacsim-robot_motion-pink APPEND PROPERTY
            ENVIRONMENT_MODIFICATION "PYTHONPATH=path_list_append:${site_packages}"
        )
    endforeach()
endif()
