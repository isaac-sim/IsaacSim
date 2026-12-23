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
    NAME isaacsim.robot_motion.cumotion
    PRESERVE_PACKAGE_LAYOUT
    REQUIRES_BINDINGS
)

if(ISAACSIM_ENABLE_PYTHON)
    # Pixi installs the unpacked cuMotion package from the pinned release; see deps/recipes/cumotion.
    set(cumotion_root "${ISAACSIM_PUBLIC_DEPS_ROOT}/cumotion")
    isaacsim_get_python_stage_dir(python_stage_dir)

    # A multi-config generator stages each configuration into its own Python directory, so the stamp lives in the
    # module's per-configuration output directory.
    isaacsim_get_module_names(isaacsim.robot_motion.cumotion
        cumotion_target cumotion_alias cumotion_path cumotion_output_dir)
    set(cumotion_runtime_stamp "${cumotion_output_dir}/cumotion-runtime.stamp")
    add_custom_command(
        OUTPUT "${cumotion_runtime_stamp}"
        COMMAND ${CMAKE_COMMAND} -E remove_directory "${python_stage_dir}/cumotion"
        COMMAND ${CMAKE_COMMAND} -E copy_directory "${cumotion_root}/python/cumotion" "${python_stage_dir}/cumotion"
        COMMAND ${CMAKE_COMMAND} -E make_directory "${cumotion_output_dir}"
        COMMAND ${CMAKE_COMMAND} -E touch "${cumotion_runtime_stamp}"
        DEPENDS "${cumotion_root}/python/cumotion/__init__.py"
        VERBATIM
    )
    add_custom_target(stage-isaacsim-robot-motion-cumotion-runtime ALL DEPENDS "${cumotion_runtime_stamp}")
    add_dependencies(isaacsim_robot_motion-python-build stage-isaacsim-robot-motion-cumotion-runtime)

    isaacsim_get_group_component(isaacsim_robot_motion python python_component)
    install(
        DIRECTORY "${cumotion_root}/python/cumotion"
        DESTINATION "${ISAACSIM_PYTHON_INSTALL_DIR}"
        COMPONENT "${python_component}"
        ${ISAACSIM_PACKAGING_EXCLUDE_ARGS}
    )
    install(
        FILES "${cumotion_root}/LICENSE" "${cumotion_root}/NOTICE"
        DESTINATION "${ISAACSIM_PYTHON_INSTALL_DIR}/isaacsim/robot_motion/cumotion/_licenses"
        COMPONENT "${python_component}"
    )
endif()

isaacsim_add_python_tests(
    MODULE isaacsim.robot_motion.cumotion
    REQUIRES_BINDINGS
    TEST_SUPPORT isaacsim.robot_motion.motion_generation
    TEST_DEPENDENCIES
        stage-isaacsim-client-prims-python
        stage-isaacsim-common-interfaces-python
        stage-isaacsim-common-math-python-package
        stage-isaacsim-context-usd-python
        stage-isaacsim-robot-motion-cumotion-runtime
        stage-isaacsim-robot_motion-motion_generation-python-package
        stage-isaacsim-robot_motion-schema-python-package
)
