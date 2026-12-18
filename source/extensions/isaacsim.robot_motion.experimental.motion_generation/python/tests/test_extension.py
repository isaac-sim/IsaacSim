# SPDX-FileCopyrightText: Copyright (c) 2021-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Smoke-test the experimental motion-generation extension in Kit.

Confirm that Kit collects the extension's async tests, loads the library from the
extension, and receives the library's warnings as Carbonite log records.
"""

import carb
import isaacsim.robot_motion.experimental.motion_generation as motion_generation
import omni.kit.test


class TestExtension(omni.kit.test.AsyncTestCase):
    """Test case class for the isaacsim.robot_motion.experimental.motion_generation extension.

    This class provides unit tests to verify the functionality and behavior of the motion generation extension.
    It inherits from omni.kit.test.AsyncTestCase to support asynchronous test execution and integrates with
    the Omniverse Kit testing framework for extension validation.
    """

    async def setUp(self) -> None:
        """Method called to prepare the test fixture."""
        super().setUp()
        # ---------------
        # Do custom setUp
        # ---------------

    async def tearDown(self) -> None:
        """Method called immediately after the test method has been called."""
        # ------------------
        # Do custom tearDown
        # ------------------
        super().tearDown()

    # --------------------------------------------------------------------

    async def test_extension(self) -> None:
        """Test case for the extension functionality."""
        module_path = getattr(motion_generation, "__file__", None)
        self.assertIsNotNone(module_path)
        print(f"Motion generation module: {module_path}")
        self.assertIn("pip_prebundle", module_path)

    async def test_warnings_use_carbonite(self) -> None:
        """Report rejected robot states as Carbonite warnings from the emitting module."""
        records: list[tuple[str, int, str]] = []

        def capture(source: str, level: int, filename: str, line_number: int, message: str) -> None:
            if source.startswith("isaacsim.robot_motion.experimental.motion_generation"):
                records.append((source, level, message))

        spec = motion_generation.RobotSpec(joint_space=["elbow"])
        other = motion_generation.RobotSpec(joint_space=["wrist"])
        carb_logging = carb.logging.acquire_logging()
        handle = carb_logging.add_logger(capture)
        try:
            self.assertFalse(motion_generation.check_robot_state_specs(spec, motion_generation.RobotState(other), None))
        finally:
            carb_logging.remove_logger(handle)
        self.assertEqual(
            records,
            [
                (
                    "isaacsim.robot_motion.experimental.motion_generation.impl.types",
                    carb.logging.LEVEL_WARN,
                    "RobotState RobotSpec does not match the expected interface.",
                )
            ],
        )
