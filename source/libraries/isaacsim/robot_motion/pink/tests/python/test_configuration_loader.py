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

"""Verify Pink robot loading, collision configuration, and invalid input handling."""

import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pinocchio as pin
import pytest
from isaacsim.robot_motion.pink import PinkRobot, load_pink_robot

_TEST_URDF = """\
<?xml version="1.0"?>
<robot name="test_robot">
  <link name="base_link">
    <visual><geometry><box size="0.1 0.1 0.1"/></geometry></visual>
  </link>
  <link name="link1">
    <visual><geometry><box size="0.1 0.1 0.5"/></geometry></visual>
  </link>
  <link name="link2">
    <visual><geometry><box size="0.1 0.1 0.5"/></geometry></visual>
  </link>
  <link name="end_effector">
    <visual><geometry><box size="0.05 0.05 0.05"/></geometry></visual>
  </link>
  <joint name="joint1" type="revolute">
    <parent link="base_link"/><child link="link1"/>
    <origin xyz="0 0 0.1"/><axis xyz="0 0 1"/>
    <limit lower="-3.14" upper="3.14" effort="100" velocity="1.0"/>
  </joint>
  <joint name="joint2" type="revolute">
    <parent link="link1"/><child link="link2"/>
    <origin xyz="0 0 0.5"/><axis xyz="0 1 0"/>
    <limit lower="-3.14" upper="3.14" effort="100" velocity="1.0"/>
  </joint>
  <joint name="joint3" type="revolute">
    <parent link="link2"/><child link="end_effector"/>
    <origin xyz="0 0 0.5"/><axis xyz="0 1 0"/>
    <limit lower="-3.14" upper="3.14" effort="100" velocity="1.0"/>
  </joint>
</robot>
"""


class TestConfigurationLoader:
    """Test suite for PinkRobot loading from URDF."""

    @pytest.fixture(autouse=True)
    def _robot_fixture(self, tmp_path: Path) -> None:
        """Create an isolated robot fixture with automatic cleanup.

        Args:
            tmp_path: Temporary directory owned by pytest.
        """
        self._tmpdir = tmp_path
        self._urdf_path = tmp_path / "robot.urdf"
        self._urdf_path.write_text(_TEST_URDF, encoding="utf-8")

    # ========================================================================
    # load_pink_robot
    # ========================================================================

    def test_load_pink_robot_returns_pink_robot(self) -> None:
        """load_pink_robot returns a PinkRobot with correct types."""
        robot = load_pink_robot(self._urdf_path)
        assert isinstance(robot, PinkRobot)
        assert isinstance(robot.model, pin.Model)
        assert isinstance(robot.data, pin.Data)
        assert isinstance(robot.controlled_joint_names, list)

    def test_load_pink_robot_joint_names(self) -> None:
        """Controlled joint names match the URDF joints."""
        robot = load_pink_robot(self._urdf_path)
        assert robot.controlled_joint_names == ["joint1", "joint2", "joint3"]

    def test_load_pink_robot_model_dimensions(self) -> None:
        """Model nq and nv match expected 3-joint robot."""
        robot = load_pink_robot(self._urdf_path)
        assert robot.model.nq == 3
        assert robot.model.nv == 3

    def test_load_pink_robot_neutral_configuration(self) -> None:
        """Neutral configuration is all zeros for revolute joints."""
        robot = load_pink_robot(self._urdf_path)
        q0 = robot.q0
        assert q0.shape == (3,)
        assert np.allclose(q0, 0.0)

    @pytest.mark.parametrize("explicit_configuration", [False, True])
    def test_robot_initial_configuration(self, explicit_configuration: bool) -> None:
        """Use a neutral pose only when the caller supplies no initial configuration."""
        loaded = load_pink_robot(self._urdf_path)
        q0 = np.array([0.2, -0.3, 0.4]) if explicit_configuration else np.array([])
        robot = PinkRobot(self._tmpdir, loaded.model, loaded.model.createData(), loaded.controlled_joint_names, q0=q0)
        expected = q0 if explicit_configuration else pin.neutral(loaded.model)
        np.testing.assert_allclose(robot.q0, expected)

    def test_load_pink_robot_directory(self) -> None:
        """Directory is set to the URDF's parent."""
        robot = load_pink_robot(self._urdf_path)
        assert robot.directory == self._tmpdir

    def test_load_pink_robot_no_collision_by_default(self) -> None:
        """Collision model is None when build_collision_model is False."""
        robot = load_pink_robot(self._urdf_path, build_collision_model=False)
        assert robot.collision_model is None
        assert robot.collision_data is None

    def test_load_pink_robot_with_collision(self) -> None:
        """Collision model is populated when build_collision_model is True."""
        robot = load_pink_robot(self._urdf_path, build_collision_model=True)
        assert robot.collision_model is not None
        assert robot.collision_data is not None

    def test_load_pink_robot_string_path(self) -> None:
        """load_pink_robot accepts a string path."""
        robot = load_pink_robot(urdf_path=str(self._urdf_path))
        assert robot is not None

    def test_load_pink_robot_pathlib_path(self) -> None:
        """load_pink_robot accepts a pathlib.Path."""
        import pathlib

        robot = load_pink_robot(urdf_path=pathlib.Path(self._urdf_path))
        assert robot is not None

    def test_load_exporter_urdf_without_dynamic_limits(self) -> None:
        """Exporter-style limits without effort or velocity load successfully."""
        exported_path = self._tmpdir / "exported.urdf"
        try:
            root = ET.fromstring(_TEST_URDF)
            for limit in root.iter("limit"):
                limit.attrib.pop("effort")
                limit.attrib.pop("velocity")
            ET.SubElement(root.find("joint"), "safety_controller", k_position="10")
            ET.ElementTree(root).write(exported_path, encoding="utf-8", xml_declaration=True)
            with open(exported_path) as exported_file:
                exported_text = exported_file.read()

            robot = load_pink_robot(exported_path)

            assert robot.controlled_joint_names == ["joint1", "joint2", "joint3"]
            assert np.allclose(robot.model.lowerPositionLimit, [-3.14, -3.14, -3.14])
            assert np.allclose(robot.model.upperPositionLimit, [3.14, 3.14, 3.14])
            collision_robot = load_pink_robot(exported_path, build_collision_model=True)
            assert collision_robot.collision_model is not None
            with open(exported_path) as exported_file:
                assert exported_file.read() == exported_text
        finally:
            if exported_path.exists():
                exported_path.unlink()

    # ========================================================================
    # Error cases
    # ========================================================================

    def test_load_nonexistent_urdf(self) -> None:
        """FileNotFoundError for a URDF that does not exist."""
        with pytest.raises(FileNotFoundError):
            load_pink_robot("/nonexistent/path/robot.urdf")

    def test_load_supported_robot_nonexistent(self) -> None:
        """FileNotFoundError for an unsupported robot name."""
        from isaacsim.robot_motion.pink import load_pink_supported_robot

        with pytest.raises(FileNotFoundError):
            load_pink_supported_robot("definitely_not_a_robot")

    def test_load_invalid_urdf_content(self) -> None:
        """ValueError identifies the rejected file and suggests validation checks."""
        bad_path = self._tmpdir / "bad.urdf"
        with open(bad_path, "w") as f:
            f.write("this is not valid urdf xml")
        try:
            with pytest.raises(ValueError, match="Failed to parse URDF.*Verify the XML structure"):
                load_pink_robot(bad_path)
        finally:
            bad_path.unlink()

    # ========================================================================
    # Model consistency
    # ========================================================================

    def test_two_loads_produce_equal_results(self) -> None:
        """Loading the same URDF twice yields identical joint names."""
        robot_a = load_pink_robot(self._urdf_path)
        robot_b = load_pink_robot(self._urdf_path)
        assert robot_a.controlled_joint_names == robot_b.controlled_joint_names
        assert robot_a.model.nq == robot_b.model.nq
        assert np.allclose(robot_a.q0, robot_b.q0)

    def test_frames_present(self) -> None:
        """The Pinocchio model contains expected frames from the URDF."""
        robot = load_pink_robot(self._urdf_path)
        frame_names = [robot.model.frames[i].name for i in range(robot.model.nframes)]
        for name in ["base_link", "link1", "link2", "end_effector"]:
            assert name in frame_names

    @pytest.mark.parametrize("build_collision_model", [False, True])
    def test_missing_srdf(self, build_collision_model: bool) -> None:
        """A supplied SRDF must exist even when collision loading is disabled.

        Args:
            build_collision_model: Whether to construct collision geometry.
        """
        with pytest.raises(FileNotFoundError, match="SRDF"):
            load_pink_robot(
                self._urdf_path, srdf_path=self._tmpdir / "missing.srdf", build_collision_model=build_collision_model
            )

    def test_srdf_excludes_collision_pair(self) -> None:
        """An SRDF removes the selected pair from actual collision geometry."""
        urdf = self._tmpdir / "collision.urdf"
        urdf.write_text(_TEST_URDF.replace("visual", "collision"), encoding="utf-8")
        srdf = self._tmpdir / "robot.srdf"
        srdf.write_text(
            '<robot name="test_robot"><disable_collisions link1="link1" link2="link2" reason="Adjacent"/></robot>',
            encoding="utf-8",
        )
        before = load_pink_robot(urdf, build_collision_model=True)
        after = load_pink_robot(urdf, srdf_path=srdf, build_collision_model=True)
        assert len(after.collision_model.collisionPairs) == len(before.collision_model.collisionPairs) - 1
        assert load_pink_robot(urdf, srdf_path=srdf).collision_model is None
