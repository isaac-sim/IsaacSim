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

"""Test suite for configuration loader functions."""

import importlib.resources
import pathlib
import unittest
import xml.etree.ElementTree as ET

import isaacsim.robot_motion.cumotion as cu_mg
import numpy as np
import pytest
from isaacsim.robot_motion.cumotion.impl.urdf_normalize import normalize_urdf_for_urdfdom


class TestConfigurationLoader(unittest.TestCase):
    """Test suite for robot configuration loading."""

    def test_load_franka(self) -> None:
        """Tests loading Franka robot configurations through different methods.

        Verifies that loading a Franka robot from supported packages and from a file path
        produces equivalent configurations with matching controlled joint names.
        """
        # load franka from supported packages:
        franka_from_supported = cu_mg.load_cumotion_supported_robot("franka")
        self.assertIsNotNone(franka_from_supported)

        package_directory = pathlib.Path(str(importlib.resources.files("isaacsim.robot_motion.cumotion")))

        # load franka from path:
        franka_from_path = cu_mg.load_cumotion_robot(
            directory=package_directory / "robot_configurations" / "franka",
        )

        self.assertEqual(len(franka_from_path.controlled_joint_names), 7)
        self.assertEqual(franka_from_path.controlled_joint_names, franka_from_supported.controlled_joint_names)

    # TODO: port more robots from cuMotion repository.


@pytest.mark.parametrize("missing_file", ["robot.xrdf", "robot.urdf"])
def test_missing_robot_file(tmp_path: pathlib.Path, missing_file: str) -> None:
    """Report the missing configuration file before invoking the native parser."""
    for filename in ("robot.xrdf", "robot.urdf"):
        if filename != missing_file:
            (tmp_path / filename).write_text("", encoding="utf-8")

    with pytest.raises(FileNotFoundError, match=missing_file):
        cu_mg.load_cumotion_robot(tmp_path)


def test_unsupported_robot() -> None:
    """Reject a robot name that has no bundled configuration."""
    with pytest.raises(FileNotFoundError, match="not a valid path"):
        cu_mg.load_cumotion_supported_robot("not_a_bundled_robot")


def test_load_exported_urdf_preserves_source_and_limits(tmp_path: pathlib.Path) -> None:
    """Load exporter-style limits through custom filenames without changing the source file."""
    reference = cu_mg.load_cumotion_supported_robot("franka")
    root = ET.fromstring((reference.directory / "robot.urdf").read_text(encoding="utf-8"))
    for limit in root.iter("limit"):
        limit.attrib.pop("effort", None)
        limit.attrib.pop("velocity", None)
    urdf_text = ET.tostring(root, encoding="unicode")
    urdf_path = tmp_path / "exported.urdf"
    urdf_path.write_text(urdf_text, encoding="utf-8")
    (tmp_path / "custom.xrdf").write_text(
        (reference.directory / "robot.xrdf").read_text(encoding="utf-8"), encoding="utf-8"
    )

    robot = cu_mg.load_cumotion_robot(str(tmp_path), pathlib.Path("exported.urdf"), pathlib.Path("custom.xrdf"))

    assert robot.controlled_joint_names == reference.controlled_joint_names
    for index in range(robot.kinematics.num_cspace_coords()):
        actual = robot.kinematics.cspace_coord_limits(index)
        expected = reference.kinematics.cspace_coord_limits(index)
        np.testing.assert_allclose([actual.lower, actual.upper], [expected.lower, expected.upper])
    assert urdf_path.read_text(encoding="utf-8") == urdf_text


def test_normalization_repairs_exporter_metadata_and_preserves_joint_semantics() -> None:
    """Repair incomplete metadata while preserving joint geometry and explicit limits."""
    source = """<robot name="exported">
      <joint name="arm" type="revolute">
        <parent link="base"/><child link="tool"/><axis xyz="0 1 0"/>
        <origin xyz="1 2 3" rpy="0 0 0.5"/>
        <limit lower="-1.5" upper="2" effort="12"/>
        <safety_controller soft_lower_limit="-1"/><dynamics/><mimic/>
      </joint>
      <joint name="slide" type="prismatic"/>
      <joint name="free" type="continuous"/>
      <joint name="fixed" type="fixed"/>
      <joint name="follower" type="revolute">
        <limit lower="-2" upper="2" velocity="3"/>
        <dynamics damping="0.25"/><mimic joint="arm" multiplier="-1"/>
        <safety_controller k_velocity="4"/>
      </joint>
    </robot>"""
    normalized = normalize_urdf_for_urdfdom(source)
    joints = {joint.get("name"): joint for joint in ET.fromstring(normalized).iter("joint")}
    arm = joints["arm"]
    assert arm.find("limit").attrib == {"lower": "-1.5", "upper": "2", "effort": "12", "velocity": "1000.0"}
    assert arm.find("safety_controller").attrib == {"soft_lower_limit": "-1", "k_velocity": "0"}
    assert arm.find("dynamics") is None
    assert arm.find("mimic") is None
    original_arm = ET.fromstring(source).find("joint")
    for tag in ("parent", "child", "axis", "origin"):
        assert arm.find(tag).attrib == original_arm.find(tag).attrib
    assert joints["slide"].find("limit").attrib == {
        "lower": "0",
        "upper": "0",
        "effort": "1000.0",
        "velocity": "1000.0",
    }
    assert joints["free"].find("limit") is None
    assert joints["fixed"].find("limit") is None
    follower = joints["follower"]
    assert follower.find("limit").get("velocity") == "3"
    assert follower.find("limit").get("effort") == "1000.0"
    assert follower.find("dynamics").get("damping") == "0.25"
    assert follower.find("mimic").attrib == {"joint": "arm", "multiplier": "-1"}
    assert follower.find("safety_controller").get("k_velocity") == "4"
    assert normalize_urdf_for_urdfdom(normalized) == normalized


@pytest.mark.parametrize("source", ["<robot", '<robot name="empty"/>'])
def test_normalization_leaves_unrepairable_or_clean_input_unchanged(source: str) -> None:
    """Leave clean XML intact and delegate malformed XML diagnostics to the native parser."""
    assert normalize_urdf_for_urdfdom(source) == source
