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

"""Verify migrated Pink imports and installed resources."""

from __future__ import annotations

import importlib
import subprocess
import sys
from pathlib import Path

import pytest

_API = ["load_pink_robot", "load_pink_supported_robot", "PinkRobot", "PinkIKController"]
_IMPLEMENTATION_API = {
    "configuration_loader": [
        "PinkRobot",
        "load_pink_robot",
        "load_pink_supported_robot",
    ],
    "pink_ik_controller": ["PinkIKController"],
    "utils": [
        "isaac_sim_position_quaternion_to_se3",
        "se3_to_isaac_sim_position_quaternion",
        "map_joint_positions_to_pinocchio",
        "map_pinocchio_velocity_to_joint_state",
    ],
    "utils.transforms": [
        "isaac_sim_position_quaternion_to_se3",
        "se3_to_isaac_sim_position_quaternion",
        "map_joint_positions_to_pinocchio",
        "map_pinocchio_velocity_to_joint_state",
    ],
}


def test_existing_import_paths() -> None:
    """Preserve both the package facade and documented implementation imports."""
    import isaacsim.robot_motion.pink as pink
    from isaacsim.robot_motion.pink import impl

    assert pink.__all__ == _API
    for name in _API:
        assert getattr(pink, name) is getattr(impl, name)
    for path, names in _IMPLEMENTATION_API.items():
        module = importlib.import_module(f"isaacsim.robot_motion.pink.impl.{path}")
        for name in names:
            assert callable(getattr(module, name))


@pytest.mark.parametrize("name", ["franka", "ur10"])
def test_bundled_robot_configurations(name: str) -> None:
    """Load packaged resources directly from the native library.

    Args:
        name: Bundled robot configuration to load.
    """
    import isaacsim.robot_motion.pink as pink

    root = Path(pink.__file__).parent
    robot = pink.load_pink_supported_robot(name)
    assert robot.directory == root.parent / "cumotion" / "robot_configurations" / name
    assert robot.model.nq > 0
    assert robot.controlled_joint_names


def test_import_is_kit_free() -> None:
    """Exercise import, resource discovery, and logging in a fresh ordinary process."""
    program = (
        "import sys\n"
        "import isaacsim.robot_motion.pink as pink\n"
        "from isaacsim.robot_motion.pink.impl._logging import get_logger\n"
        "pink.load_pink_supported_robot('franka')\n"
        "get_logger().warning('Pink standalone logging check')\n"
        "blocked = ('carb', 'omni', 'isaacsim.core', 'isaacsim.robot_motion.experimental')\n"
        "leaked = sorted(m for m in sys.modules if any(m == p or m.startswith(p + '.') for p in blocked))\n"
        "assert not leaked, leaked\n"
    )
    result = subprocess.run([sys.executable, "-c", program], capture_output=True, text=True, timeout=60)
    assert result.returncode == 0, result.stdout + result.stderr
