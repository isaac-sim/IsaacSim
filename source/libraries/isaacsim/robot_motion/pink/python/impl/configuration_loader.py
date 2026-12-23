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

"""Load and configure Pink robots from URDF files with Pinocchio."""

from __future__ import annotations

import pathlib
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field

import numpy as np
import pinocchio as pin

# Match teleop's permissive fallback for missing `effort` and `velocity` attributes.
_URDFDOM_DEFAULT_LIMIT = "1000"


@dataclass
class PinkRobot:
    """Robot configuration for PINK inverse kinematics.

    Encapsulates a Pinocchio model and associated data needed for differential IK solving
    with the PINK library. The model is loaded from URDF and provides forward kinematics,
    Jacobian computation, and frame placement.

    Args:
        directory: Path to the robot configuration directory containing the URDF file.
        model: Pinocchio rigid-body model parsed from the URDF.
        data: Pinocchio model data (pre-allocated workspace for FK/Jacobians).
        controlled_joint_names: Ordered list of actuated joint names controlled by the IK solver.
        collision_model: Pinocchio geometry model for collision checking. None if not loaded.
        collision_data: Pinocchio geometry data for collision distance queries. None if not loaded.
        q0: Initial configuration vector. An empty vector selects the model neutral pose,
            which can lie outside the model's joint limits.

    Example:

        .. code-block:: python

            >>> from pathlib import Path
            >>> import pinocchio as pin
            >>> from isaacsim.robot_motion.pink import PinkRobot

            >>> model = pin.buildSampleModelManipulator()
            >>> robot = PinkRobot(Path("."), model, model.createData(), list(model.names)[1:])
            >>> robot.q0.shape == (model.nq,)
            True
    """

    directory: pathlib.Path
    model: pin.Model
    data: pin.Data
    controlled_joint_names: list[str]
    collision_model: pin.GeometryModel | None = None
    collision_data: pin.GeometryData | None = None
    q0: np.ndarray = field(default_factory=lambda: np.array([]))

    def __post_init__(self) -> None:
        """Set an empty initial configuration to the model's neutral pose.

        Preserve a supplied nonempty configuration. The neutral pose can lie outside
        the model's joint limits.
        """
        if self.q0.size == 0:
            self.q0 = pin.neutral(self.model)


def _get_controlled_joint_names(model: pin.Model) -> list[str]:
    """Extract actuated joint names from a Pinocchio model, excluding the universe joint.

    Args:
        model: Pinocchio model to inspect.

    Returns:
        Ordered names of joints with configuration variables.
    """
    names = []
    for i in range(1, model.njoints):
        joint = model.joints[i]
        if joint.nq > 0:
            names.append(model.names[i])
    return names


def _normalize_urdf_for_urdfdom(urdf_text: str) -> str:
    """Normalize a URDF document for Pinocchio's strict urdfdom parser.

    Add permissive defaults for joint-limit and safety-controller attributes
    that urdfdom requires but the USD-to-URDF exporter can omit.

    Args:
        urdf_text: URDF document to normalize.

    Returns:
        Normalized URDF text, or the original text if it is already compatible.

    Raises:
        ValueError: If the URDF is not well-formed XML.
    """
    try:
        root = ET.fromstring(urdf_text)
    except ET.ParseError as error:
        raise ValueError(f"Malformed URDF XML: {error}") from error

    modified = False
    for joint in root.iter("joint"):
        limit = joint.find("limit")
        if limit is not None:
            for attribute in ("effort", "velocity"):
                if attribute not in limit.attrib:
                    limit.set(attribute, _URDFDOM_DEFAULT_LIMIT)
                    modified = True

        safety_controller = joint.find("safety_controller")
        if safety_controller is not None and "k_velocity" not in safety_controller.attrib:
            safety_controller.set("k_velocity", "0")
            modified = True

    if not modified:
        return urdf_text
    return ET.tostring(root, encoding="unicode")


def load_pink_robot(
    urdf_path: pathlib.Path | str,
    package_dirs: list[str] | None = None,
    srdf_path: pathlib.Path | str | None = None,
    build_collision_model: bool = False,
) -> PinkRobot:
    """Load a PINK robot from a URDF file via Pinocchio.

    Parses the URDF into a Pinocchio model and optionally builds collision geometry
    for self-collision avoidance barriers.

    Args:
        urdf_path: Path to the URDF file.
        package_dirs: Package directories for resolving mesh paths in the URDF.
            Pass ``None`` to search the URDF's parent directory.
        srdf_path: Optional path to an SRDF file for collision pair exclusion.
        build_collision_model: If True, build the collision geometry model from the URDF.
            Required for SelfCollisionBarrier support.

    Returns:
        PinkRobot containing the Pinocchio model and controlled joint information.

    Raises:
        FileNotFoundError: If the URDF does not exist or the supplied SRDF path is not a file.
        IsADirectoryError: If the URDF path refers to a directory.
        ValueError: If the URDF or collision geometry cannot be parsed by Pinocchio.
        RuntimeError: If Pinocchio cannot apply the SRDF collision exclusions.

    Example:

        .. code-block:: python

            >>> from isaacsim.robot_motion.pink import load_pink_robot, load_pink_supported_robot

            >>> bundled = load_pink_supported_robot("franka")
            >>> robot = load_pink_robot(bundled.directory / "robot.urdf", build_collision_model=True)
            >>> robot.collision_model is not None
            True
    """
    urdf_path = pathlib.Path(urdf_path)
    if not urdf_path.exists():
        raise FileNotFoundError(f"{urdf_path} is not a valid file path.")

    if srdf_path is not None:
        srdf_path = pathlib.Path(srdf_path)
        if not srdf_path.is_file():
            raise FileNotFoundError(f"{srdf_path} is not a valid SRDF file path.")

    if package_dirs is None:
        package_dirs = [str(urdf_path.parent)]

    collision_model = None
    collision_data = None

    try:
        urdf_text = _normalize_urdf_for_urdfdom(urdf_path.read_text(encoding="utf-8"))
        model = pin.buildModelFromXML(urdf_text)
        if build_collision_model:
            collision_model = pin.buildGeomFromUrdfString(
                model,
                urdf_text,
                pin.GeometryType.COLLISION,
                package_dirs=package_dirs,
            )
    except (RuntimeError, ValueError) as error:
        raise ValueError(
            f"Failed to parse URDF '{urdf_path}' with Pinocchio. Verify the XML structure, joint parent/child "
            f"links, joint limits, and referenced names. Original error: {error}"
        ) from error

    data = model.createData()
    controlled_joint_names = _get_controlled_joint_names(model)

    if collision_model is not None:
        collision_model.addAllCollisionPairs()
        if srdf_path is not None:
            pin.removeCollisionPairs(model, collision_model, str(srdf_path))
        collision_data = pin.GeometryData(collision_model)

    return PinkRobot(
        directory=urdf_path.parent,
        model=model,
        data=data,
        controlled_joint_names=controlled_joint_names,
        collision_model=collision_model,
        collision_data=collision_data,
        q0=pin.neutral(model),
    )


def load_pink_supported_robot(robot_name: str) -> PinkRobot:
    """Load a pre-configured robot bundled with the library.

    Loads a robot from the shared cuMotion ``robot_configurations`` directory. Each supported
    robot has a subdirectory containing at minimum a ``robot.urdf`` file and optionally
    an SRDF for collision pair configuration.

    Args:
        robot_name: Name of the robot (e.g., "franka", "ur10"). Must match a subdirectory
            under ``robot_configurations/``.

    Returns:
        PinkRobot for the specified robot.

    Raises:
        FileNotFoundError: If the robot name does not correspond to a bundled configuration.
        ValueError: If the bundled URDF or collision geometry cannot be parsed.
        RuntimeError: If Pinocchio cannot apply the bundled SRDF collision exclusions.

    Example:

        .. code-block:: python

            >>> from isaacsim.robot_motion.pink import load_pink_supported_robot

            >>> robot = load_pink_supported_robot("franka")
            >>> "panda_joint1" in robot.controlled_joint_names
            True
    """
    # Keep the staged package path when implementation files are source symlinks.
    package_path = pathlib.Path(__file__).parents[2] / "cumotion"
    robot_directory = package_path / "robot_configurations" / robot_name

    if not robot_directory.exists():
        raise FileNotFoundError(
            f"{robot_directory} is not a valid path. '{robot_name}' may not be a supported robot. "
            f"Available robots are subdirectories of {package_path / 'robot_configurations'}."
        )

    urdf_path = robot_directory / "robot.urdf"
    srdf_path = robot_directory / "robot.srdf"

    return load_pink_robot(
        urdf_path=urdf_path,
        package_dirs=[str(robot_directory)],
        srdf_path=srdf_path if srdf_path.exists() else None,
        build_collision_model=srdf_path.exists(),
    )
