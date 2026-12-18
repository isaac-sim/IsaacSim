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

"""End-state checks for robot, controller, and recording workloads."""

from __future__ import annotations

import hashlib
import xml.etree.ElementTree as ET
from collections.abc import Sequence
from pathlib import Path
from typing import Any

import numpy as np


def measured_physics_steps(benchmark: Any) -> int:
    """Return the physics steps taken since the measurement boundary.

    Args:
        benchmark: Benchmark whose ``loading_audit`` holds the boundary state.

    Returns:
        Physics steps after the boundary.

    Example:

    .. code-block:: python

        from benchmark_workloads import robots

        steps = robots.measured_physics_steps(benchmark)
    """
    from isaacsim.core.simulation_manager import SimulationManager

    return SimulationManager.get_num_physics_steps() - benchmark.loading_audit["physics_at_completion"]["physics_steps"]


def check_robot_inventory(report: Any, stage: Any, parent: str, paths: Sequence[str]) -> None:
    """Check that exactly the requested robots exist under their parent prim.

    Leftover robots from an earlier population would change the measured workload.

    Args:
        report: Validation report.
        stage: USD stage.
        parent: Parent prim of the robot population.
        paths: Robot prim paths the workload created.

    Example:

    .. code-block:: python

        from benchmark_workloads import robots

        robots.check_robot_inventory(report, stage, "/Robots", ["/Robots/Robot_0", "/Robots/Robot_1"])
    """
    prim = stage.GetPrimAtPath(parent)
    actual = sorted(str(child.GetPath()) for child in prim.GetChildren()) if prim else []
    report.metrics["robot_inventory_count"] = len(actual)
    report.check("robot_inventory", actual == sorted(paths), f"Found {actual[:20]}")


def record_joint_limits(report: Any, positions: Any, lower: Any, upper: Any) -> None:
    """Record how far joints ended beyond their limits, normalized by the joint range.

    Args:
        report: Validation report.
        positions: Joint positions, shape (robots, joints), in native units.
        lower: Lower joint limits, same shape.
        upper: Upper joint limits, same shape.

    Example:

    .. code-block:: python

        from benchmark_workloads import robots

        robots.record_joint_limits(report, positions, lower, upper)
    """
    positions, lower, upper = (np.asarray(value, dtype=np.float64) for value in (positions, lower, upper))
    excess = np.maximum(0.0, np.maximum(lower - positions, positions - upper))
    width = upper - lower
    scalable = np.isfinite(width) & (width > 0)
    fraction = np.divide(excess, width, out=np.zeros_like(excess), where=scalable)
    report.metrics["joint_limit_violations"] = int(np.count_nonzero(excess > 0))
    report.metrics["joint_limit_excess_fraction_max"] = float(np.max(fraction)) if fraction.size else 0.0


def check_motion_targets(report: Any, robot: Any) -> None:
    """Check that the controller's final joint targets are finite and within the joint limits.

    Args:
        report: Validation report.
        robot: ``isaacsim.core.experimental.prims.Articulation`` driven by the controller.

    Example:

    .. code-block:: python

        from benchmark_workloads import robots

        robots.check_motion_targets(report, franka)
    """
    targets = robot.get_dof_position_targets().numpy()
    lower, upper = (value.numpy() for value in robot.get_dof_limits())
    report.check("motion_targets_finite", bool(np.isfinite(targets).all()), "Nonfinite joint targets")
    report.check(
        "motion_targets_within_limits",
        bool(np.all((targets >= lower - 1e-6) & (targets <= upper + 1e-6))),
        "Joint targets outside the joint limits",
    )
    record_joint_limits(report, robot.get_dof_positions().numpy(), lower, upper)


def check_controller_steps(report: Any, controller_steps: int, physics_steps: int) -> None:
    """Check that the controller ran on every measured physics step.

    Args:
        report: Validation report.
        controller_steps: Controller updates during measurement.
        physics_steps: Physics steps during measurement.

    Example:

    .. code-block:: python

        from benchmark_workloads import robots

        robots.check_controller_steps(report, controller_updates, robots.measured_physics_steps(benchmark))
    """
    report.metrics.update(controller_steps=controller_steps, measured_physics_steps=physics_steps)
    report.check(
        "controller_runs_each_physics_step",
        controller_steps > 0 and controller_steps == physics_steps,
        f"{controller_steps} controller updates for {physics_steps} physics steps",
    )


def resolve_tool_attachment(urdf_path: Path, tool_frame: str, body_paths: dict[str, str]) -> dict:
    """Follow fixed URDF joints from a tool frame to a body with a physics pose.

    Matrices use the row-vector convention. A moving joint cannot be replaced by its authored
    origin, so the chain must reach a rigid body through fixed joints only.

    Args:
        urdf_path: Robot URDF.
        tool_frame: Tool link name.
        body_paths: Rigid-body prim path by link name.

    Returns:
        Rigid-body path, the fixed tool-to-body transform, and the URDF digest.

    Raises:
        ValueError: If the tool does not reach a rigid body through fixed joints.

    Example:

    .. code-block:: python

        from benchmark_workloads import robots

        attachment = robots.resolve_tool_attachment(urdf_path, "panda_hand", robots.robot_body_paths(stage, "/panda"))
    """
    data = Path(urdf_path).read_bytes()
    parents = {joint.find("child").get("link"): joint for joint in ET.fromstring(data).findall("joint")}
    current, transform, visited = tool_frame, np.eye(4), []
    while current not in body_paths:
        if current in visited or current not in parents:
            raise ValueError(f"Cannot connect tool {tool_frame} to a physics body at {current}")
        visited.append(current)
        joint = parents[current]
        if joint.get("type") != "fixed":
            raise ValueError(f"Tool attachment crosses a moving joint: {joint.get('name')}")
        origin = joint.find("origin")
        xyz = np.fromstring(origin.get("xyz", "0 0 0") if origin is not None else "0 0 0", sep=" ")
        rpy = np.fromstring(origin.get("rpy", "0 0 0") if origin is not None else "0 0 0", sep=" ")
        if xyz.shape != (3,) or rpy.shape != (3,):
            raise ValueError("Tool attachment has an invalid URDF origin")
        (cr, cp, cy), (sr, sp, sy) = np.cos(rpy), np.sin(rpy)
        rotation = (
            np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
            @ np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
            @ np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
        )
        local = np.eye(4)
        local[:3, :3], local[3, :3] = rotation.T, xyz
        transform = transform @ local
        current = joint.find("parent").get("link")
    return {
        "tool_frame": tool_frame,
        "body_path": body_paths[current],
        "tool_to_body": transform.tolist(),
        "urdf_sha256": hashlib.sha256(data).hexdigest(),
    }


def robot_body_paths(stage: Any, root: str) -> dict[str, str]:
    """Return the rigid-body prim paths under a robot, keyed by prim name.

    Args:
        stage: USD stage.
        root: Robot root prim.

    Returns:
        Rigid-body prim path by name.

    Raises:
        ValueError: If two rigid bodies share a name.

    Example:

    .. code-block:: python

        from benchmark_workloads import robots

        bodies = robots.robot_body_paths(stage, "/panda")
    """
    from pxr import Usd, UsdPhysics

    paths = {}
    for prim in Usd.PrimRange(stage.GetPrimAtPath(root)):
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            if prim.GetName() in paths:
                raise ValueError(f"Ambiguous robot link name: {prim.GetName()}")
            paths[prim.GetName()] = str(prim.GetPath())
    return paths


def collect_tool_endpoint(report: Any, attachment: dict, target_position: Any, target_orientation: Any) -> None:
    """Record the tool pose from its PhysX body and its error to the motion target.

    Args:
        report: Validation report.
        attachment: Result of ``resolve_tool_attachment``.
        target_position: Target position in meters.
        target_orientation: Target orientation, wxyz.

    Raises:
        ValueError: If the tool body is not unique or its pose is invalid.

    Example:

    .. code-block:: python

        from benchmark_workloads import robots

        robots.collect_tool_endpoint(report, attachment, target_position, target_orientation)
    """
    from isaacsim.core.simulation_manager import SimulationManager
    from pxr import Gf

    view = SimulationManager.get_physics_simulation_view().create_rigid_body_view(attachment["body_path"])
    if view.count != 1:
        raise ValueError(f"Expected one tool body: {attachment['body_path']}")
    pose = view.get_transforms().numpy()[0]  # xyz, then xyzw
    if pose.shape != (7,) or not np.isfinite(pose).all():
        raise ValueError("The tool body pose is invalid")
    body = Gf.Matrix4d().SetRotate(Gf.Quatd(float(pose[6]), Gf.Vec3d(*map(float, pose[3:6]))))
    body.SetTranslateOnly(Gf.Vec3d(*map(float, pose[:3])))
    tool = Gf.Matrix4d(attachment["tool_to_body"]) * body
    quaternion = tool.ExtractRotationQuat()
    position = report.save_array("tool_position_m", list(tool.ExtractTranslation()))
    orientation = report.save_array("tool_orientation_wxyz", [quaternion.GetReal(), *quaternion.GetImaginary()])
    target_position = np.asarray(target_position, dtype=np.float64).reshape(3)
    target_orientation = np.asarray(target_orientation, dtype=np.float64).reshape(4)
    report.metrics["tool_position_error_m"] = float(np.linalg.norm(position - target_position))
    dot = abs(float(np.dot(orientation, target_orientation / np.linalg.norm(target_orientation))))
    report.metrics["tool_orientation_error_rad"] = float(2 * np.arccos(np.clip(dot, 0.0, 1.0)))
    report.details["tool_attachment"] = attachment


def check_recording(report: Any, directory: Path, expected_steps: int, live_state: dict[str, Any]) -> None:
    """Check a MobilityGen recording: one state file per measured step that ends at the live state.

    Saves the recorded trajectory (``recorded_positions_m``) for reference comparison.

    Args:
        report: Validation report.
        directory: Recording directory, after the writer has closed.
        expected_steps: Measured steps, one record each.
        live_state: State keys and the live values that the last record must hold.

    Example:

    .. code-block:: python

        from benchmark_workloads import robots

        robots.check_recording(report, Path(recording_path), num_steps, {"robot.position": position})
    """
    files = sorted((Path(directory) / "state" / "common").glob("*.npz"))
    names = [f"{index:08d}.npz" for index in range(expected_steps)]
    report.metrics["recording_frame_count"] = len(files)
    report.check("recording_frame_inventory", expected_steps > 0 and [file.name for file in files] == names)
    positions = []
    for file in files:
        with np.load(file, allow_pickle=False) as archive:
            if "robot.position" in archive.files:
                positions.append(archive["robot.position"])
    if positions:
        report.save_array("recorded_positions_m", np.asarray(positions))
    mismatched = []
    if files:
        with np.load(files[-1], allow_pickle=False) as archive:
            for key, value in live_state.items():
                if key not in archive.files or not np.allclose(archive[key], value, rtol=0, atol=1e-6):
                    mismatched.append(key)
    report.check("recording_matches_state", bool(files) and not mismatched, f"Last record differs: {mismatched}")
