# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES.
# SPDX-License-Identifier: Apache-2.0

"""Author reusable Motion Generation action graphs on an existing stage."""

from __future__ import annotations

from typing import Literal

import isaacsim.core.experimental.utils.app as app_utils
import omni.graph.core as og
import omni.usd
from isaacsim.core.experimental.prims import Articulation
from pxr import Gf, Sdf, Usd, UsdPhysics, UsdUI


def create_controller_graph(
    robot_path: str, *, goal: Literal["joint", "spatial"], read_feedback: bool = False
) -> Usd.Prim:
    """Create a wired graph and fill its RobotSpec joint names from the robot.

    Args:
        robot_path: Path to an articulation root or a prim containing exactly one.
        goal: Which state composer supplies the controller's setpoint.
        read_feedback: Whether to read current joint state for the controller.

    Returns:
        Prim of the generated action graph. Node prim names match their node types without the namespace.
        Configure the controller factory, site names, and setpoint before playback.

    Raises:
        ValueError: If the goal or selected robot is invalid.
        RuntimeError: If no stage is open or playback is running or paused.
    """
    goal_types = {"joint": "ComposeRobotStateFromJointState", "spatial": "ComposeRobotStateFromSpatialState"}
    if goal not in goal_types:
        raise ValueError("Choose a joint or spatial setpoint.")
    goal_node = goal_types[goal]

    stage = omni.usd.get_context().get_stage()
    if stage is None:
        raise RuntimeError("Open a stage before creating the controller graph.")
    if not app_utils.is_stopped():
        raise RuntimeError("Stop playback before creating the controller graph.")
    if not Sdf.Path.IsValidPathString(robot_path):
        raise ValueError("Select a robot prim on the stage.")
    path = Sdf.Path(robot_path)
    if not path.IsAbsolutePath() or not path.IsPrimPath():
        raise ValueError("Select a robot using its absolute prim path.")
    robot = stage.GetPrimAtPath(path)
    if not robot:
        raise ValueError(f"No prim exists at {robot_path}.")
    roots = [prim for prim in Usd.PrimRange(robot) if prim.HasAPI(UsdPhysics.ArticulationRootAPI)]
    if len(roots) != 1:
        raise ValueError("Select an articulation root or a prim containing exactly one articulation.")
    root_path = str(roots[0].GetPath())
    joints = Articulation(root_path).dof_names
    if not joints:
        raise ValueError("The articulation has no controllable joints.")

    prefix = "isaacsim.robot_motion.nodes."
    node_types = [
        "omni.graph.action.OnPlaybackTick",
        "isaacsim.core.nodes.IsaacReadSimulationTime",
        prefix + "CreateRobotSpec",
        prefix + "CreateController",
        prefix + goal_node,
        prefix + "ControllerRuntime",
        prefix + "ApplyJointState",
    ]
    values = [("CreateRobotSpec.inputs:jointNames", joints), ("ApplyJointState.inputs:robotPath", root_path)]
    connections = [
        ("OnPlaybackTick.outputs:tick", "CreateRobotSpec.inputs:execIn"),
        ("CreateRobotSpec.outputs:execOut", "CreateController.inputs:execIn"),
        ("CreateController.outputs:execOut", f"{goal_node}.inputs:execIn"),
        ("ControllerRuntime.outputs:execOut", "ApplyJointState.inputs:execIn"),
        ("CreateRobotSpec.outputs:robotSpec", "CreateController.inputs:robotSpec"),
        ("CreateController.outputs:robotSpec", f"{goal_node}.inputs:robotSpec"),
        ("CreateController.outputs:controller", "ControllerRuntime.inputs:controller"),
        (f"{goal_node}.outputs:robotState", "ControllerRuntime.inputs:setpointState"),
        ("ControllerRuntime.outputs:desiredState", "ApplyJointState.inputs:robotState"),
    ]
    times = [goal_node, "ControllerRuntime", "ApplyJointState"]
    layout = ["OnPlaybackTick", "CreateRobotSpec", "CreateController", goal_node]
    if read_feedback:
        node_types.append(prefix + "ReadRobotState")
        values.append(("ReadRobotState.inputs:robotPath", root_path))
        connections.extend(
            [
                (f"{goal_node}.outputs:execOut", "ReadRobotState.inputs:execIn"),
                ("ReadRobotState.outputs:execOut", "ControllerRuntime.inputs:execIn"),
                ("CreateRobotSpec.outputs:robotSpec", "ReadRobotState.inputs:robotSpec"),
                ("ReadRobotState.outputs:robotState", "ControllerRuntime.inputs:estimatedState"),
            ]
        )
        times.append("ReadRobotState")
        layout.append("ReadRobotState")
    else:
        connections.append((f"{goal_node}.outputs:execOut", "ControllerRuntime.inputs:execIn"))
    layout.extend(["ControllerRuntime", "ApplyJointState"])
    connections.extend(("IsaacReadSimulationTime.outputs:simulationTime", f"{name}.inputs:time") for name in times)

    nodes = [(node_type.rsplit(".", 1)[-1], node_type) for node_type in node_types]
    graph_path = omni.usd.get_stage_next_free_path(stage, "/MotionGenerationGraph", False)
    keys = og.Controller.Keys
    og.Controller.edit(
        {"graph_path": graph_path, "evaluator_name": "execution"},
        {keys.CREATE_NODES: nodes, keys.SET_VALUES: values, keys.CONNECT: connections},
    )
    for index, name in enumerate(layout):
        prim = stage.GetPrimAtPath(f"{graph_path}/{name}")
        y = -230 if name == goal_node else 130 if name == "ReadRobotState" else 0
        UsdUI.NodeGraphNodeAPI.Apply(prim).CreatePosAttr().Set(Gf.Vec2f(index * 360, y))
    clock = stage.GetPrimAtPath(graph_path + "/IsaacReadSimulationTime")
    UsdUI.NodeGraphNodeAPI.Apply(clock).CreatePosAttr().Set(Gf.Vec2f(720, 510))
    return stage.GetPrimAtPath(graph_path)
