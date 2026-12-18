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

"""Author policy graphs and resolve their artifact inputs in the current Kit stage."""

from __future__ import annotations

import math
from collections.abc import Sequence
from pathlib import Path

import omni.graph.core as og
import omni.usd
from isaacsim.core.experimental.prims import Articulation
from isaacsim.core.experimental.utils import app as app_utils
from isaacsim.core.simulation_manager import SimulationManager
from isaacsim.robot.policy.examples.binding import derive_binding
from isaacsim.robot.policy.examples.env_config import PolicyEnvConfig
from isaacsim.robot.policy.examples.runtime import RobotPolicyRunner
from isaacsim.robot.policy.examples.spec import PolicyArtifact, PolicySpec
from isaacsim.robot.policy.examples.usd_props import spawn_policy_robot
from pxr import Sdf, Usd, UsdPhysics

NODE_TYPE = "isaacsim.robot.policy.examples.RunRobotPolicy"


def _get_active_policy_engine() -> str:
    """Return the active local physics engine supported by the policy runner."""
    engine = SimulationManager.get_active_physics_engine()
    if engine not in ("physx", "newton"):
        raise RuntimeError(f"Policy graphs require PhysX or Newton; active engine is {engine!r}.")
    return engine


def validate_artifact(artifact: PolicyArtifact) -> PolicyEnvConfig:
    """Validate the supported locomotion interface and timing before touching a robot.

    Args:
        artifact: Exported model, environment configuration, and IO descriptor.

    Returns:
        Parsed environment configuration. Model deserialization happens on first execution.

    Raises:
        ValueError: If the model format, descriptor, or timing is outside the supported contract.
    """
    suffix = Path(artifact.model_path.split("://", 1)[-1]).suffix.lower()
    expected_backend = {".pt": "torchscript", ".onnx": "onnx"}.get(suffix)
    if expected_backend is None or artifact.backend != expected_backend:
        raise ValueError(
            "Policy graphs require a .pt TorchScript model or a .onnx ONNX model with a matching backend; "
            f"got {artifact.model_path!r} with backend {artifact.backend!r}."
        )
    binding = derive_binding(artifact.load_descriptor())
    commands = [term for term in binding.observation_terms if term.semantic == "generated_commands"]
    if len(commands) != 1 or commands[0].width != 3:
        raise ValueError("Policy graphs require exactly one planar [vx, vy, yaw_rate] command observation.")
    config = PolicyEnvConfig.from_file(artifact.env_config_path)
    dt = config.timing.physics_dt
    if not math.isfinite(dt) or dt <= 0 or config.timing.decimation < 1:
        raise ValueError("Policy timing requires a positive physics timestep and decimation.")
    return config


def resolve_artifact_path(node_prim: Usd.Prim, name: str, value: str) -> str:
    """Resolve an input path relative to the layer that authored its value.

    Args:
        node_prim: USD prim backing the policy node.
        name: Input name without the ``inputs:`` namespace.
        value: Local filename or asset-service URL supplied to the node.

    Returns:
        An absolute path or URL suitable for ``PolicyArtifact``.

    Raises:
        ValueError: If the path is empty or cannot be anchored to a saved authoring layer.
    """
    if not value:
        raise ValueError(f"Policy input {name} must name an artifact file.")
    if "://" in value or Path(value).is_absolute():
        return value
    attribute = node_prim.GetAttribute(f"inputs:{name}")
    if attribute and not attribute.GetConnections():
        for spec in attribute.GetPropertyStack():
            if spec.HasDefaultValue():
                if not spec.layer.anonymous:
                    # Bare filenames are USD search paths and can fall back to the process cwd.
                    # Explicit layer-relative paths stay anchored even when the file is missing.
                    resolved = Sdf.ComputeAssetPathRelativeToLayer(spec.layer, f"./{value}")
                    if "://" in resolved or Path(resolved).is_absolute():
                        return resolved
                    raise ValueError(f"Could not anchor policy input {name} to layer {spec.layer.identifier!r}.")
                break
    raise ValueError(
        f"Relative policy input {name} requires a saved authoring layer and an unconnected value; "
        "use an absolute path or URL for connected inputs and anonymous stages."
    )


def _validate_robot_target(robot_prim_path: str) -> None:
    """Require a graph target containing one editable articulation.

    Args:
        robot_prim_path: Absolute path of the existing robot.

    Raises:
        ValueError: If the robot is missing, instanced, or ambiguous.
    """
    path = Sdf.Path(robot_prim_path)
    if not path.IsAbsolutePath() or not path.IsPrimPath():
        raise ValueError("Policy target must be one absolute robot prim path.")
    stage = omni.usd.get_context().get_stage()
    prim = stage.GetPrimAtPath(path) if stage else None
    if not prim or not prim.IsActive():
        raise ValueError(f"Policy target does not exist or is inactive: {path}.")
    if prim.IsInstance() or prim.IsInstanceProxy():
        raise ValueError(f"Policy target requires a non-instanceable robot root: {path}.")
    roots = [child for child in Usd.PrimRange(prim) if child.HasAPI(UsdPhysics.ArticulationRootAPI)]
    if len(roots) != 1:
        raise ValueError(f"Policy target requires exactly one articulation under {path}; found {len(roots)}.")


def create_policy_graph(
    robot_prim_path: str,
    artifact: PolicyArtifact,
    *,
    graph_path: str | None = None,
    command: Sequence[float] = (0.0, 0.0, 0.0),
) -> og.Graph:
    """Prepare an existing robot and author a physics-driven policy graph while stopped.

    Spawn properties and startup materials are authored before physics starts. The graph stays
    under the robot by default, so USD referencing remaps its robot relationship. Artifact inputs
    are stored as absolute strings; relative strings are also supported in saved layers, but are
    not USD asset dependencies and are not collected automatically by packaging tools. This
    function does not copy files, export a bundle, or change the scene timestep. Failed setup
    restores the authoring layer, including robot preparation and material edits.

    Args:
        robot_prim_path: Existing non-instanceable robot containing exactly one articulation.
        artifact: Descriptor-supported locomotion artifact to deploy on the active physics engine.
            Use a .pt TorchScript model or .onnx ONNX model with a matching backend.
        graph_path: New graph path; defaults to ``<robot>/ControllerGraph``.
        command: Initial base-frame planar velocity command.

    Returns:
        The newly authored graph.

    Raises:
        RuntimeError: If playback is not stopped or the active engine is unsupported.
        ValueError: If inputs are invalid or the graph already exists.

    Example:

    .. code-block:: python

        from isaacsim.core.experimental.utils import app as app_utils
        from isaacsim.core.simulation_manager import SimulationManager
        from isaacsim.robot.policy.examples import PolicyArtifact, PolicyEnvConfig, create_policy_graph

        # Open a stage containing /World/Robot and a PhysicsScene before running this example.
        app_utils.stop()
        artifact = PolicyArtifact.from_files(
            model_path="/absolute/path/policy.onnx",
            env_config_path="/absolute/path/env.yaml",
            descriptor_path="/absolute/path/IO_descriptors.yaml",
        )
        config = PolicyEnvConfig.from_file(artifact.env_config_path)
        SimulationManager.set_physics_dt(config.timing.physics_dt)
        graph = create_policy_graph("/World/Robot", artifact)
        print(graph.get_path_to_graph())  # /World/Robot/ControllerGraph
    """
    if not app_utils.is_stopped():
        raise RuntimeError("Create policy graphs while the timeline is stopped.")
    engine = _get_active_policy_engine()
    command = tuple(float(value) for value in command)
    if len(command) != 3 or not all(math.isfinite(value) for value in command):
        raise ValueError("Policy command must contain three finite values.")
    config = validate_artifact(artifact)
    stage = omni.usd.get_context().get_stage()
    if stage is None:
        raise RuntimeError("Open a stage before creating a policy graph.")
    graph_path = graph_path or f"{robot_prim_path}/ControllerGraph"
    path = Sdf.Path(graph_path)
    if not path.IsAbsolutePath() or not path.IsPrimPath():
        raise ValueError("Graph path must be an absolute prim path.")
    if stage.GetPrimAtPath(path):
        raise ValueError(f"A prim already exists at {path}.")

    _validate_robot_target(robot_prim_path)

    def absolute(value: str) -> str:
        """Return an asset-service URL unchanged or resolve a local path to an absolute path."""
        return value if "://" in value else str(Path(value).resolve())

    keys = og.Controller.Keys
    edit_layer = stage.GetEditTarget().GetLayer()
    backup = Sdf.Layer.CreateAnonymous()
    backup.TransferContent(edit_layer)
    try:
        spawn_policy_robot(robot_prim_path, "", config.spawn, config.newton_shape_defaults)
        robot = Articulation(robot_prim_path, reset_xform_op_properties=False)
        runner = RobotPolicyRunner(
            PolicySpec(engines={engine: artifact}), prim_path=robot_prim_path, articulation=robot
        )
        try:
            runner.apply_scene_properties()
        finally:
            runner.close()
        graph, _, _, _ = og.Controller.edit(
            {
                "graph_path": graph_path,
                "evaluator_name": "execution",
                "pipeline_stage": og.GraphPipelineStage.GRAPH_PIPELINE_STAGE_ONDEMAND,
            },
            {
                keys.CREATE_NODES: [
                    ("PhysicsStep", "isaacsim.core.nodes.OnPhysicsStep"),
                    ("Policy", NODE_TYPE),
                ],
                keys.CONNECT: [
                    ("PhysicsStep.outputs:step", "Policy.inputs:execIn"),
                ],
                keys.SET_VALUES: [
                    ("Policy.inputs:targetPrim", [Sdf.Path(robot_prim_path)]),
                    ("Policy.inputs:modelPath", absolute(artifact.model_path)),
                    ("Policy.inputs:envConfigPath", absolute(artifact.env_config_path)),
                    ("Policy.inputs:descriptorPath", absolute(artifact.descriptor_path)),
                    ("Policy.inputs:modelSha256", artifact.model_sha256 or ""),
                    ("Policy.inputs:command", command),
                ],
            },
        )
    except Exception:
        # Restore robot properties, materials, and any partially authored graph together.
        edit_layer.TransferContent(backup)
        raise
    return graph
