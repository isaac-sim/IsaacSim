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

"""Frozen policy spec for the Pollen Robotics MicroDuck flat-terrain velocity policy.

The hosted Isaac Lab checkpoint is a raw RSL-RL state dictionary with a 61-wide observation:
base angular velocity, projected gravity, relative joint positions, joint velocities delayed by
one control step, the last action, the 3-wide velocity command, and 10 head/body pose commands.
Each process wraps its actor in a TorchScript module that accepts the 51-wide binding vector,
applies the one-step velocity delay, and fills the pose commands with their nominal zeros.
"""

from __future__ import annotations

import functools
import hashlib
import io
import tempfile
from collections.abc import Callable, Mapping
from dataclasses import replace
from pathlib import Path
from types import EllipsisType

import yaml

from ..binding import PolicyBinding, Term
from ..env_config import PolicyEnvConfig
from ..spec import PolicyArtifact, PolicySpec, read_artifact_bytes

__all__ = ["disable_usd_actuators", "get_microduck_spec"]

# Trained policy joint order: left leg, neck and head, then right leg.
_JOINT_NAMES = (
    "left_hip_yaw",
    "left_hip_roll",
    "left_hip_pitch",
    "left_knee",
    "left_ankle",
    "neck_pitch",
    "head_pitch",
    "head_yaw",
    "head_roll",
    "right_hip_yaw",
    "right_hip_roll",
    "right_hip_pitch",
    "right_knee",
    "right_ankle",
)
_CHECKPOINT_PATH = (
    "Isaac/IsaacLab/PretrainedCheckpoints/rsl_rl/"
    "IsaacContrib-Velocity-Flat-MicroDuck_recovery_newtonmjwarp_none_rsl_rl.pt"
)
_CHECKPOINT_SHA256 = "80df67490fa2c2ded51cb7539c07cff50827c0a20e6426b797441e1cad219276"
_VELOCITY_START, _VELOCITY_END = 20, 34
_POSE_COMMAND_WIDTH = 10
_NORMALIZER_EPSILON = 0.01
# Deployment settings for the checkpoint; the USD asset supplies the rest.
_ENV_CONFIG = {
    "sim": {"dt": 0.005, "render_interval": 4},
    "decimation": 4,
    "scene": {
        "robot": {
            "init_state": {
                "joint_pos": {
                    "left_hip_roll": -0.0873,
                    "left_hip_pitch": -0.4579,
                    "left_knee": -0.0049,
                    "left_ankle": 0.4530,
                    "neck_pitch": 0.3491,
                    "head_pitch": 0.3491,
                    "right_hip_roll": 0.0873,
                    "right_hip_pitch": 0.4579,
                    "right_knee": 0.0049,
                    "right_ankle": -0.4530,
                },
                "joint_vel": {".*": 0.0},
            },
            "actuators": {
                "servos": {
                    "class_type": "isaaclab.actuators.actuator_pd:IdealPDActuator",
                    "joint_names_expr": [".*"],
                    "stiffness": 0.55,
                    "damping": 0.053,
                }
            },
        }
    },
}


def _export_policy(checkpoint: bytes) -> bytes:
    """Verify the checkpoint and return its actor as serialized TorchScript."""
    import torch

    digest = hashlib.sha256(checkpoint).hexdigest()
    if digest != _CHECKPOINT_SHA256:
        raise ValueError(f"MicroDuck checkpoint digest {digest} does not match the pinned {_CHECKPOINT_SHA256}.")
    actor = torch.load(io.BytesIO(checkpoint), map_location="cpu", weights_only=True)["actor_state_dict"]

    class MicroDuckVelocityPolicy(torch.nn.Module):
        def __init__(self) -> None:
            super().__init__()
            self.register_buffer("mean", actor["obs_normalizer._mean"].reshape(-1).float())
            self.register_buffer("std", actor["obs_normalizer._std"].reshape(-1).float())
            self.register_buffer("previous_velocity", torch.zeros(_VELOCITY_END - _VELOCITY_START))
            self.register_buffer("pose_commands", torch.zeros(_POSE_COMMAND_WIDTH))
            # TorchScript cannot read closed-over globals, so copy the layout constants to attributes.
            self.start, self.end, self.epsilon = _VELOCITY_START, _VELOCITY_END, _NORMALIZER_EPSILON
            layers = []
            for index in (0, 2, 4, 6):
                weight = actor[f"mlp.{index}.weight"]
                layers += [torch.nn.Linear(weight.shape[1], weight.shape[0]), torch.nn.ELU()]
            self.mlp = torch.nn.Sequential(*layers[:-1])
            self.mlp.load_state_dict({k.removeprefix("mlp."): v for k, v in actor.items() if k.startswith("mlp.")})

        def forward(self, observation: torch.Tensor) -> torch.Tensor:
            delayed = self.previous_velocity.clone()
            self.previous_velocity.copy_(observation[self.start : self.end])
            full = torch.cat((observation[: self.start], delayed, observation[self.end :], self.pose_commands))
            return self.mlp((full - self.mean) / (self.std + self.epsilon))

        @torch.jit.export
        def reset(self) -> None:
            self.previous_velocity.zero_()

    buffer = io.BytesIO()
    torch.jit.save(torch.jit.script(MicroDuckVelocityPolicy()), buffer)
    return buffer.getvalue()


def _binding(env_config: PolicyEnvConfig) -> PolicyBinding:
    """Build the 51/14 MicroDuck binding in the trained joint order."""
    defaults = env_config.joint_properties(_JOINT_NAMES).default_positions
    width = len(_JOINT_NAMES)
    return PolicyBinding(
        observation_terms=(
            Term(semantic="base_ang_vel", width=3),
            Term(semantic="projected_gravity", width=3),
            Term(semantic="joint_pos_rel", width=width, joint_names=_JOINT_NAMES, offsets=defaults),
            Term(semantic="joint_vel_rel", width=width, joint_names=_JOINT_NAMES),
            Term(semantic="last_action", width=width),
            Term(semantic="generated_commands", width=3),
        ),
        action_terms=(Term(semantic="joint_position", width=width, joint_names=_JOINT_NAMES, offsets=defaults),),
    )


def disable_usd_actuators(prim_path: str) -> None:
    """Deactivate the asset's ``NewtonActuator`` prims; call it after ``spawn()``.

    Newton cannot initialize them without a drive schema; the env config supplies an ideal PD actuator.

    Args:
        prim_path: Root path of the spawned robot.
    """
    import omni.usd
    from pxr import Usd

    for prim in list(Usd.PrimRange(omni.usd.get_context().get_stage().GetPrimAtPath(prim_path))):
        if prim.GetTypeName() == "NewtonActuator":
            prim.SetActive(False)


@functools.cache
def _get_default_microduck_spec() -> PolicySpec:
    """Download, verify, and export the hosted checkpoint, then build the cached spec.

    Returns:
        The resulting :class:`PolicySpec`.
    """
    from isaacsim.storage.native import get_assets_root_path

    assets_root_path = get_assets_root_path()
    if not assets_root_path:
        raise RuntimeError("Could not resolve the assets root path; check the Isaac Sim asset configuration.")

    payload = _export_policy(read_artifact_bytes(f"{assets_root_path}/{_CHECKPOINT_PATH}"))
    folder = Path(tempfile.mkdtemp(prefix="microduck_"))
    (folder / "policy.pt").write_bytes(payload)
    (folder / "env.yaml").write_text(yaml.safe_dump(_ENV_CONFIG))
    artifact = PolicyArtifact.from_files(
        str(folder / "policy.pt"), str(folder / "env.yaml"), model_sha256=hashlib.sha256(payload).hexdigest()
    )
    return PolicySpec(
        name="microduck_flat_velocity",
        engines={"newton": artifact},
        usd_path=f"{assets_root_path}/Isaac/IsaacLab/Robots/PollenRobotics/MicroDuck/microduck_allcollisions.usd",
        default_spawn_orientation=(1.0, 0.0, 0.0, 0.0),
        binding=_binding,
    )


def get_microduck_spec(
    *,
    engines: Mapping[str, PolicyArtifact] | EllipsisType = ...,
    usd_path: str | Mapping[str, str] | None | EllipsisType = ...,
    name: str | None | EllipsisType = ...,
    default_spawn_position: tuple[float, float, float] | None | EllipsisType = ...,
    default_spawn_orientation: tuple[float, float, float, float] | None | EllipsisType = ...,
    zero_targets_on_initialize: bool | EllipsisType = ...,
    binding: Callable | None | EllipsisType = ...,
) -> PolicySpec:
    """Return the bundled MicroDuck spec; omitted :class:`PolicySpec` fields keep their defaults.

    The first call in each process downloads the hosted checkpoint, verifies its digest, and exports
    it with a generated env config to a temporary folder. The spec deploys on Newton only. After
    ``RobotPolicyRunner.spawn()``, call :func:`disable_usd_actuators` on the robot prim path.

    Args:
        engines: Per-engine artifacts keyed by engine name.
        usd_path: Robot USD path, or an engine-keyed mapping of them.
        name: Diagnostic label used in runner error messages.
        default_spawn_position: World-frame spawn position used when the caller passes none.
        default_spawn_orientation: World-frame WXYZ spawn orientation for the same fallback.
        zero_targets_on_initialize: Reset to the default state and zero all targets on initialize.
        binding: Explicit binding hook used instead of descriptor derivation.

    Returns:
        The resulting :class:`PolicySpec`.
    """
    overrides = {field: value for field, value in locals().items() if value is not ...}
    spec = _get_default_microduck_spec()
    return replace(spec, **overrides) if overrides else spec
