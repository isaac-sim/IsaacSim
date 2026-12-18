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

"""Per-graph-instance policy lifecycle using Kit simulation events."""

from __future__ import annotations

import math
from typing import Any

import carb.eventdispatcher
import omni.usd
from isaacsim.core.experimental.prims import Articulation
from isaacsim.core.simulation_manager import SimulationEvent, SimulationManager
from isaacsim.robot.policy.examples import PolicyArtifact, PolicySpec, RobotPolicyRunner
from isaacsim.robot.policy.examples.graph.authoring import (
    _get_active_policy_engine,
    _validate_robot_target,
    validate_artifact,
)


class PolicyState:
    """Keep one runner alive until Stop, stage closure, release, or a latched execution error."""

    def __init__(self) -> None:
        self.runner: RobotPolicyRunner | None = None
        self.signature: tuple[str, ...] | None = None
        self._engine: str | None = None
        self.failed = False
        self._stop_subscription = SimulationManager.register_callback(self.on_stop, SimulationEvent.SIMULATION_STOPPED)
        self._stage_subscription = carb.eventdispatcher.get_eventdispatcher().observe_event(
            event_name=omni.usd.get_context().stage_event_name(omni.usd.StageEventType.CLOSING),
            on_event=self.on_stop,
            observer_name="RobotPolicyStageLifecycle",
        )

    def on_stop(self, event: Any) -> None:
        """Release runtime resources so the next Play starts with fresh controller state.

        Args:
            event: Simulation stop event.
        """
        self.close()
        self.failed = False

    def step(self, signature: tuple[str, ...], command: Any) -> None:
        """Validate scene timing and advance the runner at the artifact's physics rate.

        Args:
            signature: Robot path, model path, env path, descriptor path, and model digest.
            command: Three finite base-frame planar velocity values.

        Raises:
            ValueError: If the command or timestep is invalid.
            RuntimeError: If the target or artifacts changed during playback, or physics is unsupported.
        """
        if self.signature is not None and self.signature != signature:
            raise RuntimeError("Stop playback before changing the policy target or artifacts.")
        engine = _get_active_policy_engine()
        if self._engine is not None and self._engine != engine:
            raise RuntimeError("Stop playback before changing the physics engine.")
        dt = SimulationManager.get_physics_dt()
        if not math.isfinite(dt) or dt <= 0:
            raise ValueError(
                "Scene physics timestep must be finite and positive. Stop playback and check the Physics Scene."
            )
        command = tuple(float(value) for value in command)
        if len(command) != 3 or not all(math.isfinite(value) for value in command):
            raise ValueError("Policy command must contain three finite values.")
        if self.runner is None:
            robot, model, env, descriptor, digest = signature
            artifact = PolicyArtifact.from_files(model, env, descriptor, model_sha256=digest or None)
            config = validate_artifact(artifact)
            self._validate_dt(dt, config.timing.physics_dt)
            _validate_robot_target(robot)
            runner = RobotPolicyRunner(
                PolicySpec(engines={engine: artifact}),
                prim_path=robot,
                articulation=Articulation(robot, reset_xform_op_properties=False),
            )
            try:
                runner.initialize()
            except Exception:
                runner.close()
                raise
            self.runner = runner
            self.signature = signature
            self._engine = engine
        self._validate_dt(dt, self.runner.physics_dt)
        self.runner.step(dt, command)

    def close(self) -> None:
        """Release the runner and its actuator callbacks; retain lifecycle subscriptions."""
        if self.runner is not None:
            self.runner.close()
            self.runner = None
        self.signature = None
        self._engine = None

    def dispose(self) -> None:
        """Release all owned runtime resources and event subscriptions."""
        self.close()
        if self._stop_subscription is not None:
            SimulationManager.deregister_callback(self._stop_subscription)
            self._stop_subscription = None
        self._stage_subscription = None

    @staticmethod
    def _validate_dt(actual: float, expected: float) -> None:
        """Require the scene timestep to match the policy's exported physics timestep.

        Args:
            actual: Scene physics timestep in seconds.
            expected: Policy physics timestep in seconds.

        Raises:
            ValueError: If the timesteps differ beyond floating-point tolerance.
        """
        if not math.isclose(actual, expected, rel_tol=1e-5, abs_tol=1e-9):
            raise ValueError(
                f"Policy requires {1.0 / expected:g} Hz physics ({expected:g}s per step), "
                f"but the scene is configured for {1.0 / actual:g} Hz ({actual:g}s per step). "
                f"Stop playback and set Physics Scene > Time Steps Per Second to {1.0 / expected:g}."
            )
