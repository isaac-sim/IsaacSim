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

"""Internal bridge protocol between SysId optimizers and simulation backends."""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
from typing import TYPE_CHECKING, Protocol, cast, runtime_checkable

import torch

from .parameter_types import SysIdParameterEntry

if TYPE_CHECKING:
    from .rollout_result import SysIdRolloutResult
    from .trajectory import TrajectoryDataset


class SysIdEnvironmentBridgeError(RuntimeError):
    """Raised when the environment bridge is not configured or misused."""


@runtime_checkable
class SysIdEnvironmentBridge(Protocol):
    """Internal interface for vectorized simulation used during SysId rollouts.

    Optimizer backends call this protocol after the extension has wired an active
    simulation bridge. Bridge implementations run a full trajectory under the
    given parameter vectors and return simulated signals aligned with the telemetry
    time indices.

    Each row is one candidate, isolated from the other rows and reset to the
    recorded initial state. The M+1 nominal/perturbation layout is specific to
    finite-difference LM; population optimizers use arbitrary candidate rows.
    Bridges may reuse one environment sequentially when batching is unsupported.
    Device placement and optional derivative-buffer lifetimes remain backend-specific.

    """

    device: torch.device

    @property
    def supports_arbitrary_candidate_batch(self) -> bool:
        """Whether the bridge can evaluate arbitrary candidate rows in parallel."""
        ...

    def set_trajectory(self, trajectory: TrajectoryDataset) -> None:
        """Store the active trajectory for resets and command playback.

        Args:
            trajectory: Telemetry trajectory used by the operation.
        """
        ...

    async def run_rollout_async(
        self,
        theta_per_env: torch.Tensor,
        param_entries: list[SysIdParameterEntry],
        commands: torch.Tensor,
        num_steps: int,
    ) -> SysIdRolloutResult:
        """Run a full trajectory rollout.

        Row convention (all bridges): output row ``k`` is the simulated state at
        measured sample ``k``. Row 0 is the trajectory's initial state (measured
        row 0), and stepping the physics under command row ``k`` produces row
        ``k + 1`` — so the last command row never drives a step. Torque row ``k``
        is the actuation applied AT sample ``k`` (computed from state row ``k``
        and command row ``k``), matching the pre-step measured-torque convention.
        Residuals therefore compare sim row ``k`` against measured row ``k``
        with no time skew.

        Returns:
            Structured simulated signals shaped ``(num_envs, num_steps, *)``
            on ``self.device``.

        Args:
            theta_per_env: Candidate parameter rows with one row per environment.
            param_entries: Metadata describing each theta column.
            commands: Command trajectory shared by the candidate environments.
            num_steps: Number of simulation steps to execute.
        """
        ...

    def cleanup(self, remove_clones: bool = True) -> None:
        """Release subscriptions and cached simulation state.

        Args:
            remove_clones: Whether to remove generated simulation environments.
        """
        ...


class NullSysIdEnvironmentBridge:
    """Sentinel bridge used when no simulation backend is configured."""

    device = torch.device("cpu")
    supports_arbitrary_candidate_batch = False

    _MESSAGE = (
        "SysId environment bridge is not configured. Select a supported simulation backend "
        "and attach it to the optimizer before starting a rollout."
    )

    def set_trajectory(self, trajectory: TrajectoryDataset) -> None:
        """Reject trajectory assignment because no simulation bridge is configured.

        Args:
            trajectory: Telemetry trajectory that cannot be assigned.
        """
        raise SysIdEnvironmentBridgeError(self._MESSAGE)

    def cleanup(self, remove_clones: bool = True) -> None:
        """Leave the unconfigured bridge unchanged.

        Args:
            remove_clones: Ignored because no simulation environments exist.
        """
        _ = remove_clones

    async def run_rollout_async(
        self,
        theta_per_env: torch.Tensor,
        param_entries: list[SysIdParameterEntry],
        commands: torch.Tensor,
        num_steps: int,
    ) -> SysIdRolloutResult:
        """Reject rollout execution because no simulation bridge is configured.

        Args:
            theta_per_env: Candidate parameter rows.
            param_entries: Metadata describing each parameter column.
            commands: Command trajectory.
            num_steps: Requested simulation step count.

        Returns:
            This method does not return.
        """
        raise SysIdEnvironmentBridgeError(self._MESSAGE)


class AsyncBridgeCleanup(Protocol):
    """Optional cleanup callback that can yield application updates."""

    async def __call__(self, remove_clones: bool = True) -> None:
        """Release owned resources, optionally retaining generated clones."""
        ...


class RolloutSignalConfiguration(Protocol):
    """Optional selection of observation channels needed for an evaluation."""

    def __call__(self, *, torque: bool, end_effector_pose: bool, contact_force: bool) -> None:
        """Configure existing signal collection without promising new channels."""
        ...


@dataclass(frozen=True)
class BridgeCapabilities:
    """Typed optional callbacks exercised by existing rollout consumers.

    Resolve when attaching a runtime. An absent or noncallable operation remains
    unsupported; callers retain their existing fallback. USD authoring and live
    application are host responsibilities and deliberately excluded here.
    Derivative flags/context remain queried at use sites because they describe
    configured runtime state, not fixed callback availability.
    """

    validate_parameters: Callable[[list[SysIdParameterEntry]], None] | None = None
    configure_signals: RolloutSignalConfiguration | None = None
    cleanup_async: AsyncBridgeCleanup | None = None
    request_stop: Callable[[], None] | None = None
    release_memory: Callable[[], None] | None = None

    @classmethod
    def resolve(cls, bridge: object) -> BridgeCapabilities:
        """Resolve callable operations, preserving the existing optional semantics.

        Args:
            bridge: Runtime whose optional operations are inspected.

        Returns:
            Bound callbacks for supported operations, otherwise ``None``.
        """

        def callback(name: str) -> object | None:
            """Return the bridge attribute with the given name when it is callable, otherwise None."""
            value = getattr(bridge, name, None)
            return value if callable(value) else None

        return cls(
            validate_parameters=cast(
                Callable[[list[SysIdParameterEntry]], None] | None, callback("validate_parameter_entries")
            ),
            configure_signals=cast(RolloutSignalConfiguration | None, callback("configure_rollout_signals")),
            cleanup_async=cast(AsyncBridgeCleanup | None, callback("cleanup_async")),
            request_stop=cast(Callable[[], None] | None, callback("request_stop")),
            release_memory=cast(Callable[[], None] | None, callback("release_rollout_memory")),
        )
