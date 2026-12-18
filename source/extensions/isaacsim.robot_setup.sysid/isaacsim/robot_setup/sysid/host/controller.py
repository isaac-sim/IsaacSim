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

"""Shared SysID run preparation and execution helpers."""

from __future__ import annotations

from collections.abc import Callable
from contextlib import ExitStack, nullcontext
from dataclasses import dataclass, replace
from importlib import metadata
from typing import TYPE_CHECKING

import carb
import numpy as np
import torch

from ..calibration.analytical_presolve import (
    AnalyticalPresolveResult,
    run_analytical_presolve,
)
from ..calibration.optimizers import create_optimizer
from ..calibration.optimizers.optimizer_base import Optimizer, OptimizerConfig
from ..calibration.optimizers.optimizer_config import (
    _BACKEND_TO_LABEL,
    OptimizerBackend,
    OptimizerBackendConfig,
    resolve_backend,
)
from ..calibration.parameter_apply import ParameterApplyState
from ..calibration.parameter_space import ParameterSpace
from ..calibration.telemetry_quality import TelemetryQualityReport
from ..contracts.actuator_compatibility import (
    NEWTON_SOLVER_FEATHERSTONE_DIFF,
    PHYSICS_BACKEND_NEWTON,
    SIMULATION_ENGINE_NEWTON,
    resolve_simulation_compatibility,
)
from ..contracts.env_bridge import SysIdEnvironmentBridge
from ..contracts.parameter_types import SysIdParameterEntry, SysIdParameterType
from ..contracts.trajectory import TrajectoryDataset
from ..ingest import load_trajectory
from ..ingest.trajectory_resampling import ResamplingDiagnostic, resample_trajectory_for_rollout
from ..ingest.trajectory_segments import (
    TrajectoryChunk,
    build_auto_chunks,
    build_trajectory_chunks,
    make_default_train_chunk,
    split_train_validation_chunks,
)
from ..run_spec import SysIdRunSpec
from ..usd.dynamics_context import build_fixed_base_context_from_usd
from ..usd.parameter_io import write_parameter_baselines
from .check_report import (
    SysIdCheckBlockedError,
    SysIdCheckReport,
    build_sysid_check_report,
    stack_presolve_training_data,
)
from .preflight import SysIdRunPreflight, preflight_sysid_run_spec, rollout_requires_uniform_timestamps
from .preparation import build_parameter_space, optimizer_vectors
from .training_logs import attach_companion_training_details, phase_chunks_from_metadata

if TYPE_CHECKING:
    from pxr import Usd

OptimizerFactory = Callable[[OptimizerBackend], Optimizer]
BridgeFactory = Callable[..., SysIdEnvironmentBridge]
_DEFAULT_PHYSICS_DT = 1.0 / 60.0
_SOLVER_SPECIFIC_USD_PARAMETER_TYPES = {
    SysIdParameterType.JOINT_FRICTION,
    SysIdParameterType.JOINT_ARMATURE,
}


@dataclass
class SysIdPreparedRun:
    """Prepared inputs, derived diagnostics, and live runtime collaborators.

    The host owns ``stage`` and timeline. The session arranges cleanup through
    ``optimizer``; the bridge owns its clones/buffers. Trajectories and parameter
    vectors retain existing ordering and timing semantics. This live bundle is
    internal and is not a portable request or a serializable model snapshot.
    """

    raw_trajectory: TrajectoryDataset
    trajectory: TrajectoryDataset
    train_chunks: list[TrajectoryChunk]
    validation_chunks: list[TrajectoryChunk]
    parameter_space: ParameterSpace
    link_paths: list[str]
    joint_paths: list[str]
    param_entries: list[SysIdParameterEntry]
    optimizer: Optimizer
    bridge: SysIdEnvironmentBridge
    stage: Usd.Stage
    config: OptimizerConfig
    resolved_backend: OptimizerBackend
    backend_label: str
    preflight: SysIdRunPreflight
    analytical_presolve: AnalyticalPresolveResult | None = None
    resampling_diagnostics: list[ResamplingDiagnostic] | None = None
    simulation_engine: str = "isaac_sim"
    physics_backend: str = ""
    physics_solver: str = ""
    newton_config: dict | None = None
    check_report: SysIdCheckReport | None = None
    theta_authored_initial: torch.Tensor | None = None
    telemetry_quality: TelemetryQualityReport | None = None


def _cleanup_failed_preparation(bridge: SysIdEnvironmentBridge, optimizer: Optimizer) -> None:
    """Release an acquired bridge without replacing the preparation failure.

    Args:
        bridge: Runtime whose ownership was not transferred to a prepared run.
        optimizer: Optimizer that may already have attached the acquired runtime.
    """
    try:
        attached = optimizer.get_bridge() is bridge
    except Exception as exc:
        carb.log_warn(f"SysId: could not inspect bridge attachment during preparation cleanup: {exc}")
        attached = False
    try:
        if attached:
            # Also clear evaluator caches/references, including a partial attachment.
            optimizer.cleanup_bridge(remove_clones=True)
        else:
            bridge.cleanup(remove_clones=True)
    except Exception as exc:
        carb.log_warn(f"SysId: bridge cleanup after preparation failure also failed: {exc}")


class SysIdRunController:
    """Build and prepare SysID from GUI run settings.

    Args:
        spec: Constructor value for ``spec``.
        optimizer_factory: Constructor value for ``optimizer_factory``.
        bridge_factory: Constructor value for ``bridge_factory``.
    """

    def __init__(
        self,
        spec: SysIdRunSpec,
        *,
        optimizer_factory: OptimizerFactory = create_optimizer,
        bridge_factory: BridgeFactory | None = None,
    ) -> None:
        self.spec = spec
        self._optimizer_factory = optimizer_factory
        self._bridge_factory = bridge_factory

    def preflight(  # noqa: D102
        self,
        *,
        stage=None,  # noqa: ANN001
        trajectory: TrajectoryDataset | None = None,
        timeline_playing: bool | None = None,
        allow_empty_parameters: bool = False,
    ) -> SysIdRunPreflight:
        return preflight_sysid_run_spec(
            self.spec,
            stage=stage,
            trajectory=trajectory,
            timeline_playing=timeline_playing,
            allow_empty_parameters=allow_empty_parameters,
        )

    def load_trajectory(self) -> TrajectoryDataset:  # noqa: D102
        return load_run_trajectory(self.spec)

    def prepare(
        self,
        stage,  # noqa: ANN001
        *,
        trajectory: TrajectoryDataset | None = None,
        train_chunks: list[TrajectoryChunk] | None = None,
        validation_chunks: list[TrajectoryChunk] | None = None,
        timeline_playing: bool | None = None,
        allow_empty_parameters: bool = False,
        enforce_check: bool = True,
        preflight: SysIdRunPreflight | None = None,
        check_report: SysIdCheckReport | None = None,
    ) -> SysIdPreparedRun:
        """Validate the run, then assemble everything a session needs to solve it.

        The gates run before the expensive work, in this order: preflight errors,
        chunk building and resampling, then the Check. The bridge is acquired only
        for a run that passed them.

        Args:
            stage: Stage containing the robot.
            trajectory: Loaded telemetry; loaded from the spec when omitted.
            train_chunks: Training chunks to use instead of the spec's segmentation.
            validation_chunks: Validation chunks to use instead of the spec's segmentation.
            timeline_playing: Whether the Kit timeline is playing, when known.
            allow_empty_parameters: Allow a run that selects no parameter.
            enforce_check: Refuse a run whose Check decision has blockers, unless
                ``solver.ignore_check_blockers`` is set. Callers that prepare a runtime
                without solving pass ``False``.
            preflight: Preflight of this stage and trajectory that the caller already ran;
                it is run here when omitted.
            check_report: Check report that the caller already built for the chunks of
                :meth:`build_rollout_chunks`; it is built here when omitted. Its decision
                is enforced either way.

        Returns:
            Prepared run whose optimizer owns the acquired bridge.

        Raises:
            ValueError: Preflight reported an error, or the chunks cannot be built or resampled.
            SysIdCheckBlockedError: The Check decision blocks the solve and is enforced.
            RuntimeError: The Check report could not be built.
        """
        raw_trajectory = trajectory or self.load_trajectory()
        if preflight is None:
            preflight = self.preflight(
                stage=stage,
                trajectory=raw_trajectory,
                timeline_playing=timeline_playing,
                allow_empty_parameters=allow_empty_parameters,
            )
        preflight.raise_for_errors()
        train_chunks, validation_chunks, resampling_diagnostics = self.build_rollout_chunks(
            stage, raw_trajectory, train_chunks=train_chunks, validation_chunks=validation_chunks
        )
        if check_report is None:
            check_report = self._build_check_report(stage, raw_trajectory, train_chunks, validation_chunks)
        if enforce_check and not self.spec.solver.ignore_check_blockers:
            # The session enforces the same decision; refusing here spares a blocked run the bridge.
            decision = check_report.decision()
            if not decision.can_execute:
                raise SysIdCheckBlockedError(decision)

        compatibility = resolve_simulation_compatibility(self.spec.simulation)
        active_trajectory = train_chunks[0].trajectory
        parameter_space, link_paths, joint_paths = build_parameter_space(self.spec, stage, active_trajectory)
        param_entries, theta_initial, theta_min, theta_max = optimizer_vectors(
            self.spec,
            allow_empty=allow_empty_parameters,
        )
        # Preserve the launch values before analytical presolve can replace the
        # solver seed.  Reports and untuned validation must never call a
        # presolved seed "untuned".
        theta_authored_initial = theta_initial.detach().cpu().clone()
        residual_cfg = self.spec.residuals.to_config()
        backend_cfg = self.spec.solver.to_backend_config()
        backend_cfg.differentiable_bridge = self._uses_differentiable_newton()
        _apply_multichunk_jacobian_policy(backend_cfg, chunk_count=len(train_chunks))
        resolved_backend = resolve_backend(backend_cfg, len(param_entries), residual_cfg, param_entries)
        backend_label = _BACKEND_TO_LABEL.get(resolved_backend, resolved_backend.value)
        analytical_presolve = None
        theta_fallback = None
        if backend_cfg.use_analytical_presolve:
            analytical_presolve = _apply_analytical_presolve(
                stage,
                parameter_space,
                link_paths,
                joint_paths,
                active_trajectory,
                train_chunks,
                param_entries,
                theta_initial,
                theta_min,
                theta_max,
                residual_cfg,
                resolved_backend,
                max_rollout_steps=int(self.spec.solver.max_rollout_steps),
                check_result=check_report.presolve_result,
            )
            seed = analytical_presolve.theta_seed
            if not torch.equal(
                seed.detach().cpu().to(dtype=torch.float32),
                theta_initial.detach().cpu().to(dtype=torch.float32),
            ):
                theta_fallback = theta_initial
            theta_initial = seed

        optimizer = self._optimizer_factory(resolved_backend)
        optimizer.set_residual_config(residual_cfg)
        optimizer.set_parameter_space(parameter_space)

        bridge = self._create_bridge(
            stage=stage,
            parameter_space=parameter_space,
            link_paths=link_paths,
            joint_paths=joint_paths,
            residual_cfg=residual_cfg,
        )
        with ExitStack() as resources:
            resources.callback(_cleanup_failed_preparation, bridge, optimizer)
            bridge.set_trajectory(active_trajectory)
            validate = getattr(bridge, "validate_parameter_entries", None)
            if callable(validate):
                validate(param_entries)
            optimizer.set_bridge(bridge)

            config = OptimizerConfig(
                trajectory=active_trajectory,
                param_entries=param_entries,
                theta_initial=theta_initial,
                theta_min=theta_min,
                theta_max=theta_max,
                epsilon=float(self.spec.solver.epsilon),
                damping_initial=float(self.spec.solver.damping_initial),
                max_iterations=int(self.spec.solver.max_iterations),
                max_rollout_steps=max(2, int(self.spec.solver.max_rollout_steps)),
                use_analytical_jacobian=backend_cfg.use_analytical_jacobian,
                num_links=max(1, len(link_paths)),
                residual_weight_config=residual_cfg,
                backend_config=backend_cfg,
                training_segments=train_chunks,
                theta_fallback=theta_fallback,
                theta_authored_initial=theta_authored_initial,
            )

            newton_config = None
            if compatibility.physics_backend == PHYSICS_BACKEND_NEWTON:
                newton_config = dict(self.spec.simulation.newton.__dict__)
                newton_config["dependency_versions"] = _newton_dependency_versions()
                newton_config["runtime"] = compatibility.runtime
                newton_config["physics_backend"] = compatibility.physics_backend
                newton_config["actuator_runtime"] = compatibility.actuator_runtime
                actuator_metadata = getattr(bridge, "actuator_metadata", None)
                if isinstance(actuator_metadata, dict):
                    newton_config.update(actuator_metadata)

            prepared = SysIdPreparedRun(
                raw_trajectory=raw_trajectory,
                trajectory=active_trajectory,
                train_chunks=train_chunks,
                validation_chunks=validation_chunks,
                parameter_space=parameter_space,
                link_paths=link_paths,
                joint_paths=joint_paths,
                param_entries=param_entries,
                optimizer=optimizer,
                bridge=bridge,
                stage=stage,
                config=config,
                resolved_backend=resolved_backend,
                backend_label=backend_label,
                preflight=preflight,
                analytical_presolve=analytical_presolve,
                resampling_diagnostics=resampling_diagnostics,
                simulation_engine=self.spec.simulation.engine,
                physics_backend=compatibility.physics_backend,
                physics_solver=compatibility.physics_solver,
                newton_config=newton_config,
                check_report=check_report,
                telemetry_quality=check_report.telemetry_quality_report,
                theta_authored_initial=theta_authored_initial,
            )
            # Preparation has succeeded; the returned optimizer/session owns cleanup.
            resources.pop_all()
            return prepared

    def build_rollout_chunks(
        self,
        stage,  # noqa: ANN001
        trajectory: TrajectoryDataset,
        *,
        train_chunks: list[TrajectoryChunk] | None = None,
        validation_chunks: list[TrajectoryChunk] | None = None,
    ) -> tuple[list[TrajectoryChunk], list[TrajectoryChunk], list[ResamplingDiagnostic]]:
        """Build the training and validation chunks on the sample grid the rollouts run on.

        This is the chunking and resampling of :meth:`prepare`, so a caller that checks a
        setup before solving it sees the data the solve will use.

        Args:
            stage: Stage the physics timestep is resolved from.
            trajectory: Loaded recording.
            train_chunks: Training chunks to resample instead of segmenting the recording.
            validation_chunks: Validation chunks to resample instead of segmenting the recording.

        Returns:
            Resampled training chunks, resampled validation chunks, and one resampling
            diagnostic per chunk.

        Raises:
            ValueError: There is no training chunk, or a chunk cannot be segmented or resampled.

        Example:

        .. code-block:: python

            >>> controller = SysIdRunController(spec)  # doctest: +SKIP
            >>> train, validation, diagnostics = controller.build_rollout_chunks(stage, trajectory)  # doctest: +SKIP
        """
        if train_chunks is None or validation_chunks is None:
            train_chunks, validation_chunks = build_segmented_chunks(self.spec, trajectory)
        if not train_chunks:
            raise ValueError("SysID run requires at least one training chunk.")
        return self._resample_chunks(stage, trajectory, train_chunks, validation_chunks)

    def _build_check_report(
        self,
        stage,  # noqa: ANN001
        trajectory: TrajectoryDataset,
        train_chunks: list[TrajectoryChunk],
        validation_chunks: list[TrajectoryChunk],
    ) -> SysIdCheckReport:
        """Build and log the Check report for the chunks the solve will use.

        Args:
            stage: Stage containing the robot.
            trajectory: Loaded recording.
            train_chunks: Resampled training chunks.
            validation_chunks: Resampled validation chunks.

        Returns:
            Check report for the prepared data.

        Raises:
            RuntimeError: The report could not be built.
        """
        try:
            check_report = build_sysid_check_report(
                self.spec,
                stage=stage,
                trajectory=trajectory,
                train_chunks=train_chunks,
                validation_chunks=validation_chunks,
            )
            for line in check_report.summary_lines():
                if "[warning]" in line or "[error]" in line:
                    carb.log_warn(f"SysId check: {line}")
                else:
                    carb.log_info(f"SysId check: {line}")
        except Exception as exc:
            raise RuntimeError(f"SysId pre-solve check report failed: {exc}") from exc
        return check_report

    def _resample_chunks(
        self,
        stage,  # noqa: ANN001
        trajectory: TrajectoryDataset,
        train_chunks: list[TrajectoryChunk],
        validation_chunks: list[TrajectoryChunk],
    ) -> tuple[list[TrajectoryChunk], list[TrajectoryChunk], list[ResamplingDiagnostic]]:
        """Put the chunks on the sample grid the rollouts run on."""
        return _resample_chunks_for_rollout(
            train_chunks,
            validation_chunks,
            physics_dt=self._rollout_sample_dt(stage, trajectory),
            sampling_config=self.spec.sampling.to_config(),
            require_uniform=rollout_requires_uniform_timestamps(self.spec.simulation),
            max_rollout_steps=max(2, int(self.spec.solver.max_rollout_steps)),
        )

    def rollout_sample_counts(self, stage, trajectory: TrajectoryDataset) -> list[int]:  # noqa: ANN001
        """Count the samples each training and validation rollout is compared on.

        Args:
            stage: Stage the physics timestep is resolved from.
            trajectory: Loaded recording.

        Returns:
            Sample count of every rollout, training chunks first.
        """
        train_chunks, validation_chunks, _ = self.build_rollout_chunks(stage, trajectory)
        budget = max(1, int(self.spec.solver.max_rollout_steps))
        return [min(int(chunk.trajectory.commands.shape[0]), budget) for chunk in (*train_chunks, *validation_chunks)]

    def _rollout_physics_dt(self, stage) -> float:  # noqa: ANN001
        """Resolve the physics timestep of the engine that runs the rollouts."""
        return _physics_dt(stage, standalone_newton=self.spec.simulation.engine == SIMULATION_ENGINE_NEWTON)

    def _rollout_sample_dt(self, stage, trajectory: TrajectoryDataset) -> float:  # noqa: ANN001
        """Resolve the time between the samples a rollout is compared on.

        The in-app engine takes one physics step per sample, so its samples sit on the physics
        timestep. The standalone Newton bridges take as many physics steps between two samples
        as the recording's period needs, so their samples stay at the recording's rate and the
        rollout step budget covers the same span of the recording at any physics rate.

        Args:
            stage: Stage the physics timestep is resolved from.
            trajectory: Loaded recording.

        Returns:
            Sample period in seconds, never shorter than the physics timestep.
        """
        physics_dt = self._rollout_physics_dt(stage)
        if self.spec.simulation.engine != SIMULATION_ENGINE_NEWTON:
            return physics_dt
        periods = np.diff(np.asarray(trajectory.times, dtype=np.float64).reshape(-1))
        periods = periods[np.isfinite(periods) & (periods > 0.0)]
        if periods.size == 0:
            return physics_dt
        return max(physics_dt, float(np.median(periods)))

    def _uses_differentiable_newton(self) -> bool:
        """Check whether this run targets the contact-free differentiable Newton bridge.

        Returns:
            True when the configured engine and solver require the differentiable bridge.
        """
        return (
            self.spec.simulation.engine == SIMULATION_ENGINE_NEWTON
            and self.spec.simulation.newton.solver == NEWTON_SOLVER_FEATHERSTONE_DIFF
        )

    def _create_bridge(  # noqa: ANN202
        self,
        *,
        stage,  # noqa: ANN001
        parameter_space: ParameterSpace,
        link_paths: list[str],
        joint_paths: list[str],
        residual_cfg,  # noqa: ANN001
    ):
        """Create the environment bridge for the run.

        A configured bridge factory takes precedence. Otherwise the differentiable Newton bridge is used when the run
        needs it, and the standard Isaac Sim bridge in every other case.

        Args:
            stage: USD stage that contains the robot.
            parameter_space: Parameter space with the captured baselines.
            link_paths: Prim paths of the articulation links.
            joint_paths: Prim paths of the selected joints.
            residual_cfg: Residual configuration that supplies the end-effector link index.

        Returns:
            The environment bridge.
        """
        compatibility = resolve_simulation_compatibility(self.spec.simulation)
        if self._bridge_factory is not None:
            return self._bridge_factory(
                stage=stage,
                parameter_space=parameter_space,
                link_paths=link_paths,
                joint_paths=joint_paths,
                simulation_engine=self.spec.simulation.engine,
                offline_stepping=self.spec.simulation.offline_stepping,
                physics_backend=compatibility.physics_backend,
                actuator_runtime=compatibility.actuator_runtime,
                explicit_actuator_policy=self.spec.simulation.explicit_actuator_policy,
                selected_dof_paths=joint_paths,
                newton_config=self.spec.simulation.newton,
                robot_prim_path=self.spec.simulation.robot_prim_path,
                source_env_path=self.spec.simulation.source_env_path,
                env_paths_root=self.spec.simulation.env_paths_root,
                use_parallel_clones=self.spec.simulation.parallel_clones,
                clone_spacing=self.spec.simulation.clone_spacing,
                co_locate_clones=(
                    self.spec.simulation.co_locate_clones if self.spec.simulation.parallel_clones else True
                ),
                fabric_clones=(self.spec.simulation.fabric_clones if self.spec.simulation.parallel_clones else False),
                end_effector_link_index=residual_cfg.end_effector_link_index,
            )
        if self._uses_differentiable_newton():
            from ..runtimes.newton_featherstone import NewtonDifferentiableSysIdBridge

            return NewtonDifferentiableSysIdBridge(
                robot_prim_path=self.spec.simulation.robot_prim_path,
                stage_path=self.spec.stage.input_path,
                stage=stage,
                newton_config=self.spec.simulation.newton,
                joint_baselines=parameter_space.baseline.usd_joint_snapshots,
                joint_paths=joint_paths,
                link_paths=link_paths,
                physics_dt=self._rollout_physics_dt(stage),
                num_joints=len(joint_paths),
                actuator_runtime=compatibility.actuator_runtime,
            )
        if self.spec.simulation.engine == SIMULATION_ENGINE_NEWTON:
            from ..runtimes.newton_mujoco import NewtonSysIdBridge

            return NewtonSysIdBridge(
                robot_prim_path=self.spec.simulation.robot_prim_path,
                stage_path=self.spec.stage.input_path,
                stage=stage,
                newton_config=self.spec.simulation.newton,
                joint_baselines=parameter_space.baseline.usd_joint_snapshots,
                joint_paths=joint_paths,
                link_paths=link_paths,
                physics_dt=self._rollout_physics_dt(stage),
                num_joints=len(joint_paths),
                actuator_runtime=compatibility.actuator_runtime,
                explicit_actuator_policy=self.spec.simulation.explicit_actuator_policy,
            )
        from ..runtimes.isaac_sim import IsaacSimSysIdBridge

        return IsaacSimSysIdBridge(
            robot_prim_path=self.spec.simulation.robot_prim_path,
            source_env_path=self.spec.simulation.source_env_path,
            env_paths_root=self.spec.simulation.env_paths_root,
            use_parallel_clones=self.spec.simulation.parallel_clones,
            clone_spacing=self.spec.simulation.clone_spacing,
            co_locate_clones=(self.spec.simulation.co_locate_clones if self.spec.simulation.parallel_clones else True),
            fabric_clones=(self.spec.simulation.fabric_clones if self.spec.simulation.parallel_clones else False),
            offline_stepping=self.spec.simulation.offline_stepping,
            end_effector_link_index=residual_cfg.end_effector_link_index,
            selected_dof_paths=joint_paths,
            physics_backend=compatibility.physics_backend,
            actuator_runtime=compatibility.actuator_runtime,
            explicit_actuator_policy=self.spec.simulation.explicit_actuator_policy,
        )


def _newton_dependency_versions() -> dict[str, str]:
    """Return the installed version of each Newton-related distribution, omitting those that are not installed."""
    versions: dict[str, str] = {}
    for distribution in ("newton", "newton-usd-schemas", "mujoco", "mujoco-warp", "warp-lang"):
        try:
            versions[distribution] = metadata.version(distribution)
        except metadata.PackageNotFoundError:
            continue
    return versions


def load_run_trajectory(spec: SysIdRunSpec) -> TrajectoryDataset:  # noqa: D103
    """Load the telemetry trajectory of a run spec.

    Args:
        spec: Run spec whose telemetry section names the data to load.

    Returns:
        The trajectory. When the spec names a chunk manifest, the companion training details from that manifest are
        attached.
    """
    trajectory = load_trajectory(spec.telemetry.to_load_config())
    manifest_path = spec.telemetry.chunk_manifest_path.strip()
    if manifest_path:
        trajectory = attach_companion_training_details(trajectory, manifest_path)
    return trajectory


def build_segmented_chunks(  # noqa: D103
    spec: SysIdRunSpec,
    trajectory: TrajectoryDataset,
) -> tuple[list[TrajectoryChunk], list[TrajectoryChunk]]:
    """Split a trajectory into training and validation chunks as the run spec requests.

    Chunk specs are taken from the first source that yields any, in this order: the chunks listed in the spec, an
    automatic split when enabled, phase chunks from the trajectory metadata, and finally a single training chunk
    that covers the time window or the whole trajectory.

    Args:
        spec: Run spec whose telemetry section defines chunks, the time window and the automatic split.
        trajectory: Trajectory to split.

    Returns:
        Tuple of (training chunks, validation chunks).
    """
    chunk_specs = list(spec.telemetry.chunks or [])
    window = spec.telemetry.time_window
    if not chunk_specs and spec.telemetry.auto_split:
        if window.end > window.start:
            # The split is of the window, as it is in the window's Motion Data step.
            chunk_specs = build_auto_chunks(
                trajectory.slice_time_window(float(window.start), float(window.end)),
                train_fraction=float(spec.telemetry.auto_split_train_fraction),
                min_chunk_seconds=float(spec.telemetry.auto_split_min_chunk_seconds),
            )
        else:
            chunk_specs = build_auto_chunks(
                trajectory,
                train_fraction=float(spec.telemetry.auto_split_train_fraction),
                min_chunk_seconds=float(spec.telemetry.auto_split_min_chunk_seconds),
                metadata_chunks=phase_chunks_from_metadata(trajectory) or None,
            )
    if not chunk_specs:
        chunk_specs = phase_chunks_from_metadata(trajectory)
    if not chunk_specs:
        if window.end > window.start:
            chunk_specs = [make_default_train_chunk(trajectory, start=window.start, end=window.end)]
        else:
            chunk_specs = [make_default_train_chunk(trajectory)]
    chunks = build_trajectory_chunks(trajectory, chunk_specs, require_train=True, reject_overlaps=True)
    return split_train_validation_chunks(chunks)


def _resample_chunks_for_rollout(
    train_chunks: list[TrajectoryChunk],
    validation_chunks: list[TrajectoryChunk],
    *,
    physics_dt: float,
    sampling_config,  # noqa: ANN001
    require_uniform: bool,
    max_rollout_steps: int,
) -> tuple[list[TrajectoryChunk], list[TrajectoryChunk], list[ResamplingDiagnostic]]:
    """Resample every training and validation chunk for rollout at the physics step.

    Returns:
        Tuple of (resampled training chunks, resampled validation chunks, one resampling diagnostic per chunk).
    """
    diagnostics: list[ResamplingDiagnostic] = []

    def _resample(chunk: TrajectoryChunk) -> TrajectoryChunk:
        """Resample one chunk, record its diagnostic and update its sample count and duration."""
        result = resample_trajectory_for_rollout(
            chunk.trajectory,
            physics_dt=physics_dt,
            config=sampling_config,
            require_uniform=require_uniform,
            max_rollout_steps=max_rollout_steps,
        )
        diagnostics.append(result.diagnostic)
        return replace(
            chunk,
            trajectory=result.trajectory,
            sample_count=int(result.trajectory.times.shape[0]),
            duration_seconds=float(result.trajectory.times[-1] - result.trajectory.times[0]),
        )

    return [_resample(chunk) for chunk in train_chunks], [_resample(chunk) for chunk in validation_chunks], diagnostics


def _newton_stage_physics_dt(stage: object | None) -> float | None:
    """Return the timestep a stage configures for Newton, if any.

    A scene with the Newton scene schema applied carries the rate even when it is not
    authored, through the schema's default, so the resolved value is read.

    Args:
        stage: Stage searched for a ``newton:timeStepsPerSecond`` value.

    Returns:
        Timestep in seconds, or ``None`` when no scene on the stage carries a Newton rate.
    """
    if stage is None:
        return None
    try:
        for prim in stage.Traverse():
            attr = prim.GetAttribute("newton:timeStepsPerSecond")
            value = float(attr.Get()) if attr and attr.HasValue() else 0.0
            if value > 0.0:
                return 1.0 / value
    except Exception:
        pass
    return None


def _physics_dt(stage: object | None = None, *, standalone_newton: bool = False) -> float:
    """Resolve the rollout physics timestep, warning when it has to be assumed.

    The timestep sets the actuator delay quantization, the sample rate of in-app
    rollouts, and the longest step a standalone Newton rollout takes between two
    samples, so an assumed value that disagrees with the scene skews identified
    delays and gains without any other symptom. Warn loudly rather than
    defaulting silently.

    Args:
        stage: Optional stage searched for an authored scene timestep.
        standalone_newton: Whether the rollout runs in a standalone Newton model. That model
            does not step with the application's physics scene, so the rate the stage authors
            for Newton takes precedence over the running application's timestep.

    Returns:
        The resolved timestep in seconds, or the 60 Hz assumption.
    """
    if standalone_newton:
        newton_dt = _newton_stage_physics_dt(stage)
        if newton_dt is not None:
            return newton_dt
    try:
        from ..runtimes.kit_services import get_physics_dt

        value = get_physics_dt()
        if value > 0.0:
            return value
    except Exception:
        pass
    if stage is not None:
        try:
            for prim in stage.Traverse():
                attr = prim.GetAttribute("physxScene:timeStepsPerSecond")
                value = float(attr.Get()) if attr and attr.HasAuthoredValueOpinion() else 0.0
                if value > 0.0:
                    return 1.0 / value
        except Exception:
            pass
    carb.log_warn(
        f"SysId: no physics timestep available from the runtime or the stage; assuming {_DEFAULT_PHYSICS_DT:.6g} s "
        "(60 Hz). Author physxScene:timeStepsPerSecond so resampling and actuator delay quantization match the scene."
    )
    return _DEFAULT_PHYSICS_DT


def _apply_analytical_presolve(
    stage,  # noqa: ANN001
    parameter_space: ParameterSpace,
    link_paths: list[str],
    joint_paths: list[str],
    trajectory: TrajectoryDataset,
    train_chunks: list[TrajectoryChunk],
    param_entries: list,
    theta_initial: torch.Tensor,
    theta_min: torch.Tensor,
    theta_max: torch.Tensor,
    residual_cfg,  # noqa: ANN001
    resolved_backend: OptimizerBackend,
    *,
    max_rollout_steps: int,
    check_result: AnalyticalPresolveResult | None = None,
) -> AnalyticalPresolveResult:
    """Return the presolve that seeds the solve, reusing the one the Check already ran.

    The Check stacks the same training chunks and runs the same presolve for its
    identifiability verdicts, so its result is the seed. The presolve is computed here
    only when the Check has none, because it did not run or failed.
    """
    if resolved_backend not in (
        OptimizerBackend.CMA_ES,
        OptimizerBackend.BAYESIAN,
        OptimizerBackend.GRADIENT_DESCENT,
    ):
        result = AnalyticalPresolveResult(
            theta_seed=theta_initial.detach().cpu().clone(),
            identifiable=[False for _ in param_entries],
            rank=0,
            condition=float("inf"),
            column_norms=[],
            warnings=["Analytical presolve applies only to CMA-ES, Bayesian, and gradient-descent optimizer backends."],
        )
        _log_analytical_presolve(result)
        return result

    if check_result is not None:
        _log_analytical_presolve(check_result)
        return check_result

    presolve_trajectory, presolve_accelerations, presolve_steps = stack_presolve_training_data(
        trajectory, train_chunks, max_steps_per_chunk=max_rollout_steps, sample_weights=residual_cfg.sample_weights
    )
    if train_chunks:
        # The stacked trajectory carries the weights now.
        residual_cfg = replace(residual_cfg, sample_weights=None)

    dynamics_context = build_fixed_base_context_from_usd(
        stage,
        link_paths,
        joint_paths[: trajectory.num_joints],
        parameter_space.baseline,
    )
    if dynamics_context is None:
        carb.log_info("SysId analytical presolve: no fixed-base dynamics context; torque telemetry may still be used.")

    result = run_analytical_presolve(
        presolve_trajectory,
        param_entries,
        theta_initial,
        theta_min,
        theta_max,
        parameter_space.baseline,
        residual_config=residual_cfg,
        dynamics_context=dynamics_context,
        max_steps=presolve_steps,
        accelerations=presolve_accelerations,
    )
    _log_analytical_presolve(result)
    return result


def _log_analytical_presolve(result: AnalyticalPresolveResult) -> None:
    """Log the presolve seed count, rank and condition number, and each presolve warning."""
    carb.log_info(
        "SysId analytical presolve: "
        f"seeded={result.seeded_count}, rank={result.rank}, condition={result.condition:.6g}"
    )
    for warning in result.warnings:
        carb.log_warn(f"SysId analytical presolve: {warning}")


def _apply_multichunk_jacobian_policy(backend_cfg: OptimizerBackendConfig, *, chunk_count: int) -> None:
    """Disable the single-trajectory analytical Jacobian explicitly for multi-chunk training.

    Args:
        backend_cfg: Optimizer backend settings to update.
        chunk_count: Number of training chunks in the prepared run.
    """
    if chunk_count > 1 and backend_cfg.use_analytical_jacobian:
        carb.log_warn("SysId: analytical_jacobian disabled for multi-chunk training; falling back to numerical LM.")
        backend_cfg.use_analytical_jacobian = False


def write_optimized_parameters_to_usd(  # noqa: D103
    stage,  # noqa: ANN001
    space: ParameterSpace,
    config: OptimizerConfig,
    theta: list[float],
    num_links: int,
    bridge=None,  # noqa: ANN001
    *,
    physics_backend: str = "",
    neutral_write_layer=None,  # noqa: ANN001
    solver_write_layer=None,  # noqa: ANN001
) -> bool:
    """Write an optimized parameter vector to the USD stage.

    Parameters handled by the parameter space are written from its captured baselines. Parameter types that the
    bridge claims are written through the bridge's ``write_parameters_to_usd`` instead. When a write layer is given,
    solver-specific parameters are authored on the solver layer and all others on the neutral layer; if only one
    layer is given it receives both groups.

    Args:
        stage: USD stage to author on.
        space: Parameter space that holds the captured baselines.
        config: Optimizer configuration that provides the parameter entries and trajectory.
        theta: Optimized parameter values, in the order of the config's parameter entries.
        num_links: Number of articulation links.
        bridge: Optional environment bridge. It can refresh the baselines, claim parameter types and write them.
        physics_backend: Physics backend name passed to the baseline writer.
        neutral_write_layer: Layer that receives solver-independent parameters. Pass None to use the stage's
            current edit target.
        solver_write_layer: Layer that receives solver-specific parameters. Pass None to use the stage's current
            edit target.

    Returns:
        True if every required write succeeded. With a bridge that can write, this requires both the bridge write
        and any required parameter-space write. Otherwise it is whether the parameter space wrote anything.
    """
    refresh = getattr(bridge, "refresh_parameter_space_baselines", None)
    if callable(refresh):
        link_paths, _dof_paths = refresh(space, stage)
        num_links = max(num_links, len(link_paths))
    theta_row = torch.tensor(theta, dtype=torch.float32)
    usd_written = False
    apply_state = None
    claimed_types = set(getattr(bridge, "usd_parameter_types", set()) or set())
    claimed_dofs = dict(getattr(bridge, "usd_parameter_dof_claims", {}) or {})
    parameter_space_write_needed = _has_parameter_space_usd_writeback(
        config.param_entries,
        excluded_types=claimed_types,
    )
    have_snapshots = bool(space.baseline.usd_link_snapshots or space.baseline.usd_joint_snapshots)
    if parameter_space_write_needed and have_snapshots:
        apply_state = space.decode_theta_to_apply_state(
            theta_row,
            config.param_entries,
            config.trajectory.num_joints,
            num_links=max(1, num_links),
        )
        write_groups = [(config.param_entries, None)]
        if neutral_write_layer is not None or solver_write_layer is not None:
            neutral_entries = [
                entry
                for entry in config.param_entries
                if getattr(entry, "param_type", None) not in _SOLVER_SPECIFIC_USD_PARAMETER_TYPES
            ]
            solver_entries = [
                entry
                for entry in config.param_entries
                if getattr(entry, "param_type", None) in _SOLVER_SPECIFIC_USD_PARAMETER_TYPES
            ]
            neutral_target = neutral_write_layer if neutral_write_layer is not None else solver_write_layer
            solver_target = solver_write_layer if solver_write_layer is not None else neutral_write_layer
            write_groups = [
                (neutral_entries, neutral_target),
                (solver_entries, solver_target),
            ]
        for entries, target_layer in write_groups:
            if not _has_parameter_space_usd_writeback(entries, excluded_types=claimed_types):
                continue
            edit_context = nullcontext()
            if target_layer is not None:
                from pxr import Usd

                edit_context = Usd.EditContext(stage, target_layer)
            with edit_context:
                write_parameter_baselines(
                    space,
                    stage,
                    apply_state,
                    physics_backend=physics_backend,
                    skip_parameter_types=claimed_types,
                    skip_joint_parameter_dofs=claimed_dofs,
                    param_entries=entries,
                )
            usd_written = True
    bridge_write = getattr(bridge, "write_parameters_to_usd", None)
    if callable(bridge_write):
        bridge_groups = [(config.param_entries, theta_row, None)]
        bridge_claimed_types = claimed_types | set(claimed_dofs)
        if (neutral_write_layer is not None or solver_write_layer is not None) and bridge_claimed_types:
            neutral_indices = [
                index
                for index, entry in enumerate(config.param_entries)
                if getattr(entry, "param_type", None) in bridge_claimed_types
                and getattr(entry, "param_type", None) not in _SOLVER_SPECIFIC_USD_PARAMETER_TYPES
            ]
            solver_indices = [
                index
                for index, entry in enumerate(config.param_entries)
                if getattr(entry, "param_type", None) in bridge_claimed_types
                and getattr(entry, "param_type", None) in _SOLVER_SPECIFIC_USD_PARAMETER_TYPES
            ]
            neutral_target = neutral_write_layer if neutral_write_layer is not None else solver_write_layer
            solver_target = solver_write_layer if solver_write_layer is not None else neutral_write_layer
            bridge_groups = [
                (
                    [config.param_entries[index] for index in neutral_indices],
                    theta_row[neutral_indices],
                    neutral_target,
                ),
                ([config.param_entries[index] for index in solver_indices], theta_row[solver_indices], solver_target),
            ]
        bridge_written = True
        for entries, values, target_layer in bridge_groups:
            if not entries:
                continue
            edit_context = nullcontext()
            if target_layer is not None:
                from pxr import Usd

                edit_context = Usd.EditContext(stage, target_layer)
            with edit_context:
                bridge_written = bool(bridge_write(stage, entries, values)) and bridge_written
        if apply_state is not None:
            _verify_effective_joint_gain_writeback(
                stage,
                space,
                apply_state,
                config.param_entries,
                skipped_types=claimed_types,
                skipped_joint_dofs=claimed_dofs,
            )
        # A callable bridge can legitimately have nothing to persist for these
        # entries. Do not let that turn a missing parameter-space baseline into
        # a false successful write.
        parameter_space_satisfied = usd_written or not parameter_space_write_needed
        return parameter_space_satisfied and bridge_written
    if apply_state is not None:
        _verify_effective_joint_gain_writeback(
            stage,
            space,
            apply_state,
            config.param_entries,
            skipped_types=claimed_types,
            skipped_joint_dofs=claimed_dofs,
        )
    return usd_written


def _verify_effective_joint_gain_writeback(
    stage: object,
    space: ParameterSpace,
    apply_state: ParameterApplyState,
    param_entries: list,
    *,
    skipped_types: set[SysIdParameterType],
    skipped_joint_dofs: dict[SysIdParameterType, set[int]],
) -> None:
    """Verify that authored joint gains win USD composition.

    Args:
        stage: Composed stage containing the selected robot.
        space: Parameter space containing the writeback baselines.
        apply_state: Decoded accepted parameter values.
        param_entries: Selected parameter definitions.
        skipped_types: Gain types owned by a runtime-specific writer.
        skipped_joint_dofs: Gain DOFs owned by a runtime-specific writer.

    Raises:
        RuntimeError: If an authored gain is masked or cannot be composed.
    """
    from ..usd.parameter_io import _drive_attr_to_effective

    gain_types = (SysIdParameterType.JOINT_STIFFNESS, SysIdParameterType.JOINT_DAMPING)
    selected_entries = {
        param_type: [entry for entry in param_entries if entry.param_type == param_type]
        for param_type in gain_types
        if param_type not in skipped_types
    }
    mismatches: list[str] = []
    for snapshot_index, baseline in enumerate(space.baseline.usd_joint_snapshots):
        if baseline is None:
            continue
        dof_index = baseline.dof_index if baseline.dof_index >= 0 else snapshot_index
        prim = stage.GetPrimAtPath(baseline.path)
        if prim is None or not prim.IsValid():
            mismatches.append(f"{baseline.path} is no longer present in the composed stage")
            continue
        drive_type = "angular" if baseline.is_angular else "linear"
        for param_type, entries in selected_entries.items():
            if dof_index in skipped_joint_dofs.get(param_type, set()):
                continue
            if not any(int(entry.dof_index) < 0 or int(entry.dof_index) == dof_index for entry in entries):
                continue
            if param_type == SysIdParameterType.JOINT_STIFFNESS:
                expected = float(baseline.stiffness) * float(apply_state.stiffness_scale[dof_index])
                attr = prim.GetAttribute(f"drive:{drive_type}:physics:stiffness")
                label = "stiffness"
            else:
                expected = float(baseline.damping) * float(apply_state.damping_scale[dof_index])
                attr = prim.GetAttribute(f"drive:{drive_type}:physics:damping")
                label = "damping"
            value = attr.Get() if attr is not None and attr.IsValid() else None
            actual = float("nan") if value is None else _drive_attr_to_effective(float(value), drive_type)
            tolerance = max(1e-6, abs(expected) * 1e-5)
            if np.isfinite(actual) and abs(actual - expected) <= tolerance:
                continue
            instance_note = " The joint is an instance proxy and requires a derived asset or de-instancing."
            is_instance_proxy = callable(getattr(prim, "IsInstanceProxy", None)) and prim.IsInstanceProxy()
            mismatches.append(
                f"{baseline.path} {label} expected {expected:.9g}, composed {actual:.9g}."
                + (instance_note if is_instance_proxy else " A stronger USD opinion may be masking the write.")
            )
    if mismatches:
        raise RuntimeError("USD joint-gain writeback was authored but is not effective: " + "; ".join(mismatches))


def _has_parameter_space_usd_writeback(
    param_entries: list,
    *,
    excluded_types: set[SysIdParameterType] | None = None,
) -> bool:
    """Check whether any entry has a type the parameter space writes to USD and that is not in ``excluded_types``."""
    writable = {
        SysIdParameterType.JOINT_FRICTION,
        SysIdParameterType.JOINT_STIFFNESS,
        SysIdParameterType.JOINT_DAMPING,
        SysIdParameterType.JOINT_ARMATURE,
        SysIdParameterType.LINK_MASS,
        SysIdParameterType.LINK_COM_OFFSET_X,
        SysIdParameterType.LINK_COM_OFFSET_Y,
        SysIdParameterType.LINK_COM_OFFSET_Z,
        SysIdParameterType.LINK_INERTIA_LOG_CHOLESKY,
        SysIdParameterType.JOINT_LIMIT_LOWER_SCALE,
        SysIdParameterType.JOINT_LIMIT_UPPER_SCALE,
    }
    excluded = excluded_types or set()
    return any(
        getattr(entry, "param_type", None) in writable and getattr(entry, "param_type", None) not in excluded
        for entry in param_entries
    )
