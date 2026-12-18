# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Narrow UI-facing adapter over the headless SysID backend.

The views edit the backend's public ``SysIdRunSpec`` contract through this adapter.
``on_changed`` fires for every edit that changes a value the readiness findings depend on;
writing a value that is already set reports nothing. Optimizer choice, iteration count and
output switches do not affect the findings, so they leave the last check valid.
"""

from __future__ import annotations

import math
from collections.abc import Callable, Sequence
from dataclasses import astuple, replace

from isaacsim.robot_setup.sysid.calibration.optimizers.optimizer_config import (
    OPTIMIZER_BACKEND_LABELS,
    OptimizerBackend,
    OptimizerBackendConfig,
)
from isaacsim.robot_setup.sysid.contracts.actuator_compatibility import (
    ACTUATOR_RUNTIME_EXPLICIT,
    ACTUATOR_RUNTIME_IMPLICIT,
    NEWTON_SOLVER_FEATHERSTONE_DIFF,
    NEWTON_SOLVER_MUJOCO,
    SIMULATION_ENGINE_ISAAC_SIM,
    SIMULATION_ENGINE_NEWTON,
)
from isaacsim.robot_setup.sysid.host.preset_loader import ParameterPreset
from isaacsim.robot_setup.sysid.host.recipes import apply_recipe_to_run_spec
from isaacsim.robot_setup.sysid.ingest.trajectory_segments import TelemetryChunkRunSpec
from isaacsim.robot_setup.sysid.run_spec import (
    ParametersRunSpec,
    SysIdRunSpec,
)

ENGINE_OPTIONS = (
    "Isaac Sim - PhysX",
    "Newton - MuJoCo",
    "Newton - Featherstone (Differentiable)",
)
FEEDFORWARD_OPTIONS = ("None", "Gravity", "Inverse Dynamics")
EFFORT_CLAMP_OPTIONS = ("Max Effort", "DC Motor", "None")

OPTIMIZER_OPTIONS = OPTIMIZER_BACKEND_LABELS

MAX_ITERATIONS_MINIMUM = 1
MAX_ITERATIONS_MAXIMUM = 100_000
MAX_ROLLOUT_STEPS_MINIMUM = 2
MAX_ROLLOUT_STEPS_MAXIMUM = 10_000_000
FEATHERSTONE_SUBSTEPS_MINIMUM = 1
FEATHERSTONE_SUBSTEPS_MAXIMUM = 64
CLONE_SPACING_MINIMUM = 0.01
CLONE_SPACING_MAXIMUM = 1000.0
SAMPLING_MODE_OPTIONS = ("Auto", "Off", "Always")
# Optimizer hyperparameters the Solve step edits: value type, minimum, and maximum.
SOLVER_SETTING_LIMITS: dict[str, tuple[type, float, float]] = {
    "damping_initial": (float, 0.0, 1.0e6),
    "epsilon": (float, 1.0e-12, 1.0),
    "cma_sigma": (float, 1.0e-12, 10.0),
    # Zero evaluates the whole population together.
    "cma_batch_size": (int, 0, 1_000_000),
    "cma_seed": (int, 0, 2**31 - 1),
    "bo_initial_samples": (int, 1, 100_000),
    "bo_candidate_count": (int, 1, 1_000_000),
    "bo_batch_size": (int, 1, 100_000),
    "bo_seed": (int, 0, 2**31 - 1),
    "gd_learning_rate": (float, 1.0e-12, 10.0),
    "gd_num_restarts": (int, 1, 100_000),
    "gd_seed": (int, 0, 2**31 - 1),
}
# Residual channels a joint recording can carry, by their ``ResidualsRunSpec`` field.
RESIDUAL_WEIGHT_FIELDS = ("position_weight", "velocity_weight", "torque_weight")
RESIDUAL_WEIGHT_MAXIMUM = 1.0e6
COMMAND_ALIGNMENT_MINIMUM = 0.0
COMMAND_ALIGNMENT_MAXIMUM = 60.0

_FEEDFORWARD_VALUES = {
    "None": "none",
    "Gravity": "gravity",
    "Inverse Dynamics": "inverse_dynamics",
}
_EFFORT_CLAMP_VALUES = {
    "Max Effort": "max_effort",
    "DC Motor": "dc_motor",
    "None": "none",
}

# The labels are declared in the same order as the backends.
_OPTIMIZER_VALUES = dict(zip(OPTIMIZER_BACKEND_LABELS, (backend.value for backend in OptimizerBackend), strict=True))
# Optimizer settings that are not part of the solver run contract.
_OPTIMIZER_CONFIG_ONLY_FIELDS = frozenset({"backend", "differentiable_bridge"})

_ENGINE_VALUES = {
    ENGINE_OPTIONS[0]: (SIMULATION_ENGINE_ISAAC_SIM, NEWTON_SOLVER_MUJOCO),
    ENGINE_OPTIONS[1]: (SIMULATION_ENGINE_NEWTON, NEWTON_SOLVER_MUJOCO),
    ENGINE_OPTIONS[2]: (SIMULATION_ENGINE_NEWTON, NEWTON_SOLVER_FEATHERSTONE_DIFF),
}


def _bounded_float(
    value: float,
    minimum: float,
    maximum: float,
    fallback: float,
) -> float:
    """Clamp a value to a range, or return the fallback when the value is not finite."""
    numeric_value = float(value)
    if not math.isfinite(numeric_value):
        return float(fallback)
    return min(max(numeric_value, minimum), maximum)


def feedforward_label_for_value(value: str) -> str:
    """Return the display label of a run-spec feedforward mode.

    Args:
        value: Feedforward mode stored in the run spec.

    Returns:
        Matching option label, or the first option for an unknown mode.
    """
    return next(
        (label for label, candidate in _FEEDFORWARD_VALUES.items() if candidate == value),
        FEEDFORWARD_OPTIONS[0],
    )


class SysIdBackendAdapter:
    """Own a run specification and expose stable, presentation-oriented edits."""

    def __init__(
        self,
        spec: SysIdRunSpec | None = None,
        *,
        defaults: SysIdRunSpec | None = None,
        on_changed: Callable[[SysIdRunSpec], None] | None = None,
    ) -> None:
        """Wrap a run specification.

        Args:
            spec: Run specification to edit; a new one when omitted.
            defaults: Values the controls reset to; the initial values of ``spec`` when omitted.
            on_changed: Called with the run specification after an edit that changed it.
        """
        self._spec = spec or SysIdRunSpec()
        self._defaults = SysIdRunSpec.from_dict((defaults or self._spec).to_dict())
        for candidate in (self._spec, self._defaults):
            if candidate.simulation.newton.device.lower() != "cuda":
                candidate.simulation.newton.cuda_graph_capture = False
        self._chunks_signature = self._signature_of(self._spec.telemetry.chunks)
        self._on_changed = on_changed

    @property
    def spec(self) -> SysIdRunSpec:
        """Return the live backend run contract."""
        return self._spec

    @property
    def defaults(self) -> SysIdRunSpec:
        """Return a copy of the values the controls reset to."""
        return SysIdRunSpec.from_dict(self._defaults.to_dict())

    def set_robot_prim_path(self, path: str) -> None:
        """Set the robot prim path and use the same path as the source environment.

        Args:
            path: USD path of the robot prim; surrounding whitespace is removed.
        """
        value = str(path).strip()
        simulation = self._spec.simulation
        self._report(
            self._assign(simulation, "robot_prim_path", value),
            self._assign(simulation, "source_env_path", value),
        )

    def set_source_env_path(self, path: str) -> None:
        """Set the environment prim that parallel rollouts are cloned from.

        Args:
            path: USD path of the source environment; surrounding whitespace is removed.
        """
        self._report(self._assign(self._spec.simulation, "source_env_path", str(path).strip()))

    def set_env_paths_root(self, path: str) -> None:
        """Set the prim under which cloned environments are created.

        Args:
            path: USD path of the clone root; surrounding whitespace is removed.
        """
        self._report(self._assign(self._spec.simulation, "env_paths_root", str(path).strip()))

    def set_engine_label(self, label: str) -> None:
        """Select the simulation engine and Newton solver from an engine option label.

        Selecting Newton - Featherstone (Differentiable) also switches the controller to PD and replaces a
        DC motor effort clamp with the maximum effort clamp.

        Args:
            label: One of ``ENGINE_OPTIONS``; an unknown label selects the first option.
        """
        engine, newton_solver = _ENGINE_VALUES.get(str(label), _ENGINE_VALUES[ENGINE_OPTIONS[0]])
        simulation = self._spec.simulation
        changes = [
            self._assign(simulation, "engine", engine),
            self._assign(simulation.newton, "solver", newton_solver),
        ]
        if newton_solver == NEWTON_SOLVER_FEATHERSTONE_DIFF:
            changes.append(self._assign(simulation.newton, "controller", "pd"))
            if simulation.newton.effort_clamp == "dc_motor":
                changes.append(self._assign(simulation.newton, "effort_clamp", "max_effort"))
        self._report(*changes)

    def engine_label(self) -> str:
        """Return the engine option label of the configured engine and Newton solver.

        Returns:
            Matching option label, or the first option for an unknown combination.
        """
        current = (self._spec.simulation.engine, self._spec.simulation.newton.solver)
        for label, values in _ENGINE_VALUES.items():
            if values == current:
                return label
        return ENGINE_OPTIONS[0]

    def solve_is_headless_only(self) -> bool:
        """Return whether the configured engine can only be solved outside the window.

        Returns:
            True for Newton - Featherstone (Differentiable).
        """
        return self.engine_label() == ENGINE_OPTIONS[2]

    def set_device(self, *, use_gpu: bool) -> None:
        """Select the Newton compute device.

        Selecting the CPU also turns CUDA graph capture off.

        Args:
            use_gpu: True for CUDA, False for the CPU.
        """
        newton = self._spec.simulation.newton
        changes = [self._assign(newton, "device", "cuda" if use_gpu else "cpu")]
        if not use_gpu:
            changes.append(self._assign(newton, "cuda_graph_capture", False))
        self._report(*changes)

    def set_cuda_graph_capture(self, enabled: bool) -> None:
        """Turn Newton CUDA graph capture on or off.

        Args:
            enabled: Whether rollouts capture a CUDA graph.
        """
        self._report(self._assign(self._spec.simulation.newton, "cuda_graph_capture", bool(enabled)))

    def set_feedforward_label(self, label: str) -> None:
        """Select the Newton feedforward mode from an option label.

        Args:
            label: One of ``FEEDFORWARD_OPTIONS``; an unknown label disables feedforward.
        """
        value = _FEEDFORWARD_VALUES.get(str(label), "none")
        self._report(self._assign(self._spec.simulation.newton, "feedforward", value))

    def feedforward_label(self) -> str:
        """Return the option label of the configured Newton feedforward mode.

        Returns:
            Matching option label, or the first option for an unknown mode.
        """
        return feedforward_label_for_value(self._spec.simulation.newton.feedforward)

    def set_effort_clamp_label(self, label: str) -> None:
        """Select the Newton effort clamp from an option label.

        Args:
            label: One of ``EFFORT_CLAMP_OPTIONS``; an unknown label selects the maximum effort clamp.
        """
        value = _EFFORT_CLAMP_VALUES.get(str(label), "max_effort")
        self._report(self._assign(self._spec.simulation.newton, "effort_clamp", value))

    def effort_clamp_label(self) -> str:
        """Return the option label of the configured Newton effort clamp.

        Returns:
            Matching option label, or the first option for an unknown clamp.
        """
        value = self._spec.simulation.newton.effort_clamp
        return next(
            (label for label, candidate in _EFFORT_CLAMP_VALUES.items() if candidate == value),
            EFFORT_CLAMP_OPTIONS[0],
        )

    def set_featherstone_substeps(self, value: int) -> None:
        """Set the Featherstone solver substep count within its limits.

        Args:
            value: Requested substeps, clamped to the supported range.
        """
        bounded = min(max(int(value), FEATHERSTONE_SUBSTEPS_MINIMUM), FEATHERSTONE_SUBSTEPS_MAXIMUM)
        self._report(self._assign(self._spec.simulation.newton, "featherstone_substeps", bounded))

    def set_controller(self, controller: str) -> None:
        """Set the Newton joint controller.

        Args:
            controller: Controller name such as "pd" or "pid"; stored trimmed and in lower case.
        """
        self._report(self._assign(self._spec.simulation.newton, "controller", str(controller).strip().lower()))

    def integral_gain_is_available(self) -> bool:
        """Return whether the configured controller has an integral term to identify.

        Returns:
            True for Newton - MuJoCo with the PID controller.
        """
        return self.engine_label() == ENGINE_OPTIONS[1] and self._spec.simulation.newton.controller.lower() == "pid"

    def set_parallel_rollouts(self, enabled: bool) -> None:
        """Turn rollouts on cloned environments on or off.

        Args:
            enabled: Whether candidate parameters are evaluated on parallel clones.
        """
        self._report(self._assign(self._spec.simulation, "parallel_clones", bool(enabled)))

    def set_clone_layout(self, *, co_located: bool, spacing: float | None = None) -> None:
        """Set how cloned environments are placed.

        Args:
            co_located: Whether all clones share the source environment's position.
            spacing: Distance between clones, clamped to the supported range; a value that is not finite keeps the
                current spacing. Pass None to leave the spacing unchanged.
        """
        simulation = self._spec.simulation
        changes = [self._assign(simulation, "co_locate_clones", bool(co_located))]
        if spacing is not None:
            bounded = _bounded_float(
                spacing,
                CLONE_SPACING_MINIMUM,
                CLONE_SPACING_MAXIMUM,
                simulation.clone_spacing,
            )
            changes.append(self._assign(simulation, "clone_spacing", bounded))
        self._report(*changes)

    def set_fabric_clones(self, enabled: bool) -> None:
        """Turn Fabric cloning of the environments on or off.

        Args:
            enabled: Whether clones are created in Fabric.
        """
        self._report(self._assign(self._spec.simulation, "fabric_clones", bool(enabled)))

    def set_explicit_joint_control(self, enabled: bool) -> None:
        """Choose between the explicit and implicit actuator runtime.

        Args:
            enabled: True for the explicit actuator runtime, False for the implicit one.
        """
        runtime = ACTUATOR_RUNTIME_EXPLICIT if enabled else ACTUATOR_RUNTIME_IMPLICIT
        self._report(self._assign(self._spec.simulation, "actuator_runtime", runtime))

    def set_offline_stepping(self, enabled: bool) -> None:
        """Turn offline stepping of the simulation on or off.

        Args:
            enabled: Whether rollouts step the simulation offline.
        """
        self._report(self._assign(self._spec.simulation, "offline_stepping", bool(enabled)))

    def set_parameters(self, parameters: ParametersRunSpec) -> None:
        """Replace the public parameter contract with materialized UI state.

        The caller passes a new contract only when it differs, so this always reports a change.
        """
        self._spec.parameters = parameters
        self._changed()

    def set_telemetry_config(
        self,
        *,
        source_type: str,
        source_path: str,
        mapping_path: str,
        chunk_manifest_path: str,
        command_alignment_seconds: float,
        start_time: float,
        end_time: float,
        auto_split: bool,
        train_fraction: float,
        minimum_chunk_seconds: float,
    ) -> None:
        """Update the public telemetry contract from the Motion Data page."""
        telemetry = self._spec.telemetry
        self._report(
            self._assign(telemetry, "source_type", str(source_type)),
            self._assign(telemetry, "source_path", str(source_path).strip()),
            self._assign(telemetry, "mapping_path", str(mapping_path).strip()),
            self._assign(telemetry, "chunk_manifest_path", str(chunk_manifest_path).strip()),
            self._assign(
                telemetry,
                "command_alignment_seconds",
                _bounded_float(
                    command_alignment_seconds,
                    COMMAND_ALIGNMENT_MINIMUM,
                    COMMAND_ALIGNMENT_MAXIMUM,
                    telemetry.command_alignment_seconds,
                ),
            ),
            self._assign(telemetry.time_window, "start", float(start_time)),
            self._assign(telemetry.time_window, "end", float(end_time)),
            self._assign(telemetry, "auto_split", bool(auto_split)),
            self._assign(
                telemetry,
                "auto_split_train_fraction",
                _bounded_float(train_fraction, 0.0, 1.0, telemetry.auto_split_train_fraction),
            ),
            self._assign(
                telemetry,
                "auto_split_min_chunk_seconds",
                _bounded_float(minimum_chunk_seconds, 0.0, float("inf"), telemetry.auto_split_min_chunk_seconds),
            ),
        )

    def set_telemetry_chunks(self, chunks: Sequence[TelemetryChunkRunSpec]) -> None:
        """Replace the train and validation segments of the telemetry contract.

        Args:
            chunks: Segments in timeline order.
        """
        signature = self._signature_of(chunks)
        self._spec.telemetry.chunks = list(chunks)
        # A segment edited in place equals itself, so compare with the values last written.
        changed = signature != self._chunks_signature
        self._chunks_signature = signature
        self._report(changed)

    def set_optimizer_label(self, label: str) -> None:
        """Select the optimizer backend from an option label without notifying the change listener.

        Args:
            label: One of ``OPTIMIZER_OPTIONS``; an unknown label selects automatic choice.
        """
        self._spec.solver.optimizer = _OPTIMIZER_VALUES.get(str(label), OptimizerBackend.AUTO.value)

    def optimizer_label(self) -> str:
        """Return the option label of the configured optimizer backend.

        Returns:
            Matching option label, or the first option for an unknown backend.
        """
        value = self._spec.solver.optimizer
        return next(
            (label for label, candidate in _OPTIMIZER_VALUES.items() if candidate == value),
            OPTIMIZER_OPTIONS[0],
        )

    def optimizer_config(self) -> OptimizerBackendConfig:
        """Return the optimizer choice and hyperparameters held by the run spec."""
        solver = self._spec.solver
        payload = {
            name: getattr(solver, name)
            for name in OptimizerBackendConfig().to_dict()
            if name not in _OPTIMIZER_CONFIG_ONLY_FIELDS
        }
        payload["backend"] = solver.optimizer
        return OptimizerBackendConfig.from_dict(payload)

    def set_optimizer_config(self, config: OptimizerBackendConfig) -> None:
        """Copy an optimizer choice and its hyperparameters into the run spec."""
        self._spec.solver.optimizer = config.backend.value
        for name, value in config.to_dict().items():
            if name not in _OPTIMIZER_CONFIG_ONLY_FIELDS:
                setattr(self._spec.solver, name, value)

    def solver_setting(self, name: str) -> float | int:
        """Return an optimizer hyperparameter; an unset batch size reads as zero."""
        value_type, _minimum, _maximum = SOLVER_SETTING_LIMITS[name]
        return value_type(getattr(self._spec.solver, name) or 0)

    def set_solver_setting(self, name: str, value: float) -> None:
        """Set an optimizer hyperparameter within its limits.

        These tune how the optimizer searches. They do not change what the readiness check
        looks at, so the last check stays valid.

        Args:
            name: ``SolverRunSpec`` field listed in ``SOLVER_SETTING_LIMITS``.
            value: New value; a value that is not finite is ignored.
        """
        value_type, minimum, maximum = SOLVER_SETTING_LIMITS[name]
        if not math.isfinite(float(value)):
            return
        bounded = value_type(min(max(float(value), minimum), maximum))
        if name == "cma_batch_size" and bounded == 0:
            bounded = None
        setattr(self._spec.solver, name, bounded)

    def sampling_mode_label(self) -> str:
        """Return the option label of the configured telemetry sampling mode.

        Returns:
            Matching option label, or the first option for an unknown mode.
        """
        mode = str(self._spec.sampling.mode).lower()
        return next((label for label in SAMPLING_MODE_OPTIONS if label.lower() == mode), SAMPLING_MODE_OPTIONS[0])

    def set_sampling_mode_label(self, label: str) -> None:
        """Choose when telemetry is resampled before rollout; the solve can fail on it, so readiness is checked again."""
        if label not in SAMPLING_MODE_OPTIONS:
            return
        self._report(self._assign(self._spec.sampling, "mode", label.lower()))

    def residual_weight(self, name: str) -> float:
        """Return the weight of one residual channel in the cost.

        Args:
            name: ``ResidualsRunSpec`` field listed in ``RESIDUAL_WEIGHT_FIELDS``.

        Returns:
            The channel's weight; zero leaves the channel out of the cost.
        """
        if name not in RESIDUAL_WEIGHT_FIELDS:
            raise KeyError(name)
        return float(getattr(self._spec.residuals, name))

    def set_residual_weight(self, name: str, value: float) -> None:
        """Set the weight of one residual channel; it changes the cost, so readiness is checked again.

        Args:
            name: ``ResidualsRunSpec`` field listed in ``RESIDUAL_WEIGHT_FIELDS``.
            value: New weight, kept at or above zero; a value that is not finite is ignored.
        """
        if name not in RESIDUAL_WEIGHT_FIELDS:
            raise KeyError(name)
        if not math.isfinite(float(value)):
            return
        bounded = min(max(float(value), 0.0), RESIDUAL_WEIGHT_MAXIMUM)
        self._report(self._assign(self._spec.residuals, name, bounded))

    def set_max_iterations(self, value: int) -> None:
        """Set the optimizer iteration limit without notifying the change listener.

        Args:
            value: Requested limit, clamped to the supported range.
        """
        self._spec.solver.max_iterations = min(max(int(value), MAX_ITERATIONS_MINIMUM), MAX_ITERATIONS_MAXIMUM)

    def set_max_rollout_steps(self, value: int) -> None:
        """Cap the physics steps per rollout; the Check depends on it, so readiness is checked again."""
        bounded = min(max(int(value), MAX_ROLLOUT_STEPS_MINIMUM), MAX_ROLLOUT_STEPS_MAXIMUM)
        self._report(self._assign(self._spec.solver, "max_rollout_steps", bounded))

    def set_apply_parameters_to_usd(self, enabled: bool) -> None:
        """Choose whether identified parameters are applied to the USD stage; the change listener is not notified.

        Args:
            enabled: Whether the solve applies its result to the stage.
        """
        self._spec.outputs.apply_parameters_to_usd = bool(enabled)

    def set_write_usd_provenance(self, enabled: bool) -> None:
        """Choose whether provenance is written to the USD stage; the change listener is not notified.

        Args:
            enabled: Whether the solve records provenance on the stage.
        """
        self._spec.outputs.write_usd_provenance = bool(enabled)

    def set_export_provenance_sidecar(self, enabled: bool) -> None:
        """Choose whether a provenance sidecar file is exported; the change listener is not notified.

        Args:
            enabled: Whether the solve exports the sidecar file.
        """
        self._spec.outputs.export_provenance_sidecar = bool(enabled)

    def set_compute_parameter_confidence(self, enabled: bool) -> None:
        """Choose whether parameter confidence is computed; the change listener is not notified.

        Args:
            enabled: Whether the solve computes a confidence for each parameter.
        """
        self._spec.outputs.compute_parameter_confidence = bool(enabled)

    def apply_preset(self, preset: ParameterPreset) -> list[str]:
        """Apply a parameter preset to the run specification and notify the change listener.

        Args:
            preset: Preset recipe to apply.

        Returns:
            Notes produced while applying the preset.
        """
        notes = apply_recipe_to_run_spec(self._spec, preset)
        self._chunks_signature = self._signature_of(self._spec.telemetry.chunks)
        self._changed()
        return notes

    def reset_simulation(self) -> None:
        """Reset the simulation settings to the defaults and notify the change listener."""
        self._spec.simulation = replace(
            self._defaults.simulation,
            newton=replace(self._defaults.simulation.newton),
        )
        self._changed()

    @staticmethod
    def _assign(target: object, name: str, value: object) -> bool:
        """Set ``target.name`` and return whether that changed it."""
        if getattr(target, name) == value:
            return False
        setattr(target, name, value)
        return True

    @staticmethod
    def _signature_of(chunks: Sequence[TelemetryChunkRunSpec]) -> tuple:
        """Return the segments by value, so an edit made in place still compares as a change."""
        return tuple(astuple(chunk) for chunk in chunks)

    def _report(self, *changes: bool) -> None:
        """Notify the listener when any of the assignments changed the run specification."""
        if any(changes):
            self._changed()

    def _changed(self) -> None:
        """Call the change listener, when one is set, with the run specification."""
        if self._on_changed is not None:
            self._on_changed(self._spec)
