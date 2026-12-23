# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Prepare device-resident observation constants and sparse Isaac Lab action layouts."""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from math import prod
from numbers import Real

import numpy as np
import warp as wp

from . import kernels


def _numbers(value: object, count: int) -> tuple[float, ...] | None:
    """Return a sequence of exactly ``count`` real numbers as floats.

    Args:
        value: Candidate sequence.
        count: Required length.

    Returns:
        The numbers, or None when the value is not such a sequence. Strings,
        booleans, and mappings never qualify.
    """
    if isinstance(value, (str, bytes, Mapping)) or not isinstance(value, Sequence) or len(value) != count:
        return None
    if not all(isinstance(item, Real) and not isinstance(item, bool) for item in value):
        return None
    return tuple(float(item) for item in value)


def _pairs(value: object, count: int) -> tuple[tuple[float, ...], ...] | None:
    """Return exactly ``count`` two-number pairs as floats.

    Args:
        value: Candidate sequence of pairs.
        count: Required number of pairs.

    Returns:
        The pairs, or None when the value is not such a sequence.
    """
    if isinstance(value, (str, bytes, Mapping)) or not isinstance(value, Sequence) or len(value) != count:
        return None
    pairs = tuple(_numbers(pair, 2) for pair in value)
    return None if None in pairs else pairs


@dataclass(frozen=True)
class Term:
    """One ordered observation or action term.

    Nonempty per-feature sequences are normalized to tuples of floats. Joint-pattern mappings,
    non-numeric values, and per-feature values of the wrong width are rejected
    here, so every way of building a term obeys the same contract.

    Args:
        semantic: Supported Isaac Lab observation/action operation.
        width: Current-frame feature count.
        joint_names: Literal names in exported order.
        offsets: Empty, or one relative-observation default or action offset per feature.
        scale: A number, or one number per feature.
        clip: A ``(low, high)`` pair, one pair per feature, or empty/None for no
            bounds. Applied before observation scaling or after action scaling.
        history_length: Number of observation frames, oldest first. Action terms require one.
    """

    semantic: str
    width: int
    joint_names: tuple[str, ...] = ()
    offsets: tuple[float, ...] = ()
    scale: float | Sequence[float] | None = None
    clip: Sequence | None = None
    history_length: int = 1

    def __post_init__(self) -> None:
        """Validate dimensions and constants before device allocation.

        Raises:
            ValueError: The width or history length is not a positive integer, or
                a constant has an unsupported type or shape.
        """
        if type(self.width) is not int or self.width < 1:
            raise ValueError("Term width must be a positive integer.")
        if type(self.history_length) is not int or self.history_length < 1:
            raise ValueError("Term history length must be a positive integer.")
        offsets = _numbers(self.offsets, 0)
        if offsets is None:
            offsets = _numbers(self.offsets, self.width)
        if offsets is None:
            raise ValueError(f"Term {self.semantic!r}: offsets must be empty or {self.width} numbers.")
        object.__setattr__(self, "offsets", offsets)
        if self.scale is not None and not (isinstance(self.scale, Real) and not isinstance(self.scale, bool)):
            scale = _numbers(self.scale, self.width)
            if scale is None:
                raise ValueError(f"Term {self.semantic!r}: scale must be a number or {self.width} numbers.")
            object.__setattr__(self, "scale", scale)
        if self.clip is not None and _numbers(self.clip, 0) is None:
            clip = _numbers(self.clip, 2) or _pairs(self.clip, self.width)
            if clip is None:
                raise ValueError(f"Term {self.semantic!r}: clip must be a (low, high) pair or {self.width} pairs.")
            object.__setattr__(self, "clip", clip)


@dataclass(frozen=True)
class PolicyBinding:
    """Ordered descriptor terms, independent of a simulation or inference runtime.

    Args:
        observation_terms: Input terms in model order.
        action_terms: Output terms in model order.
    """

    observation_terms: tuple[Term, ...]
    action_terms: tuple[Term, ...]


_OBSERVATIONS = {
    "base_lin_vel": kernels.BASE_LIN_VEL,
    "base_ang_vel": kernels.BASE_ANG_VEL,
    "projected_gravity": kernels.PROJECTED_GRAVITY,
    "generated_commands": kernels.GENERATED_COMMANDS,
    "joint_pos": kernels.JOINT_POS,
    "joint_pos_rel": kernels.JOINT_POS_REL,
    "joint_vel": kernels.JOINT_VEL,
    "joint_vel_rel": kernels.JOINT_VEL_REL,
    "last_action": kernels.LAST_ACTION,
}
_ACTIONS = {
    "JointPositionAction": "joint_position",
    "JointVelocityAction": "joint_velocity",
    "JointEffortAction": "joint_effort",
}


def _descriptor_term(path: str, *fields: object) -> Term:
    """Build one descriptor term, naming the exported term in validation errors.

    Args:
        path: Exported term path.
        *fields: Positional :class:`Term` fields.

    Returns:
        The validated term.

    Raises:
        ValueError: A term field is invalid.
    """
    try:
        return Term(*fields)
    except ValueError as error:
        raise ValueError(f"{path!r}: {error}") from error


def derive_binding(io_descriptor: Mapping) -> PolicyBinding:
    """Parse supported locomotion terms without importing Isaac Lab.

    Args:
        io_descriptor: Exported descriptor mapping.

    Returns:
        Validated term descriptions.

    Raises:
        ValueError: A descriptor uses an unsupported feature.
    """
    observations = []
    for record in io_descriptor["observations"]["policy"]:
        if record.get("dtype", "torch.float32") != "torch.float32":
            raise ValueError("Policy observation descriptors must use float32.")
        path = record["full_path"]
        name = path.removeprefix("isaaclab.envs.mdp.observations.")
        if name not in _OBSERVATIONS:
            raise ValueError(f"Unsupported observation {path!r}.")
        overloads = record.get("overloads") or {}
        # Current exporters put modifiers in `extras`; older descriptors used
        # the record or `overloads`. None of these may silently alter deployment.
        locations = (record, overloads, record.get("extras") or {})
        if any(location.get("noise") is not None or location.get("modifiers") for location in locations):
            raise ValueError("Deployment observation noise/modifiers are unsupported.")
        for location in locations:
            for key in ("delay_min_lag", "delay_max_lag"):
                lag = location.get(key, 0)
                if type(lag) is not int or lag != 0:
                    raise ValueError(f"Observation {path!r}: unsupported observation delay {key}={lag!r}.")
            hold = location.get("delay_hold_prob", 1.0)
            if not isinstance(hold, (int, float)) or not 0.0 <= hold <= 1.0:
                raise ValueError("Observation delay_hold_prob must lie in [0, 1].")
        history = overloads.get("history_length") or 1
        if type(history) is not int or history < 1 or overloads.get("flatten_history_dim") is False:
            raise ValueError("Only positive, flattened observation histories are supported.")
        offsets = record.get("joint_pos_offsets" if name == "joint_pos_rel" else "joint_vel_offsets", ())
        if name not in {"joint_pos_rel", "joint_vel_rel"}:
            offsets = ()
        observations.append(
            _descriptor_term(
                path,
                name,
                prod(record["shape"]),
                tuple(record.get("joint_names", ())),
                offsets,
                overloads.get("scale"),
                overloads.get("clip"),
                history,
            )
        )
    actions = []
    for record in io_descriptor["actions"]:
        if record.get("dtype", "torch.float32") != "torch.float32":
            raise ValueError("Policy action descriptors must use float32.")
        path = record["full_path"]
        name = path.removeprefix("isaaclab.envs.mdp.actions.joint_actions.")
        if name not in _ACTIONS:
            raise ValueError(f"Unsupported action {path!r}.")
        width = prod(record["shape"])
        offset = record.get("offset", 0.0)
        # A scalar offset applies to every feature; Term validates either form.
        offsets = offset if isinstance(offset, (tuple, list)) else (0.0 if offset is None else offset,) * width
        actions.append(
            _descriptor_term(
                path,
                _ACTIONS[name],
                width,
                tuple(record["joint_names"]),
                offsets,
                record.get("scale"),
                record.get("clip"),
            )
        )
    return PolicyBinding(tuple(observations), tuple(actions))


def _vector(value: object, width: int, default: float) -> np.ndarray:
    result = np.broadcast_to(np.asarray(default if value is None else value, dtype=np.float32), (width,)).copy()
    if not np.isfinite(result).all():
        raise ValueError("Policy constants must be finite.")
    return result


def _bounds(value: object, width: int) -> tuple[np.ndarray, np.ndarray]:
    if value is None or len(value) == 0:
        return np.full(width, -np.inf, dtype=np.float32), np.full(width, np.inf, dtype=np.float32)
    pairs = np.broadcast_to(np.asarray(value, dtype=np.float32), (width, 2))
    if (
        np.isnan(pairs).any()
        or np.isposinf(pairs[:, 0]).any()
        or np.isneginf(pairs[:, 1]).any()
        or np.any(pairs[:, 0] > pairs[:, 1])
    ):
        raise ValueError("Invalid policy clipping bounds.")
    return pairs[:, 0], pairs[:, 1]


class BoundPolicy:
    """Static joint mappings and constants on the deployment device.

    The binding can be shared by controllers. Episode buffers belong to each
    controller. No simulation is created or advanced here.

    Args:
        binding: Ordered observation/action description.
        robot_joint_space: Simulator DOF order.
        device: Warp device used throughout the deployment.

    Example:
        >>> interface = bind_policy(description, robot_joint_space=["left", "right"], device="cpu")
        >>> interface.action_width
        2
    """

    def __init__(self, binding: PolicyBinding, robot_joint_space: Sequence[str], *, device: str) -> None:
        self.device = wp.get_device(device)
        self.binding = binding
        self.joint_names = tuple(robot_joint_space)
        if not self.joint_names or len(set(self.joint_names)) != len(self.joint_names):
            raise ValueError("Robot joint names must be nonempty and unique.")
        self.action_width = sum(t.width for t in binding.action_terms)
        self.sample_width = sum(t.width for t in binding.observation_terms)
        self.observation_width = sum(t.width * t.history_length for t in binding.observation_terms)
        if not binding.observation_terms or not binding.action_terms:
            raise ValueError("Policy must declare observations and actions.")
        if self.device.is_cuda and any(term.semantic != "joint_position" for term in binding.action_terms):
            raise ValueError("CUDA policies support joint-position actions only.")
        obs_codes, obs_indices, obs_offsets, obs_scales, obs_low, obs_high = [], [], [], [], [], []
        for term in binding.observation_terms:
            if term.semantic not in _OBSERVATIONS:
                raise ValueError(f"Unsupported observation {term.semantic!r}.")
            if term.semantic.startswith("joint_"):
                indices = self._resolve_joints(term)
            else:
                expected = self.action_width if term.semantic == "last_action" else 3
                if term.width != expected:
                    raise ValueError(f"{term.semantic} must have width {expected}.")
                indices = list(range(term.width))
            if term.semantic in {"joint_pos_rel", "joint_vel_rel"} and len(term.offsets) != term.width:
                raise ValueError("Relative joint observations require explicit exported defaults.")
            lo, hi = _bounds(term.clip, term.width)
            obs_codes.extend([_OBSERVATIONS[term.semantic]] * term.width)
            obs_indices.extend(indices)
            obs_offsets.extend(_vector(term.offsets or None, term.width, 0))
            obs_scales.extend(_vector(term.scale, term.width, 1))
            obs_low.extend(lo)
            obs_high.extend(hi)
        self.observation_arrays = tuple(
            wp.array(v, dtype=d, device=self.device)
            for v, d in (
                (obs_codes, wp.int32),
                (obs_indices, wp.int32),
                (obs_offsets, wp.float32),
                (obs_scales, wp.float32),
                (obs_low, wp.float32),
                (obs_high, wp.float32),
            )
        )
        rows, indices, offsets, scales, lows, highs = [], [], [], [], [], []
        fields = ("joint_position", "joint_velocity", "joint_effort")
        selections = [[], [], []]
        occupied = set()
        for term in binding.action_terms:
            if term.semantic not in fields or term.history_length != 1:
                raise ValueError(f"Unsupported action {term.semantic!r}.")
            row = fields.index(term.semantic)
            selected = self._resolve_joints(term)
            if occupied.intersection(selected):
                raise ValueError("Action terms must not command the same joint more than once.")
            occupied.update(selected)
            selections[row].extend(selected)
            count = len(selected)
            lo, hi = _bounds(term.clip, count)
            rows.extend([row] * count)
            indices.extend(selected)
            offsets.extend(_vector(term.offsets or None, count, 0))
            scales.extend(_vector(term.scale, count, 1))
            lows.extend(lo)
            highs.extend(hi)
        self.command_width = len(indices)
        self.action_arrays = tuple(
            wp.array(v, dtype=d, device=self.device)
            for v, d in (
                (rows, wp.int32),
                (indices, wp.int32),
                (offsets, wp.float32),
                (scales, wp.float32),
                (lows, wp.float32),
                (highs, wp.float32),
            )
        )
        self.selections = tuple(tuple(sorted(s)) for s in selections)

    def _resolve_joints(self, term: Term) -> list[int]:
        if len(term.joint_names) != term.width or len(set(term.joint_names)) != term.width:
            raise ValueError("Joint terms require one unique name per feature.")
        try:
            return [self.joint_names.index(name) for name in term.joint_names]
        except ValueError as error:
            raise ValueError(f"Policy joints are absent from the robot: {term.joint_names}.") from error


def bind_policy(binding: PolicyBinding, *, robot_joint_space: Sequence[str], device: str = "cpu") -> BoundPolicy:
    """Resolve joint names and prepare static constants once.

    Args:
        binding: Parsed policy descriptor.
        robot_joint_space: Simulator joint order.
        device: CPU or CUDA deployment device. CUDA policies use position targets only.

    Returns:
        Prepared interface shared by the model and controller.

    Raises:
        ValueError: The descriptor or joint layout is invalid for the selected device.
    """
    return BoundPolicy(binding, robot_joint_space, device=device)
