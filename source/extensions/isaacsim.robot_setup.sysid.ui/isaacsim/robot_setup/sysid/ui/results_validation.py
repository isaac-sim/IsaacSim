# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Render-ready validation results of a solve: per-joint errors, a verdict, and chart series.

Pure data. The Results page draws these with the Gain Tuner chart widget, so the two
tools read the same way.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass, field
from enum import Enum
from typing import Any

import numpy as np

# Distinct joint colors as RGB; each joint keeps its color across every chart and group.
_JOINT_PALETTE = (
    (0x4E, 0xA8, 0xDE),
    (0xF2, 0x8E, 0x2B),
    (0x59, 0xC1, 0x7A),
    (0xE1, 0x57, 0x59),
    (0xB0, 0x7A, 0xD6),
    (0xED, 0xC9, 0x48),
    (0x4D, 0xC9, 0xC1),
    (0xF2, 0x8C, 0xB1),
    (0x9C, 0x75, 0x5F),
    (0xBA, 0xB0, 0xAC),
)
_MUTED_GRAY = 0x78
_IMPROVEMENT_TOLERANCE = 0.01


class Channel(str, Enum):
    """Signals a validation rollout compares against the recording."""

    POSITION = "Position"
    VELOCITY = "Velocity"
    EFFORT = "Effort"


_CHANNEL_ATTRIBUTES = {
    Channel.POSITION: ("measured_positions", "simulated_positions"),
    Channel.VELOCITY: ("measured_velocities", "simulated_velocities"),
    Channel.EFFORT: ("measured_efforts", "simulated_efforts"),
}


class Verdict(str, Enum):
    """How the identified parameters changed the held-out error."""

    IMPROVED = "improved"
    MIXED = "mixed"
    WORSE = "worse"
    UNCHANGED = "unchanged"
    NO_BASELINE = "no_baseline"


@dataclass(frozen=True)
class JointError:
    """Held-out RMSE of one joint on one channel, before and after identification."""

    untuned: float | None
    tuned: float | None

    @property
    def change(self) -> float | None:
        """Relative change of the error; negative is an improvement."""
        if self.untuned is None or self.tuned is None:
            return None
        if not (math.isfinite(self.untuned) and math.isfinite(self.tuned)):
            # A rollout that diverged has no finite error: diverging is worse, recovering is better.
            if not math.isfinite(self.untuned) and not math.isfinite(self.tuned):
                return 0.0
            return -1.0 if math.isfinite(self.tuned) else math.inf
        if self.untuned <= 0.0:
            # An error that was already zero and stayed zero did not change.
            return 0.0 if self.tuned <= 0.0 else None
        return (self.tuned - self.untuned) / self.untuned

    @property
    def verdict(self) -> Verdict:
        """Classify the change, treating a change under one percent as none."""
        change = self.change
        if change is None:
            return Verdict.NO_BASELINE
        if change < -_IMPROVEMENT_TOLERANCE:
            return Verdict.IMPROVED
        if change > _IMPROVEMENT_TOLERANCE:
            return Verdict.WORSE
        return Verdict.UNCHANGED


@dataclass(frozen=True)
class JointErrorRow:
    """One joint's errors on every channel the run recorded."""

    joint: str
    errors: dict[Channel, JointError]


@dataclass(frozen=True)
class ChartData:
    """Series of one chart in the layout the Gain Tuner chart widget takes.

    Series are concatenated group by group, one series per joint in each group. The
    first group is the recording, which is the reference the simulated groups are read against.
    """

    channel: Channel
    unit: str
    legends: tuple[str, ...]
    x_data: tuple[np.ndarray, ...]
    y_data: tuple[np.ndarray, ...]
    colors: tuple[int, ...]
    series_labels: tuple[str, ...]
    joint_labels: tuple[str, ...]
    reference_count: int


@dataclass
class ValidationSegment:
    """Validation results of one held-out segment."""

    name: str
    joints: tuple[str, ...]
    rows: tuple[JointErrorRow, ...]
    channels: tuple[Channel, ...]
    units: dict[Channel, str]
    _series: dict[Channel, dict[str, Any]] = field(default_factory=dict, repr=False)

    @property
    def verdict(self) -> Verdict:
        """Summarize every joint and channel into one verdict for the segment."""
        verdicts = {error.verdict for row in self.rows for error in row.errors.values()}
        verdicts.discard(Verdict.NO_BASELINE)
        if not verdicts:
            return Verdict.NO_BASELINE
        if Verdict.IMPROVED in verdicts and Verdict.WORSE in verdicts:
            return Verdict.MIXED
        if Verdict.WORSE in verdicts:
            return Verdict.WORSE
        if Verdict.IMPROVED in verdicts:
            return Verdict.IMPROVED
        return Verdict.UNCHANGED

    def verdict_text(self) -> str:
        """Describe the verdict with the counts behind it.

        Returns:
            One sentence for the banner above the error table.
        """
        errors = [error.verdict for row in self.rows for error in row.errors.values()]
        compared = [verdict for verdict in errors if verdict is not Verdict.NO_BASELINE]
        if not compared:
            return "No untuned baseline was rolled out, so the errors below cannot be compared."
        improved = sum(verdict is Verdict.IMPROVED for verdict in compared)
        worse = sum(verdict is Verdict.WORSE for verdict in compared)
        summary = f"{improved} of {len(compared)} joint errors improved on held-out data"
        if worse:
            summary += f", {worse} got worse"
        return summary + "."

    def chart(self, channel: Channel, joint_indices: Sequence[int] | None = None) -> ChartData | None:
        """Build the chart of one channel for the chosen joints.

        Args:
            channel: Signal to plot.
            joint_indices: Joints to include; every joint when omitted.

        Returns:
            Chart series, or ``None`` when the run has no data for the channel.
        """
        series = self._series.get(channel)
        if not series:
            return None
        available = [index for index in range(len(self.joints)) if index in series["measured"]]
        chosen = [index for index in available if joint_indices is None or index in joint_indices]
        if not chosen:
            return None
        groups = [("Measured", "measured", 0.6)]
        if any(index in series["untuned"] for index in chosen):
            groups.append(("Untuned", "untuned", -0.6))
        groups.append(("Tuned", "tuned", 0.0))
        x_data: list[np.ndarray] = []
        y_data: list[np.ndarray] = []
        colors: list[int] = []
        labels: list[str] = []
        empty = (np.zeros(0), np.zeros(0))
        for legend, key, shade in groups:
            for index in chosen:
                times, values = series[key].get(index, empty)
                x_data.append(times)
                y_data.append(values)
                colors.append(joint_color(index, shade))
                labels.append(f"{legend} ({self.joints[index]})")
        return ChartData(
            channel=channel,
            unit=self.units[channel],
            legends=tuple(legend for legend, _key, _shade in groups),
            x_data=tuple(x_data),
            y_data=tuple(y_data),
            colors=tuple(colors),
            series_labels=tuple(labels),
            joint_labels=tuple(self.joints[index] for index in chosen),
            reference_count=len(chosen),
        )


def joint_color(joint_index: int, shade: float = 0.0) -> int:
    """Return a joint's chart color as the 0xAABBGGRR integer omni.ui takes.

    Args:
        joint_index: Joint position in the run; colors repeat after the palette ends.
        shade: Positive values blend toward white and negative values toward a neutral
            gray, so the groups of one joint stay recognizably the same color and all
            of them stay readable on the dark chart.

    Returns:
        Opaque ABGR color.
    """
    red, green, blue = _JOINT_PALETTE[joint_index % len(_JOINT_PALETTE)]
    target = 255 if shade > 0 else _MUTED_GRAY
    amount = min(abs(shade), 1.0)
    red, green, blue = (round(channel + (target - channel) * amount) for channel in (red, green, blue))
    return (255 << 24) | (blue << 16) | (green << 8) | red


def _rmse(measured: np.ndarray, simulated: np.ndarray) -> float | None:
    """Return the RMSE over the shared samples; None without samples, infinity when a sample is not finite."""
    count = min(measured.shape[0], simulated.shape[0])
    if count < 1:
        return None
    difference = simulated[:count] - measured[:count]
    if not np.isfinite(difference).all():
        # The rollout diverged. Leaving its bad samples out would report only the part that went well.
        return math.inf
    return float(math.sqrt(float(np.mean(difference * difference))))


def _series_of(
    rollout: object | None, attribute: str, index: int, scale: float
) -> tuple[np.ndarray, np.ndarray] | None:
    """Return one joint's values against time from the start of its rollout."""
    values = getattr(rollout, attribute, None) or [] if rollout is not None else []
    times = getattr(rollout, "times", None) if rollout is not None else None
    if index >= len(values) or times is None:
        return None
    count = min(len(times), len(values[index]))
    if count < 2:
        return None
    time_array = np.asarray(times[:count], dtype=np.float64)
    return time_array - time_array[0], np.asarray(values[index][:count], dtype=np.float64) * scale


def _unit(channel: Channel, rotational: Sequence[bool]) -> str:
    """Return the display unit of a channel, naming both units when rotational and linear joints are mixed."""
    if channel is Channel.EFFORT:
        return "Nm" if all(rotational) else ("N" if not any(rotational) else "Nm | N")
    suffix = "/s" if channel is Channel.VELOCITY else ""
    if all(rotational):
        return f"°{suffix}"
    if not any(rotational):
        return f"m{suffix}"
    return f"°{suffix} | m{suffix}"


def build_validation_segments(
    result: object,
    joint_names: Sequence[str],
    rotational: Sequence[bool] | None = None,
) -> tuple[ValidationSegment, ...]:
    """Turn a run's validation rollouts into per-segment errors and chart series.

    Angles are shown in degrees, as the Gain Tuner charts show them; linear joints stay in meters.

    Args:
        result: Completed run result carrying tuned and, when available, untuned validation rollouts.
        joint_names: Joint names in the run's joint order.
        rotational: Whether each joint is rotational; every joint when omitted.

    Returns:
        One entry per validation segment that produced a rollout.
    """
    tuned_rollouts = list(getattr(result, "tuned_validation_rollouts", None) or [])
    untuned_rollouts = list(getattr(result, "untuned_validation_rollouts", None) or [])
    metrics = list(getattr(result, "tuned_validation_metrics", None) or [])
    segments: list[ValidationSegment] = []
    for rollout_index, tuned in enumerate(tuned_rollouts):
        untuned = untuned_rollouts[rollout_index] if rollout_index < len(untuned_rollouts) else None
        joint_count = len(getattr(tuned, "measured_positions", None) or [])
        if joint_count < 1:
            continue
        names = tuple(
            joint_names[index] if index < len(joint_names) else f"Joint {index + 1}" for index in range(joint_count)
        )
        is_rotational = [
            bool(rotational[index]) if rotational is not None and index < len(rotational) else True
            for index in range(joint_count)
        ]
        series: dict[Channel, dict[str, Any]] = {}
        errors: list[dict[Channel, JointError]] = [{} for _ in range(joint_count)]
        channels: list[Channel] = []
        for channel, (measured_attribute, simulated_attribute) in _CHANNEL_ATTRIBUTES.items():
            channel_series: dict[str, Any] = {"measured": {}, "untuned": {}, "tuned": {}}
            for index in range(joint_count):
                scale = 180.0 / math.pi if is_rotational[index] and channel is not Channel.EFFORT else 1.0
                measured = _series_of(tuned, measured_attribute, index, scale)
                simulated = _series_of(tuned, simulated_attribute, index, scale)
                if measured is None or simulated is None or not np.isfinite(measured[1]).all():
                    continue
                channel_series["measured"][index] = measured
                channel_series["tuned"][index] = simulated
                baseline = _series_of(untuned, simulated_attribute, index, scale)
                if baseline is not None:
                    channel_series["untuned"][index] = baseline
                errors[index][channel] = JointError(
                    untuned=_rmse(measured[1], baseline[1]) if baseline is not None else None,
                    tuned=_rmse(measured[1], simulated[1]),
                )
            if channel_series["measured"]:
                series[channel] = channel_series
                channels.append(channel)
        if not channels:
            continue
        name = str(getattr(metrics[rollout_index], "name", "")) if rollout_index < len(metrics) else ""
        segments.append(
            ValidationSegment(
                name=name or f"Validation {rollout_index + 1}",
                joints=names,
                rows=tuple(JointErrorRow(names[index], errors[index]) for index in range(joint_count)),
                channels=tuple(channels),
                units={channel: _unit(channel, is_rotational) for channel in channels},
                _series=series,
            )
        )
    return tuple(segments)
