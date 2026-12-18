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

"""Sample-weighted pooling of per-chunk validation metrics."""

from __future__ import annotations

import math
from collections.abc import Iterable
from typing import Any


def validation_summary(metrics) -> dict[str, Any]:  # noqa: ANN001
    """Pool per-chunk validation metrics overall and per excitation.

    Args:
        metrics: Per-chunk validation metrics.

    Returns:
        Sample-weighted summary with ``count``, ``overall``, and ``by_excitation`` entries.
    """
    metrics = list(metrics or [])
    return {
        "count": len(metrics),
        "overall": _validation_metric_group_summary(metrics),
        "by_excitation": {
            excitation: _validation_metric_group_summary(rows)
            for excitation, rows in _metrics_by_excitation(metrics).items()
        },
    }


def _metrics_by_excitation(metrics) -> dict[str, list[Any]]:  # noqa: ANN001
    """Group metrics by excitation label, using "custom" for metrics without one."""
    grouped: dict[str, list[Any]] = {}
    for metric in metrics:
        grouped.setdefault(metric.excitation or "custom", []).append(metric)
    return grouped


def _validation_metric_group_summary(metrics) -> dict[str, Any]:  # noqa: ANN001
    """Summarize chunk metrics as a sample-weighted cost, pooled RMSE per channel and pooled sample counts."""
    metrics = list(metrics or [])
    channels = (
        "position_rmse",
        "velocity_rmse",
        "torque_rmse",
        "end_effector_pose_rmse",
        "contact_force_rmse",
    )
    return {
        "normalized_cost": _weighted_mean_metric(metrics, "normalized_cost"),
        "position_rmse": _weighted_pooled_rmse(metrics, "position_rmse"),
        "velocity_rmse": _weighted_pooled_rmse(metrics, "velocity_rmse"),
        "torque_rmse": _weighted_pooled_rmse(metrics, "torque_rmse"),
        "end_effector_pose_rmse": _weighted_pooled_rmse(metrics, "end_effector_pose_rmse"),
        "contact_force_rmse": _weighted_pooled_rmse(metrics, "contact_force_rmse"),
        # Pooling silently skips non-finite chunks, so the untuned and tuned
        # summaries can cover different data. Publish what each pool actually
        # weighed to make that difference visible.
        "pooled_sample_counts": {name: _pooled_sample_count(metrics, name) for name in channels},
    }


def _weighted_mean_metric(metrics, name: str) -> float | None:  # noqa: ANN001
    """Return the sample-count-weighted mean of a metric over its finite values, or None without any weight."""
    weighted_sum = 0.0
    total_weight = 0
    for metric in metrics:
        value = getattr(metric, name, None)
        if value is None:
            continue
        value = float(value)
        if math.isfinite(value):
            weight = max(0, int(getattr(metric, "sample_count", 0)))
            weighted_sum += weight * value
            total_weight += weight
    if total_weight < 1:
        return None
    return float(weighted_sum / total_weight)


def _pooled_sample_count(metrics: Iterable[Any], name: str) -> int:
    """Return the sample count that contributed to one pooled channel.

    Args:
        metrics: Per-chunk validation metrics.
        name: Metric channel to inspect.

    Returns:
        Total samples with a finite channel value.
    """
    total_weight = 0
    for metric in metrics:
        value = getattr(metric, name, None)
        if value is None:
            continue
        weight = max(0, int(getattr(metric, "sample_count", 0)))
        if math.isfinite(float(value)) and weight:
            total_weight += weight
    return total_weight


def _weighted_pooled_rmse(metrics, name: str) -> float | None:  # noqa: ANN001
    """Return the sample-count-weighted pooled RMSE of a metric over its finite values, or None without any weight."""
    weighted_square_sum = 0.0
    total_weight = 0
    for metric in metrics:
        value = getattr(metric, name, None)
        if value is None:
            continue
        value = float(value)
        weight = max(0, int(getattr(metric, "sample_count", 0)))
        if math.isfinite(value) and weight:
            weighted_square_sum += weight * value * value
            total_weight += weight
    if total_weight < 1:
        return None
    return math.sqrt(weighted_square_sum / total_weight)
