# SPDX-FileCopyrightText: Copyright (c) 2025-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Clip chart series to the leading run of usable samples.

Copied from ``isaacsim.robot_setup.gain_tuner.divergence`` so the joint chart does not
need the Gain Tuner extension.
"""

from __future__ import annotations

import numpy as np


def valid_prefix_length(
    x_series: np.ndarray | None = None,
    y_series: np.ndarray | None = None,
    *,
    limit: float | None = None,
) -> int:
    """Return the length of the leading run of physically meaningful samples.

    Both failure modes have to be cut, because a chart's axis range is shared: one
    NaN blanks every series, and one astronomical sample stretches the range so far
    that the real motion compresses into less than a pixel.  Either way the chart
    looks empty.

    Only the leading run is measured, so a joint that recovers after diverging keeps
    nothing past its first unusable sample.

    ``limit`` bounds ``y_series`` only.  The x series carries sample times, whose
    scale is unrelated to the plotted quantity, so it is checked for finiteness
    alone -- hence keyword-only, so a transposed call cannot silently bound the
    timestamps instead.

    Args:
        x_series: Sample times, or ``None`` when the caller has no x array.
        y_series: Recorded values, or ``None``.
        limit: Largest magnitude ``y_series`` may reach, as returned by
            a per-series divergence limit; ``None`` applies no bound.

    Returns:
        The number of leading samples usable in every supplied array.

    Example:

    .. code-block:: python

        >>> import numpy as np
        >>> from isaacsim.robot_setup.sysid.ui.joint_chart_series import valid_prefix_length

        >>> valid_prefix_length(np.array([0.0, 1.0, 2.0]), np.array([1.0, 2.0, np.nan]))
        2
        >>> valid_prefix_length(y_series=np.array([1.0, 2.0, 1e19]), limit=100.0)
        2
    """
    arrays = [a for a in (x_series, y_series) if a is not None]
    if not arrays:
        return 0
    length = min(len(a) for a in arrays)
    if length == 0:
        return 0
    valid = np.ones(length, dtype=bool)
    for a in arrays:
        valid &= np.isfinite(np.asarray(a, dtype=float)[:length])
    if limit is not None and y_series is not None:
        y = np.asarray(y_series, dtype=float)[:length]
        # Non-finite samples already read as invalid above; suppress the compare
        # warning they raise here rather than letting it reach the log.
        with np.errstate(invalid="ignore"):
            valid &= np.abs(y) <= limit
    if bool(valid.all()):
        return length
    return int(np.argmin(valid))


def clip_series_to_valid(
    x_data: list[np.ndarray],
    y_data: list[np.ndarray],
    *,
    limits: list[float | None] | None = None,
) -> tuple[list[np.ndarray], list[np.ndarray]]:
    """Truncate each parallel ``(x, y)`` series pair where its data stops being usable.

    Args:
        x_data: Per-series x arrays; may be shorter than ``y_data``.
        y_data: Per-series y arrays.
        limits: Per-series magnitude bounds aligned with ``y_data``, as returned by
            a per-series divergence limit.  A ``None`` entry, or a list shorter than
            ``y_data``, cuts only non-finite samples in that series.  Bounds are
            per-series so that one joint's range cannot govern another's, and so
            that adding or removing a joint from the chart cannot change how the
            others are clipped.

    Returns:
        Tuple of the clipped ``(x_data, y_data)`` lists.

    Example:

    .. code-block:: python

        >>> import numpy as np
        >>> from isaacsim.robot_setup.sysid.ui.joint_chart_series import clip_series_to_valid

        >>> xs, ys = clip_series_to_valid([np.array([0.0, 1.0])], [np.array([3.0, np.inf])])
        >>> ys[0].tolist()
        [3.0]
    """
    clipped_x: list[np.ndarray] = []
    clipped_y: list[np.ndarray] = []
    for i, y in enumerate(y_data):
        x = x_data[i] if i < len(x_data) else None
        limit = limits[i] if (limits is not None and i < len(limits)) else None
        count = valid_prefix_length(x, y, limit=limit)
        if x is not None:
            clipped_x.append(x[:count])
        clipped_y.append(y[:count])
    return clipped_x, clipped_y
