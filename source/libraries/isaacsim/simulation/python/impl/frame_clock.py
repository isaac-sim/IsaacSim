# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Exact simulation-step intervals with optional wall-clock pacing."""

from __future__ import annotations

import time

from isaacsim.common.interfaces import Period, RationalRate
from isaacsim.common.profiling import ovpc


class FrameClock:
    """Supply exact step intervals and optionally pace a simulation loop.

    Pass each interval to ``simulation.step()``. The first interval is one nanosecond, so a simulation
    still at time zero activates it before regular frames begin. A clock created after earlier steps,
    such as a viewer's ready wait, still returns one nanosecond first and keeps the existing time
    offset. Later intervals are differences between exact ``Period`` deadlines, so fractional
    nanosecond periods do not accumulate rounding drift. This clock does not advance the simulation
    or change participant rates. Use one clock per loop and call it from one thread.

    Wall-clock pacing starts on the first call, with no initial wait. Each later call waits until an
    absolute deadline one interval after the previous one, so frame work and oversleeps are absorbed
    by shorter waits. The average rate matches the frame rate while frames start within one interval
    of their deadline. A frame that starts more than one interval late resets the deadline to its
    actual start time, without catch-up bursts or skipped simulation steps.

    Args:
        rate: Exact frame frequency, independent of the attached participants' rates.
        realtime: Whether to wait between calls to match the frame rate. When false, the clock
            neither reads wall time nor sleeps.

    Raises:
        ValueError: If the rate's period is below one nanosecond or cannot be represented.

    Example:

    .. code-block:: python

        >>> from isaacsim.simulation import FrameClock, RationalRate

        >>> clock = FrameClock(RationalRate(60))
        >>> clock.next_interval_ns()
        1
        >>> clock.next_interval_ns()
        16666667
    """

    def __init__(self, rate: RationalRate, *, realtime: bool = False) -> None:
        self._period = Period(rate)
        self._realtime = realtime
        self._frame = 0
        self._deadline_ns: int | None = None

    @ovpc.profile(
        name="FrameClock.next_interval_ns", category="isaacsim.simulation", modes=ovpc.InstrumentationMode.NVTX
    )
    def next_interval_ns(self) -> int:
        """Return the next simulation-step duration, waiting first when pacing is enabled.

        Call immediately before each step. Time spent between calls counts toward the next
        wall-clock interval. Realtime pacing uses the same rounded interval as simulation stepping.

        Returns:
            A positive duration in integer nanoseconds to pass to ``simulation.step()``.

        Raises:
            OverflowError: If the next frame's exact timestamp exceeds the supported timeline.

        Example:

        .. code-block:: python

            >>> clock = FrameClock(RationalRate(60))
            >>> clock.next_interval_ns()
            1
            >>> clock.next_interval_ns()
            16666667
            >>> clock.next_interval_ns()
            16666666
        """
        interval_ns = (
            1 if self._frame == 0 else self._period.time_at(self._frame) - self._period.time_at(self._frame - 1)
        )
        if self._realtime:
            now_ns = time.monotonic_ns()
            if self._deadline_ns is None:
                self._deadline_ns = now_ns
            else:
                self._deadline_ns += interval_ns
                remaining_ns = self._deadline_ns - now_ns
                if remaining_ns > 0:
                    time.sleep(remaining_ns / 1_000_000_000)
                elif -remaining_ns > interval_ns:
                    # Too far behind to catch up smoothly; restart pacing from this frame.
                    self._deadline_ns = now_ns
        self._frame += 1
        return interval_ns
