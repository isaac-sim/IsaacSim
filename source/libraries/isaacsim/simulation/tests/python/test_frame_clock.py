# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Check exact frame intervals and deterministic wall-clock pacing."""

from __future__ import annotations

import isaacsim.simulation as simulation
import isaacsim.simulation.impl.frame_clock as frame_clock
import pytest
from isaacsim.simulation import FrameClock, RationalRate


class FakeTime:
    """Supply a monotonic clock whose sleeps advance without waiting."""

    def __init__(self) -> None:
        self.now_ns = 0
        self.oversleep_ns = 0
        self.sleeps: list[float] = []
        self.reads = 0

    def monotonic_ns(self) -> int:
        """Return the controlled wall-clock time."""
        self.reads += 1
        return self.now_ns

    def sleep(self, seconds: float) -> None:
        """Record the requested wait and advance time by its actual duration."""
        self.sleeps.append(seconds)
        self.now_ns += round(seconds * 1_000_000_000) + self.oversleep_ns


@pytest.fixture
def wall_time(monkeypatch: pytest.MonkeyPatch) -> FakeTime:
    """Replace wall-clock reads and waits with a deterministic fake."""
    clock = FakeTime()
    monkeypatch.setattr(frame_clock.time, "monotonic_ns", clock.monotonic_ns)
    monkeypatch.setattr(frame_clock.time, "sleep", clock.sleep)
    return clock


def test_frame_clock_is_public() -> None:
    """Expose the helper through the public simulation package."""
    assert simulation.FrameClock is FrameClock
    assert "FrameClock" in simulation.__all__


def test_time_zero_is_followed_by_exact_60_hz_intervals() -> None:
    """Activate time zero once, then preserve the alternating rounded periods."""
    clock = FrameClock(RationalRate(60))
    assert [clock.next_interval_ns() for _ in range(7)] == [
        1,
        16_666_667,
        16_666_666,
        16_666_667,
        16_666_667,
        16_666_666,
        16_666_667,
    ]


@pytest.mark.parametrize("numerator, denominator", [(60, 1), (30_000, 1001), (60_000, 1001)])
def test_rational_intervals_do_not_accumulate_rounding_drift(numerator: int, denominator: int) -> None:
    """Complete an exact number of rational-rate periods with no accumulated error."""
    clock = FrameClock(RationalRate(numerator, denominator))
    assert clock.next_interval_ns() == 1
    assert sum(clock.next_interval_ns() for _ in range(numerator)) == denominator * 1_000_000_000


def test_minimum_period_stays_positive() -> None:
    """Support the one-nanosecond rate boundary without returning zero."""
    clock = FrameClock(RationalRate(1_000_000_000))
    assert [clock.next_interval_ns() for _ in range(4)] == [1, 1, 1, 1]


@pytest.mark.parametrize("rate", [RationalRate(1_000_000_001), RationalRate(1, 2**64 - 1)])
def test_unrepresentable_period_is_rejected_at_construction(rate: RationalRate) -> None:
    """Reject a rate that cannot produce valid nanosecond intervals."""
    with pytest.raises(ValueError):
        FrameClock(rate)


def test_timeline_overflow_does_not_advance_the_clock() -> None:
    """Propagate period overflow without consuming a frame."""
    clock = FrameClock(RationalRate(1, 5_000_000_000))
    assert clock.next_interval_ns() == 1
    assert clock.next_interval_ns() == 5_000_000_000_000_000_000
    for _ in range(2):
        with pytest.raises(OverflowError):
            clock.next_interval_ns()


def test_unpaced_clock_never_reads_or_waits_for_wall_time(wall_time: FakeTime) -> None:
    """Advance headless runs without consulting the wall clock."""
    clock = FrameClock(RationalRate(10))
    assert [clock.next_interval_ns() for _ in range(3)] == [1, 100_000_000, 100_000_000]
    assert wall_time.reads == 0
    assert wall_time.sleeps == []


def test_pacing_starts_on_first_call_and_subtracts_frame_work(wall_time: FakeTime) -> None:
    """Ignore setup time and wait only for the unused part of each frame."""
    clock = FrameClock(RationalRate(10), realtime=True)
    assert wall_time.reads == 0
    wall_time.now_ns = 9_000_000_000
    assert clock.next_interval_ns() == 1
    assert wall_time.sleeps == []

    wall_time.now_ns += 25_000_000
    assert clock.next_interval_ns() == 100_000_000
    assert wall_time.sleeps == pytest.approx([0.075])
    assert wall_time.now_ns == 9_100_000_000


def test_slow_frame_reanchors_pacing_without_catching_up(wall_time: FakeTime) -> None:
    """Resume ordinary pacing after a frame takes longer than its period."""
    clock = FrameClock(RationalRate(10), realtime=True)
    clock.next_interval_ns()
    wall_time.now_ns += 250_000_000
    assert clock.next_interval_ns() == 100_000_000
    assert wall_time.sleeps == []

    wall_time.now_ns += 10_000_000
    assert clock.next_interval_ns() == 100_000_000
    assert wall_time.sleeps == pytest.approx([0.09])
    assert wall_time.now_ns == 350_000_000


def test_oversleep_is_absorbed_by_the_next_wait(wall_time: FakeTime) -> None:
    """Keep the average rate exact by shortening the wait after an oversleep."""
    clock = FrameClock(RationalRate(10), realtime=True)
    clock.next_interval_ns()
    wall_time.oversleep_ns = 20_000_000
    assert clock.next_interval_ns() == 100_000_000
    assert wall_time.now_ns == 120_000_000

    wall_time.oversleep_ns = 0
    wall_time.now_ns += 10_000_000
    assert clock.next_interval_ns() == 100_000_000
    assert wall_time.sleeps == pytest.approx([0.1, 0.07])
    assert wall_time.now_ns == 200_000_000


def test_frame_late_by_less_than_one_interval_keeps_deadlines(wall_time: FakeTime) -> None:
    """Skip one wait after a slightly late frame, then return to the original schedule."""
    clock = FrameClock(RationalRate(10), realtime=True)
    clock.next_interval_ns()
    wall_time.now_ns += 150_000_000
    assert clock.next_interval_ns() == 100_000_000
    assert wall_time.sleeps == []

    wall_time.now_ns += 10_000_000
    assert clock.next_interval_ns() == 100_000_000
    assert wall_time.sleeps == pytest.approx([0.04])
    assert wall_time.now_ns == 200_000_000


def test_frame_late_by_exactly_one_interval_keeps_deadlines(wall_time: FakeTime) -> None:
    """Treat a frame exactly one interval late as recoverable rather than restarting pacing."""
    clock = FrameClock(RationalRate(10), realtime=True)
    clock.next_interval_ns()
    wall_time.now_ns += 200_000_000
    assert clock.next_interval_ns() == 100_000_000
    assert clock.next_interval_ns() == 100_000_000
    assert wall_time.sleeps == []

    wall_time.now_ns += 10_000_000
    assert clock.next_interval_ns() == 100_000_000
    assert wall_time.sleeps == pytest.approx([0.09])
    assert wall_time.now_ns == 300_000_000


def test_paced_rate_does_not_drift_with_repeated_oversleep(wall_time: FakeTime) -> None:
    """Hold the long-run wall time to the simulated time despite every sleep overshooting."""
    clock = FrameClock(RationalRate(60), realtime=True)
    wall_time.oversleep_ns = 1_000_000
    simulated_ns = sum(clock.next_interval_ns() for _ in range(241)) - 1
    assert simulated_ns == 4_000_000_000
    assert wall_time.now_ns == simulated_ns + wall_time.oversleep_ns


def test_clocks_keep_independent_progress_and_pacing(wall_time: FakeTime) -> None:
    """Keep a fresh clock independent of another instance's frame history."""
    first = FrameClock(RationalRate(10), realtime=True)
    second = FrameClock(RationalRate(20), realtime=True)
    assert first.next_interval_ns() == 1
    assert first.next_interval_ns() == 100_000_000
    assert second.next_interval_ns() == 1
    assert second.next_interval_ns() == 50_000_000
    assert wall_time.sleeps == pytest.approx([0.1, 0.05])
    assert first.next_interval_ns() == 100_000_000
    assert wall_time.sleeps == pytest.approx([0.1, 0.05, 0.05])
