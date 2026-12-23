# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Exercise the shared native rate and cadence API from Python."""

from __future__ import annotations

import math

import pytest
from isaacsim.common.interfaces import Cadence, Period, RationalRate, SimulationViewContext


@pytest.mark.parametrize("fraction", [(60, 1), (30000, 1001), (617, 50), (120000, 2002), (2**64 - 1, 2**64 - 1)])
def test_exact_boundaries_and_inverse(fraction: tuple[int, int]) -> None:
    """Large indices and unreduced fractions retain exact nanosecond timing.

    Args:
        fraction: Numerator and denominator of the frequency.
    """
    numerator, denominator = fraction
    rate = RationalRate(*fraction)
    period = Period(rate)
    assert rate.hz == pytest.approx(numerator / denominator)
    assert rate.period_s == pytest.approx(denominator / numerator)
    for index in (0, 1, 2, 9, 100_000_000):
        # The exact product rounds to the nearest nanosecond, half ties later.
        expected = (2 * index * 10**9 * denominator + numerator) // (2 * numerator)
        assert period.time_at(index) == expected
        assert period.index_at_or_after(expected) == index
        assert period.index_at_or_after(expected + 1) == index + 1
    assert period.time_at(0) == 0


def test_accepted_activations_and_reanchoring() -> None:
    """Only accepted activations advance the clock; explicit intervals reset its anchor."""
    rate = RationalRate(60000, 1001)
    period = Period(rate)
    cadence = Cadence(rate)
    for expected in (0, 16_683_333, 33_366_667, 50_050_000):
        assert cadence.next_time() == cadence.next_time() == expected
        cadence.accept(expected)
    explicit = cadence.next_time(interval_ns=50_000_000)
    assert explicit == 100_050_000
    cadence.accept(explicit, explicit_interval=True)
    assert cadence.next_time() == 116_733_333
    assert period.time_at(0) == 0
    assert period.time_at(1) == 16_683_333
    assert period.index_at_or_after(16_683_334) == 2


@pytest.mark.parametrize("hz, fraction", [(60.0, (60, 1)), (29.97, (2997, 100)), (12.34, (617, 50))])
def test_decimal_hz_uses_native_conversion(hz: float, fraction: tuple[int, int]) -> None:
    """Decimal conversion shares the scheduler's exact fraction rules.

    Args:
        hz: Frequency in hertz.
        fraction: Expected fraction.
    """
    rate = RationalRate.from_hz(hz)
    assert (rate.numerator, rate.denominator) == fraction


@pytest.mark.parametrize("hz", [0, -1, float("inf"), float("nan"), math.sqrt(2), 59.999999999999])
def test_invalid_decimal_rates(hz: float) -> None:
    """Invalid or inexact conversions fail instead of silently rounding.

    Args:
        hz: Unsupported frequency.
    """
    with pytest.raises(ValueError):
        RationalRate.from_hz(hz)


def test_rate_and_cadence_validation() -> None:
    """Frequency values and scheduler limits are validated at their respective boundaries."""
    for numerator, denominator in ((0, 1), (1, 0)):
        with pytest.raises(ValueError):
            RationalRate(numerator, denominator)
    for rate in (RationalRate(10**9 + 1), RationalRate(1, 2**64 - 1)):
        with pytest.raises(ValueError):
            Cadence(rate)
    rate = RationalRate(60)
    cadence = Cadence(rate)
    period = Period(rate)
    with pytest.raises(AttributeError):
        rate.numerator = 30
    with pytest.raises(OverflowError):
        period.time_at(2**64 - 1)
    with pytest.raises(ValueError):
        period.index_at_or_after(-1)
    with pytest.raises(ValueError):
        cadence.next_time(interval_ns=0)
    with pytest.raises(OverflowError):
        Period(RationalRate(1)).index_at_or_after(2**63 - 1)
    assert Period(RationalRate(10**9)).time_at(2**63 - 1) == 2**63 - 1
    assert Period(RationalRate(10**9)).index_at_or_after(2**63 - 1) == 2**63 - 1


def test_view_context_uses_rational_rate() -> None:
    """View configuration shares the rate type used by native and Python participants."""
    context = SimulationViewContext("controller", rate=RationalRate(30000, 1001))
    assert isinstance(context.rate, RationalRate)
    assert Period(context.rate).time_at(3) == 100_100_000
    context.rate = RationalRate(60)
    assert context.rate.hz == 60
    context.rate = None
    assert context.rate is None
    with pytest.raises(TypeError):
        SimulationViewContext("controller", rate=(60, 1))


def test_rate_value_semantics() -> None:
    """Equivalent fractions compare and hash equally without overflowing intermediate products."""
    rate = RationalRate(60)
    assert rate == RationalRate(60) == RationalRate(120, 2)
    assert rate != RationalRate(61) and rate != (60, 1) and rate != 60
    assert len({rate, RationalRate(120, 2), RationalRate(61)}) == 2
    assert {rate: "sixty"}[RationalRate(120, 2)] == "sixty"
    assert RationalRate(2**64 - 1, 2**64 - 1) == RationalRate(1)
    assert hash(RationalRate(2**64 - 1, 2**64 - 1)) == hash(RationalRate(1))
    assert repr(rate) == "RationalRate(60, 1)"
    assert repr(RationalRate(30000, 1001)) == "RationalRate(30000, 1001)"


def test_accept_rejects_invalid_times_without_advancing() -> None:
    """Invalid acceptance leaves the next deadline unchanged, including after a reanchor."""
    cadence = Cadence(RationalRate(60))
    for invalid in (-1, 1):
        with pytest.raises(ValueError):
            cadence.accept(invalid)
        assert cadence.next_time() == 0
    cadence.accept(0)
    cadence.accept(20_000_000, explicit_interval=True)
    for invalid in (-1, 0, 20_000_000):
        with pytest.raises(ValueError):
            cadence.accept(invalid, explicit_interval=True)
        assert cadence.next_time() == 36_666_667
    cadence.accept(2**63 - 1, explicit_interval=True)
    with pytest.raises(OverflowError):
        cadence.next_time()
    with pytest.raises(OverflowError):
        cadence.next_time(interval_ns=1)
