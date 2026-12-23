# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Tests for the intentionally small benchmark authoring facade."""

from __future__ import annotations

import asyncio
from typing import Any

import pytest
from isaacsim.performance.benchmarking import benchmark
from isaacsim.performance.benchmarking.impl.authoring import measurement_context
from isaacsim.performance.benchmarking.impl.runner import run_definition


def test_function_decorator_preserves_callable_and_defaults() -> None:
    """Verify that a function decorator preserves the callable and its defaults."""

    @benchmark.subsystem("tests.authoring.function", warmup_samples=0, measured_samples=2)
    def work(count: int = 3) -> int:
        return count

    assert work() == 3
    definition = work.__benchmark_definition__
    assert definition.target is work
    assert definition.parameters == {"count": 3}
    assert definition.warmup_samples == 0
    assert definition.measured_samples == 2


def test_class_decorator_uses_constructor_defaults_and_fixed_lifecycle() -> None:
    """Verify that a class decorator captures defaults and uses the fixed lifecycle."""

    @benchmark.workflow("tests.authoring.class", warmup_frames=1, measured_frames=2)
    class Stateful:
        def __init__(self, value: int = 4) -> None:
            self.value = value

        def run(self) -> None:
            self.value += 1

    instance = Stateful()
    instance.run()
    assert instance.value == 5
    definition = Stateful.__benchmark_definition__
    assert definition.parameters == {"value": 4}
    assert definition.target is Stateful


def test_class_requires_run_and_parameter_defaults() -> None:
    """Reject stateful benchmarks without a run method or parameter defaults."""
    with pytest.raises(TypeError, match=r"require run\(\)"):

        @benchmark.subsystem("tests.authoring.no-run")
        class MissingRun:
            pass

    with pytest.raises(TypeError, match="requires a default"):

        @benchmark.operation("tests.authoring.no-default")
        def missing_default(value: int) -> None:
            del value


def test_measure_and_record_are_noops_outside_a_run() -> None:
    """Keep measurement helpers harmless outside a benchmark run."""
    with benchmark.measure("invalid name with spaces"):
        pass
    benchmark.record("invalid name with spaces", float("nan"), "")


def test_measure_aggregates_nested_regions_and_record_batches_values() -> None:
    """Aggregate nested regions and repeated recorded values."""
    with measurement_context("measurement", 7, retain=True) as state:
        with benchmark.measure("outer"):
            with benchmark.measure("inner"):
                pass
            with benchmark.measure("inner"):
                pass
        benchmark.record("items", 3, "count")
        benchmark.record("items", 4, "count")
        with pytest.raises(ValueError, match="changed units"):
            benchmark.record("items", 5, "items")

    assert set(state.region_values) == {"outer", "outer/inner"}
    assert len(state.region_values["outer/inner"]) == 2
    assert state.recorded_values == {"items": ([3.0, 4.0], "count")}


@pytest.mark.parametrize(
    ("value", "error"),
    (
        (True, TypeError),
        ("0.1", TypeError),
        (-0.1, ValueError),
        (float("inf"), TypeError),
    ),
)
def test_simulated_time_parameter_default_must_be_valid(value: Any, error: type[Exception]) -> None:
    """Reject invalid simulated-time parameter defaults.

    Args:
        value: Invalid default value under test.
        error: Expected validation exception.

    """
    with pytest.raises(error):

        @benchmark.subsystem(
            "tests.authoring.invalid-simulated-time",
            metrics=("simulation",),
            simulated_time="dt",
        )
        def work(dt: Any = value) -> None:
            del dt


@pytest.mark.parametrize(
    ("options", "error", "message"),
    (
        ({"id": "Tests.Upper"}, ValueError, "normalized lowercase identifier"),
        ({"component": ""}, ValueError, "component must be a non-empty string"),
        ({"duration": "instant"}, ValueError, "Unsupported benchmark duration"),
        ({"completion": "eventually"}, ValueError, "Unsupported completion description"),
        ({"warmup_samples": True}, TypeError, "sample counts must be integers"),
        ({"measured_samples": 2.0}, TypeError, "sample counts must be integers"),
        ({"warmup_samples": -1}, ValueError, "warmup >= 0 and measured >= 1"),
        ({"measured_samples": 0}, ValueError, "warmup >= 0 and measured >= 1"),
        ({"seed": False}, TypeError, "seed must be an integer"),
        ({"resources": ()}, ValueError, "resources must contain cpu, gpu, or both"),
        ({"resources": ("cpu", "disk")}, ValueError, "resources must contain cpu, gpu, or both"),
        ({"metrics": ("power",)}, ValueError, "Unsupported metric profiles"),
        ({"metrics": ("simulation",)}, ValueError, "simulation metric profile requires simulated_time"),
        ({"simulated_time": b"dt"}, TypeError, "simulated_time must be a number or parameter name"),
        ({"simulated_time": "missing"}, ValueError, "Simulation-time parameter 'missing' is unavailable"),
    ),
)
def test_decorator_rejects_invalid_declarations(options: dict[str, Any], error: type[Exception], message: str) -> None:
    """Reject each invalid benchmark declaration with its own error.

    Args:
        options: Decorator arguments that replace the valid defaults.
        error: Expected exception type.
        message: Expected part of the exception message.

    """
    arguments = {"id": "tests.authoring.invalid", **options}
    with pytest.raises(error, match=message):

        @benchmark.subsystem(**arguments)
        def work(dt: float = 0.1) -> None:
            del dt


@pytest.mark.parametrize(
    ("arguments", "error", "message"),
    (
        (("bad name", 1, "count"), ValueError, "Invalid benchmark metric name"),
        (("items", 1, " "), ValueError, "units cannot be empty"),
        (("items", True, "count"), TypeError, "values must be numeric"),
        (("items", "1", "count"), TypeError, "values must be numeric"),
        (("items", float("nan"), "count"), ValueError, "values must be finite"),
    ),
)
def test_record_rejects_invalid_values(arguments: tuple[Any, Any, Any], error: type[Exception], message: str) -> None:
    """Reject invalid recorded names, units, and values during a measured sample.

    Args:
        arguments: Name, value, and unit passed to ``benchmark.record``.
        error: Expected exception type.
        message: Expected part of the exception message.

    """
    with measurement_context("measurement", 0, retain=True) as state:
        with pytest.raises(error, match=message):
            benchmark.record(*arguments)
    assert state.recorded_values == {}


def test_measure_rejects_an_invalid_region_name() -> None:
    """Reject a region name that would not form a valid path."""
    with measurement_context("measurement", 0, retain=True) as state:
        with pytest.raises(ValueError, match="Invalid benchmark measurement name"):
            with benchmark.measure("bad name"):
                pass
    assert state.region_values == {}


@pytest.mark.parametrize(
    ("overrides", "message"),
    (
        ({"unknown": 1}, r"Unsupported benchmark parameters: \['unknown'\]"),
        ({"count": True}, "Invalid type for benchmark parameter 'count': expected int, received bool"),
        ({"count": 1.5}, "Invalid type for benchmark parameter 'count': expected int, received float"),
        ({"scale": "1"}, "Invalid type for benchmark parameter 'scale': expected float, received str"),
        ({"scale": float("nan")}, "Invalid parameters for benchmark tests.authoring.parameters"),
    ),
)
def test_parameter_overrides_must_match_the_declared_defaults(overrides: dict[str, Any], message: str) -> None:
    """Reject overrides that are unknown, of another type, or not JSON-compatible.

    Args:
        overrides: Parameter overrides passed to the run.
        message: Expected part of the exception message.

    """

    @benchmark.subsystem("tests.authoring.parameters", warmup_samples=0, measured_samples=1)
    def work(count: int = 1, scale: float = 1.0, label: str | None = None) -> None:
        del count, scale, label

    with pytest.raises(ValueError, match=message):
        asyncio.run(run_definition(work.__benchmark_definition__, parameter_overrides=overrides))


def test_parameter_overrides_accept_integers_for_floats_and_any_type_for_none_defaults() -> None:
    """Accept an integer for a float default and any JSON value for a ``None`` default."""

    @benchmark.subsystem("tests.authoring.parameters-accepted", warmup_samples=0, measured_samples=1)
    def work(scale: float = 1.0, label: str | None = None) -> None:
        del scale, label

    result = asyncio.run(
        run_definition(work.__benchmark_definition__, parameter_overrides={"scale": 2, "label": "fast"})
    )
    assert result.valid, result.errors
    assert result.parameters == {"scale": 2, "label": "fast"}
