# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Tests for benchmark lifecycle, sampling, validation, and metrics."""

from __future__ import annotations

import asyncio
import json
from importlib.resources import files
from typing import Any

import pytest
from isaacsim.performance.benchmarking import benchmark
from isaacsim.performance.benchmarking.impl import runner
from isaacsim.performance.benchmarking.impl.runner import run_definition
from isaacsim.performance.benchmarking.impl.schema import result_document


def test_stateful_lifecycle_has_no_hidden_invocation_and_validates_once() -> None:
    """Run each stateful lifecycle boundary the documented number of times."""
    events: list[str] = []

    @benchmark.subsystem("tests.runner.lifecycle", warmup_samples=2, measured_samples=3)
    class Stateful:
        def setup(self) -> None:
            events.append("setup")

        def prepare_sample(self) -> None:
            events.append("prepare")

        def run(self) -> None:
            events.append("run")

        def validate(self) -> bool:
            events.append("validate")
            return True

        def teardown(self) -> None:
            events.append("teardown")

    result = asyncio.run(run_definition(Stateful.__benchmark_definition__, run_id="lifecycle"))
    assert result.valid
    assert events.count("run") == 5
    assert events.count("prepare") == 5
    assert events.count("validate") == 1
    assert events[0] == "setup"
    assert events[-1] == "teardown"


def test_partial_setup_failure_still_tears_down() -> None:
    """Run teardown after a partial setup failure."""
    events: list[str] = []

    @benchmark.subsystem("tests.runner.setup-failure", warmup_samples=0, measured_samples=1)
    class Stateful:
        def setup(self) -> None:
            events.append("setup")
            raise RuntimeError("partial setup")

        def run(self) -> None:
            events.append("run")

        def teardown(self) -> None:
            events.append("teardown")

    result = asyncio.run(run_definition(Stateful.__benchmark_definition__))
    assert not result.valid
    assert events == ["setup", "teardown"]
    assert "partial setup" in result.errors[0]


def test_cancellation_during_measurement_still_tears_down() -> None:
    """Run teardown when measurement is canceled."""
    events: list[str] = []

    @benchmark.subsystem("tests.runner.canceled", warmup_samples=0, measured_samples=1)
    class Stateful:
        def setup(self) -> None:
            events.append("setup")

        async def run(self) -> None:
            events.append("run")
            raise asyncio.CancelledError

        def teardown(self) -> None:
            events.append("teardown")

    with pytest.raises(asyncio.CancelledError):
        asyncio.run(run_definition(Stateful.__benchmark_definition__))

    assert events == ["setup", "run", "teardown"]


def test_async_lifecycle_uses_one_event_loop() -> None:
    """Use one event loop throughout an asynchronous lifecycle."""
    loops: list[asyncio.AbstractEventLoop] = []

    @benchmark.workflow("tests.runner.async", warmup_frames=1, measured_frames=2)
    class AsyncStateful:
        async def setup(self) -> None:
            loops.append(asyncio.get_running_loop())

        async def run(self) -> None:
            loops.append(asyncio.get_running_loop())

        async def validate(self) -> bool:
            loops.append(asyncio.get_running_loop())
            return True

        async def teardown(self) -> None:
            loops.append(asyncio.get_running_loop())

    result = asyncio.run(run_definition(AsyncStateful.__benchmark_definition__))
    assert result.valid
    assert len(loops) == 6
    assert len({id(loop) for loop in loops}) == 1


def test_warmup_regions_are_retained_without_affecting_measured_statistics(monkeypatch: pytest.MonkeyPatch) -> None:
    """Keep warmup timings separate from measured regions and custom metrics.

    Args:
        monkeypatch: Deterministic region and workload clock modifier.

    """
    value = 0
    clock_ns = 0
    monkeypatch.setattr(runner.time, "perf_counter_ns", lambda: clock_ns)

    @benchmark.workflow("tests.runner.regions", warmup_frames=1, measured_frames=2)
    def frame() -> None:
        nonlocal value, clock_ns
        value += 1
        with benchmark.measure("step"):
            with benchmark.measure("readback"):
                clock_ns += 9_000_000 if value == 1 else 1_000_000
        benchmark.record("height", float("nan") if value == 1 else value, "m")

    result = asyncio.run(run_definition(frame.__benchmark_definition__))
    document = result_document(result)
    assert result.valid
    assert [sample["value"] for sample in document["metrics"]["height"]["samples"]] == [2.0, 3.0]
    assert document["sampling"]["completed_samples"] == 2
    assert document["metrics"]["duration_ms"]["statistics"]["mean"] == 1.0
    for name in ("step", "step/readback"):
        region = document["regions"][name]
        assert [(sample["phase"], sample["sample"]) for sample in region["samples"]] == [
            ("warmup", 0),
            ("measurement", 0),
            ("measurement", 1),
        ]
        assert [sample["total_ms"] for sample in region["samples"]] == [9.0, 1.0, 1.0]
        assert region["statistics"]["total_ms"]["count"] == 2
        assert region["statistics"]["total_ms"]["mean"] == 1.0


def test_operation_batch_averages_repeated_custom_metrics(monkeypatch: pytest.MonkeyPatch) -> None:
    """Average repeated custom metrics over an operation batch.

    Args:
        monkeypatch: Temporary calibration modifier.

    """
    invocation = 0

    async def batch_three(*args: object, **kwargs: object) -> int:
        del args, kwargs
        await asyncio.sleep(0)
        return 3

    monkeypatch.setattr(runner, "_calibrate_batch_size", batch_three)

    @benchmark.operation("tests.runner.batched-record", warmup_samples=0, measured_samples=1)
    def work() -> None:
        nonlocal invocation
        invocation += 1
        benchmark.record("invocation", invocation, "count")

    result = asyncio.run(run_definition(work.__benchmark_definition__))

    assert result.valid
    assert result.samples[0].batch_size == 3
    assert result.samples[0].metrics["invocation"] == 2.0


def test_process_and_simulation_profiles_have_concrete_samples() -> None:
    """Collect concrete process and simulated-time samples."""

    @benchmark.subsystem(
        "tests.runner.profiles",
        warmup_samples=0,
        measured_samples=2,
        metrics=("process", "simulation"),
        simulated_time="dt",
    )
    def step(dt: float = 0.1) -> None:
        pass

    result = asyncio.run(run_definition(step.__benchmark_definition__))
    document = result_document(result)
    assert result.valid
    assert len(document["metrics"]["process_rss_mib"]["samples"]) == 2
    assert [sample["value"] for sample in document["metrics"]["simulated_time_s"]["samples"]] == [0.1, 0.1]


def test_effective_simulated_time_is_validated_before_construction() -> None:
    """Validate effective simulated time before constructing benchmark state."""
    events: list[str] = []

    @benchmark.subsystem(
        "tests.runner.invalid-effective-simulated-time",
        warmup_samples=0,
        measured_samples=1,
        metrics=("simulation",),
        simulated_time="dt",
    )
    class Stateful:
        def __init__(self, dt: float = 0.1) -> None:
            events.append("construct")
            self.dt = dt

        def run(self) -> None:
            pass

    with pytest.raises(ValueError, match="finite and non-negative"):
        asyncio.run(run_definition(Stateful.__benchmark_definition__, {"dt": -0.1}))

    assert events == []


def test_unavailable_requested_gpu_metrics_are_invalid_and_teardown_runs(monkeypatch: pytest.MonkeyPatch) -> None:
    """Invalidate unavailable requested GPU metrics and still run teardown.

    Args:
        monkeypatch: Temporary GPU-monitor modifier.

    """
    events: list[str] = []

    @benchmark.subsystem("tests.runner.gpu-unavailable", warmup_samples=0, measured_samples=1, metrics=("gpu",))
    class Stateful:
        def setup(self) -> None:
            events.append("setup")

        def run(self) -> None:
            events.append("run")

        def teardown(self) -> None:
            events.append("teardown")

    def unavailable_native() -> None:
        raise RuntimeError("Native GPU metrics unavailable")

    from isaacsim.performance.benchmarking.impl import collector

    monkeypatch.setattr(collector, "_load_ovperf", unavailable_native)

    result = asyncio.run(run_definition(Stateful.__benchmark_definition__))

    assert not result.valid
    assert events == ["setup", "teardown"]
    assert result.errors == ["measurement: RuntimeError: Native GPU metrics unavailable"]


def test_native_collector_loads_before_setup(monkeypatch: pytest.MonkeyPatch) -> None:
    """Load the native collector, without initializing it, before construction and leave failures to startup.

    Args:
        monkeypatch: Temporary collector-loader override.

    """
    events: list[str] = []

    @benchmark.subsystem("tests.runner.collector-preload", warmup_samples=0, measured_samples=1)
    class Stateful:
        def __init__(self) -> None:
            events.append("construct")

        def setup(self) -> None:
            events.append("setup")

        def run(self) -> None:
            events.append("run")

        def teardown(self) -> None:
            events.append("teardown")

    class Native:
        SUPPORTED = False

        @staticmethod
        def get_version() -> tuple[int, int, int]:
            events.append("load")
            return (0, 0, 0)

        def __getattr__(self, name: str) -> None:
            # Initialization, collection or any other native call before startup would be recorded here.
            events.append(name)

    from isaacsim.performance.benchmarking.impl import collector

    monkeypatch.setattr(collector, "_load_ovperf", Native)
    result = asyncio.run(run_definition(Stateful.__benchmark_definition__))
    assert events == ["load", "construct", "setup", "teardown"]
    assert result.errors == [
        "measurement: RuntimeError: ovperf-collector native snapshots are unavailable on this host"
    ]

    events.clear()

    def unavailable() -> None:
        raise ImportError("no collector")

    monkeypatch.setattr(collector, "_load_ovperf", unavailable)
    result = asyncio.run(run_definition(Stateful.__benchmark_definition__))
    assert events == ["construct", "setup", "teardown"]
    assert result.errors == ["measurement: RuntimeError: The ovperf backend requires ovperf-collector"]


def test_validation_false_and_measurement_failure_are_invalid() -> None:
    """Mark false validation and measurement failures as invalid results."""

    @benchmark.subsystem("tests.runner.invalid", warmup_samples=0, measured_samples=1)
    class Invalid:
        def run(self) -> None:
            pass

        def validate(self) -> bool:
            return False

    result = asyncio.run(run_definition(Invalid.__benchmark_definition__))
    assert not result.valid
    assert result.validation == {"performed": True, "passed": False}
    assert result.errors == ["validation: validate() returned False"]


@pytest.mark.parametrize(
    ("operation_ns", "maximum_batch"),
    (
        # Doubling stops at the first batch that takes the minimum time: 4 x 12.5 ms = 50 ms.
        (12_500_000, 1 << 20),
        # The batch limit stops it first: 4 x 6.25 ms = 25 ms, and only a batch of 8 would take 50 ms, so the case
        # stays bounded even if the limit is not enforced.
        (6_250_000, 4),
    ),
)
def test_operation_calibration_doubles_the_batch_until_it_is_long_enough(
    monkeypatch: pytest.MonkeyPatch, operation_ns: int, maximum_batch: int
) -> None:
    """Calibrate an operation batch on a simulated clock, stopping on elapsed time or on the batch limit.

    The limit is patched because the real one, 2**20 operations, would make the limit case run that many calls.

    Args:
        monkeypatch: Temporary batch limit modifier.
        operation_ns: Simulated duration of one operation.
        maximum_batch: Largest batch the calibration may choose.

    """
    monkeypatch.setattr(runner, "_MAXIMUM_OPERATION_BATCH_SIZE", maximum_batch)
    now = 0
    batches: list[int] = []

    def clock_ns() -> int:
        return now

    @benchmark.operation("tests.runner.calibration", warmup_samples=0, measured_samples=1)
    class Work:
        def prepare_sample(self) -> None:
            batches.append(0)

        def run(self) -> None:
            nonlocal now
            now += operation_ns
            batches[-1] += 1

    result = asyncio.run(run_definition(Work.__benchmark_definition__, clock_ns=clock_ns))

    assert result.valid, result.errors
    # Calibration tries batches of 1, 2 and 4; the measured sample then runs the chosen batch.
    assert batches == [1, 2, 4, 4]
    assert result.samples[0].batch_size == 4


_JSON_TYPES = {"object": dict, "array": list, "string": str, "boolean": bool}


def _schema_violations(value: Any, schema: dict[str, Any], path: str = "$") -> list[str]:
    """List where a value breaks the JSON Schema keywords the result schema uses.

    Args:
        value: Decoded JSON value.
        schema: Schema of the value, using only const, type, minLength, required, properties, additionalProperties
            and items.
        path: Location of the value, for the messages.

    Returns:
        One message per violation.

    """
    unknown = set(schema) - {
        "$schema",
        "$id",
        "title",
        "const",
        "type",
        "minLength",
        "required",
        "properties",
        "additionalProperties",
        "items",
    }
    assert not unknown, f"{path}: the schema uses keywords this check does not implement: {sorted(unknown)}"
    if "const" in schema and value != schema["const"]:
        return [f"{path}: {value!r} is not {schema['const']!r}"]
    if "type" in schema:
        assert schema["type"] in _JSON_TYPES, f"{path}: this check does not implement the type {schema['type']!r}"
    if "type" in schema and not isinstance(value, _JSON_TYPES[schema["type"]]):
        return [f"{path}: {type(value).__name__} is not {schema['type']}"]
    violations = []
    if isinstance(value, str) and len(value) < schema.get("minLength", 0):
        violations.append(f"{path}: shorter than {schema['minLength']}")
    if isinstance(value, dict):
        violations += [f"{path}: missing {key!r}" for key in schema.get("required", ()) if key not in value]
        properties = schema.get("properties", {})
        if schema.get("additionalProperties", True) is False:
            violations += [f"{path}: unexpected {key!r}" for key in value if key not in properties]
        for key, child in properties.items():
            if key in value:
                violations += _schema_violations(value[key], child, f"{path}.{key}")
    if isinstance(value, list) and "items" in schema:
        for index, item in enumerate(value):
            violations += _schema_violations(item, schema["items"], f"{path}[{index}]")
    return violations


@pytest.mark.parametrize("valid", (True, False))
def test_result_documents_match_the_packaged_result_schema(valid: bool) -> None:
    """Validate valid and failed result documents against the schema the package ships.

    Args:
        valid: Whether the benchmark validates its result.

    """
    schema_file = files("isaacsim.performance.benchmarking") / "impl" / "schemas" / "result-v3.schema.json"
    schema = json.loads(schema_file.read_text(encoding="utf-8"))

    @benchmark.subsystem("tests.runner.schema", warmup_samples=0, measured_samples=2, metrics=("process",))
    class Work:
        def run(self) -> None:
            with benchmark.measure("update"):
                benchmark.record("items", 1, "count")

        def validate(self) -> bool:
            return valid

    # Serialize as the result writer does, which refuses non-finite numbers.
    document = json.loads(
        json.dumps(result_document(asyncio.run(run_definition(Work.__benchmark_definition__))), allow_nan=False)
    )

    assert document["status"]["valid"] is valid
    assert _schema_violations(document, schema) == []


def test_construction_failure_is_reported_without_running() -> None:
    """Report a benchmark class whose constructor raises as an invalid result, with the environment collected."""
    events: list[str] = []

    @benchmark.subsystem("tests.runner.construct", warmup_samples=0, measured_samples=1)
    class Unconstructible:
        def __init__(self) -> None:
            raise RuntimeError("no state")

        def setup(self) -> None:
            events.append("setup")

        def run(self) -> None:
            events.append("run")

    result = asyncio.run(run_definition(Unconstructible.__benchmark_definition__))

    assert not result.valid
    assert result.errors == ["construct: RuntimeError: no state"]
    assert result.environment
    assert events == []


def test_runner_reports_invalid_recordings_validation_and_teardown_failures() -> None:
    """Make the run invalid, with one error per failing phase, for each failure the runner checks."""
    sample = 0

    @benchmark.subsystem("tests.runner.unit-change", warmup_samples=0, measured_samples=2)
    def unit_change() -> None:
        nonlocal sample
        benchmark.record("items", 1, "count" if sample == 0 else "items")
        sample += 1

    @benchmark.subsystem("tests.runner.reserved", warmup_samples=0, measured_samples=1)
    def reserved() -> None:
        benchmark.record("duration_ms", 1, "ms")

    @benchmark.subsystem("tests.runner.non-bool-validation", warmup_samples=0, measured_samples=1)
    class NonBoolValidation:
        def run(self) -> None:
            pass

        def validate(self) -> int:
            return 1

    @benchmark.subsystem("tests.runner.teardown", warmup_samples=0, measured_samples=1)
    class FailingTeardown:
        def run(self) -> None:
            pass

        def teardown(self) -> None:
            raise RuntimeError("cannot release")

    expected = {
        unit_change: "measurement: ValueError: Benchmark metric 'items' changed units from 'count' to 'items'",
        reserved: "measurement: ValueError: Benchmark metric 'duration_ms' is reserved by the runner",
        NonBoolValidation: "validation: TypeError: validate() must return bool",
        FailingTeardown: "teardown: RuntimeError: cannot release",
    }
    for target, error in expected.items():
        result = asyncio.run(run_definition(target.__benchmark_definition__))
        assert not result.valid, target
        assert result.errors == [error]
