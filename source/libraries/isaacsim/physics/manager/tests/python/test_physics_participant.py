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

"""Test the PhysicsParticipant from Python, driven by an isaacsim.simulation simulation."""

from __future__ import annotations

import gc
import sys
import threading
import time
import weakref
from collections.abc import Callable, Iterator
from contextlib import ExitStack, closing, contextmanager

import isaacsim.simulation as runtime
import isaacsim_test
import numpy as np
import ovstage
import pytest
import warp as wp
from isaacsim.client.prims import Prim
from isaacsim.client.prims.physics import RigidBody
from isaacsim.common.interfaces import IParticipant, IViewParticipant, RationalRate
from isaacsim.context.local import LocalContext, StatusError, make_local_context
from isaacsim.context.physics import PhysicsContext
from isaacsim.context.remote import make_remote_context
from isaacsim.context.usd import Backend, make_usd_context
from isaacsim.physics.manager import EntityView, PhysicsConfig, PhysicsManager, PhysicsParticipant, make_physics
from isaacsim.physics.registration import (
    EngineConfig,
    ImplementationKind,
    SimulationBackend,
    TensorSpecification,
    get_registry,
    register_simulation,
    unregister_simulation,
)
from isaacsim.server.simulation import SimulationServer, SimulationServerConfig
from isaacsim.transport.grpc import GrpcConnection, GrpcConnectionConfig, GrpcListener, GrpcListenerConfig
from isaacsim.usd.ovstage import register_population, unregister_population
from isaacsim_test import SIMULATION_STAGE_HEADER

CUBE = SIMULATION_STAGE_HEADER + """def PhysicsScene "physicsScene"
{
    float physics:gravityMagnitude = 0
}
def Cube "Cube" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
{
    float physics:mass = 2
}
"""


@pytest.mark.usefixtures("physx_backend")
def test_make_physics_returns_a_participant_with_an_exact_rate() -> None:
    """Verify the participant is attachable and keeps a rational rate in lowest terms."""
    config = PhysicsConfig()
    assert config.engine == "physx"
    assert (config.rate.numerator, config.rate.denominator) == (60, 1)
    config.rate = RationalRate(120000, 2002)
    physics = make_physics(config)
    assert isinstance(physics, PhysicsParticipant)
    assert isinstance(physics, IParticipant)
    # PhysicsParticipant runs only through its native OVStage path, not through a view.
    assert not isinstance(physics, IViewParticipant)
    rate = physics.get_rate()
    assert (rate.numerator, rate.denominator) == (60000, 1001)


@pytest.mark.usefixtures("physx_backend")
def test_physics_config_can_clear_backend_settings() -> None:
    """Restore registered-engine selection after assigning an optional backend configuration."""
    config = PhysicsConfig()
    assert config.engine_config is None
    settings = EngineConfig()
    config.engine_config = settings
    assert config.engine_config is settings
    config.engine_config = None
    assert config.engine_config is None
    assert isinstance(make_physics(config), PhysicsParticipant)


@pytest.mark.parametrize("model", ["CPU", "cuda", "", " cpu"])
def test_invalid_hierarchy_model_preserves_the_configured_value(model: str) -> None:
    """Reject unknown hierarchy names without changing the configuration.

    Args:
        model: Unsupported hierarchy computation model name.
    """
    config = PhysicsConfig()
    assert config.hierarchy_computation_model == "auto"
    config.hierarchy_computation_model = "cpu"
    with pytest.raises(ValueError):
        config.hierarchy_computation_model = model
    assert config.hierarchy_computation_model == "cpu"


@pytest.fixture
def engine_populations() -> Iterator[Callable[[str], None]]:
    """Register an empty population description for test engines, as an engine that reads only rendering data does.

    A simulation fails to start an engine that registered no population on a stage imported from USD.

    Yields:
        Function that registers the population of an engine name until the test ends.

    """
    names = []

    def register(name: str) -> None:
        register_population(name, ovstage.population.Desc())
        names.append(name)

    try:
        yield register
    finally:
        for name in names:
            unregister_population(name)


@pytest.mark.parametrize("configured", [False, True])
@pytest.mark.parametrize("behavior", ["supported", "unsupported", "failure"])
@pytest.mark.parametrize("model", ["auto", "cpu", "gpu"])
def test_hierarchy_configuration_reaches_python_execution_before_initialization(
    configured: bool, behavior: str, model: str, engine_populations: Callable[[str], None]
) -> None:
    """Pass a participant's captured choice once and preserve unsupported or failed setup.

    Args:
        configured: Whether an EngineConfig creates the execution instead of a registered factory.
        behavior: Whether the callback accepts, omits, or rejects hierarchy configuration.
        model: Requested hierarchy computation model.
        engine_populations: Registers the test engine's population.
    """
    calls = []

    class Execution:
        def set_hierarchy_computation_model(self, selected: str) -> None:
            calls.append(("hierarchy", selected))
            if behavior == "failure":
                raise RuntimeError("Hierarchy configuration failed")

        def initialize(self, handle: int, stage_id: int, input_ordinal: int, output_ordinal: int) -> None:
            calls.append(("initialize",))

        def execute(self, time: int, elapsed: int, input_ordinal: int, output_ordinal: int) -> bool:
            calls.append(("execute",))
            return False

        def close(self) -> None:
            calls.append(("close",))

    if behavior == "unsupported":
        delattr(Execution, "set_hierarchy_computation_model")

    class Config(EngineConfig):
        def create_execution(self, engine: str) -> Execution:
            assert engine == "hierarchy-config-test"
            return Execution()

    simulation_id = None
    if not configured:
        registration = SimulationBackend()
        registration.execution_factory = Execution
        simulation_id = register_simulation(registration, "hierarchy-config-test")
    engine_populations("hierarchy-config-test")
    stage = None
    try:
        stage = make_usd_context(Backend.OVSTAGE)
        stage.create_from_string(CUBE)
        config = PhysicsConfig()
        config.engine = "hierarchy-config-test"
        config.hierarchy_computation_model = model
        if configured:
            config.engine_config = Config()
        expected_error = None
        if behavior == "failure":
            expected_error = runtime.StatusCode.INTERNAL_ERROR
        elif behavior == "unsupported" and model != "auto":
            expected_error = runtime.StatusCode.NOT_SUPPORTED
        with closing(make_physics(config)) as physics:
            # The participant owns a copy, so later edits to the source configuration cannot change its request.
            config.hierarchy_computation_model = "gpu" if model == "cpu" else "cpu"
            with runtime.make_simulation(stage.stage_id) as simulation:
                simulation.create()
                simulation.attach_participant("physics", physics, position=1)
                if expected_error is not None:
                    with pytest.raises(runtime.StatusError) as raised:
                        simulation.step(1)
                    assert raised.value.code == expected_error
                    if behavior == "failure":
                        assert "RuntimeError: Hierarchy configuration failed" in str(raised.value)
                else:
                    simulation.step(1)
                    simulation.stop()
        hierarchy_calls = [call for call in calls if call[0] == "hierarchy"]
        assert hierarchy_calls == ([] if behavior == "unsupported" else [("hierarchy", model)])
        assert calls.count(("close",)) == 1
        if expected_error is not None:
            assert ("initialize",) not in calls and ("execute",) not in calls
        else:
            expected_prefix = [] if behavior == "unsupported" else [("hierarchy", model)]
            assert calls[: len(expected_prefix) + 1] == [*expected_prefix, ("initialize",)]
            assert ("execute",) in calls
    finally:
        if simulation_id is not None:
            unregister_simulation(simulation_id)
        if stage is not None:
            stage.close()


@pytest.mark.parametrize("behavior", ["supported", "unsupported", "failure"])
@pytest.mark.parametrize("enabled", [True, False])
def test_transform_publication_reaches_python_execution_before_initialization(
    behavior: str, enabled: bool, engine_populations: Callable[[str], None]
) -> None:
    """Pass a participant's captured publication choice once and reject disabling it when unsupported.

    Args:
        behavior: Whether the callback accepts, omits, or rejects the publication choice.
        enabled: Requested transform publication.
        engine_populations: Registers the test engine's population.
    """
    calls = []

    class Execution:
        def set_publish_transforms(self, selected: bool) -> None:
            calls.append(("publish", selected))
            if behavior == "failure":
                raise RuntimeError("Publication configuration failed")

        def initialize(self, handle: int, stage_id: int, input_ordinal: int, output_ordinal: int) -> None:
            calls.append(("initialize",))

        def execute(self, time: int, elapsed: int, input_ordinal: int, output_ordinal: int) -> bool:
            calls.append(("execute",))
            return False

        def close(self) -> None:
            calls.append(("close",))

    if behavior == "unsupported":
        delattr(Execution, "set_publish_transforms")

    registration = SimulationBackend()
    registration.execution_factory = Execution
    simulation_id = register_simulation(registration, "publication-config-test")
    engine_populations("publication-config-test")
    stage = None
    try:
        stage = make_usd_context(Backend.OVSTAGE)
        stage.create_from_string(CUBE)
        config = PhysicsConfig()
        assert config.publish_transforms is True
        config.engine = "publication-config-test"
        config.publish_transforms = enabled
        expected_error = None
        if behavior == "failure":
            expected_error = runtime.StatusCode.INTERNAL_ERROR
        elif behavior == "unsupported" and not enabled:
            expected_error = runtime.StatusCode.NOT_SUPPORTED
        with closing(make_physics(config)) as physics:
            # The participant owns a copy, so later edits to the source configuration cannot change its request.
            config.publish_transforms = not enabled
            with runtime.make_simulation(stage.stage_id) as simulation:
                simulation.create()
                simulation.attach_participant("physics", physics, position=1)
                if expected_error is not None:
                    with pytest.raises(runtime.StatusError) as raised:
                        simulation.step(1)
                    assert raised.value.code == expected_error
                    if behavior == "failure":
                        assert "RuntimeError: Publication configuration failed" in str(raised.value)
                else:
                    simulation.step(1)
                    simulation.stop()
        assert [call for call in calls if call[0] == "publish"] == (
            [] if behavior == "unsupported" else [("publish", enabled)]
        )
        assert calls.count(("close",)) == 1
        if expected_error is not None:
            assert ("initialize",) not in calls and ("execute",) not in calls
        else:
            assert ("initialize",) in calls and ("execute",) in calls
    finally:
        unregister_simulation(simulation_id)
        if stage is not None:
            stage.close()


@pytest.mark.parametrize(
    "report, expected, unraisable",
    [
        (False, False, None),
        (True, True, None),
        (None, True, TypeError),
        (1, True, TypeError),
        (RuntimeError, True, RuntimeError),
    ],
    ids=["false", "true", "none", "int", "exception"],
)
def test_python_execution_reports_output_written_without_range_history(
    report: object,
    expected: bool,
    unraisable: type[BaseException] | None,
    engine_populations: Callable[[str], None],
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Ask a Python execution about range history after every activation that may publish; anything but False is true.

    Args:
        report: What the execution's report returns, or the exception type it raises.
        expected: The participant's report after the execution's latest output.
        unraisable: The error a malformed or raising report sends to the unraisable hook, if any.
        engine_populations: Registers the test engine's population.
        monkeypatch: Captures the unraisable hook.
    """
    calls = []
    hooked = []
    monkeypatch.setattr(sys, "unraisablehook", lambda raised: hooked.append((raised.exc_type, raised.object)))

    class Execution:
        def initialize(self, handle: int, stage_id: int, input_ordinal: int, output_ordinal: int) -> None:
            pass

        def execute(self, time: int, elapsed: int, input_ordinal: int, output_ordinal: int) -> bool:
            # Only activations that advance physics write output; every activation that may publish is reported on.
            calls.append(("execute", elapsed > 0))
            return elapsed > 0

        def last_output_wrote_without_range_history(self) -> object:
            calls.append(("report",))
            if isinstance(report, type):
                raise report("Report failed")
            return report

        def close(self) -> None:
            pass

    registration = SimulationBackend()
    registration.execution_factory = Execution
    simulation_id = register_simulation(registration, "range-history-report-test")
    engine_populations("range-history-report-test")
    stage = None
    try:
        stage = make_usd_context(Backend.OVSTAGE)
        stage.create_from_string(CUBE)
        config = PhysicsConfig()
        config.engine = "range-history-report-test"
        with closing(make_physics(config)) as physics:
            with runtime.make_simulation(stage.stage_id) as simulation:
                simulation.create()
                simulation.attach_participant("physics", physics, position=1)
                simulation.step(1)
                simulation.step(50_000_000)
                simulation.stop()
            # The first activation has zero elapsed time and writes nothing; each later one writes. Each is reported
            # on, also the one that returned False, which may still have written.
            activations = len(calls) // 2
            assert activations >= 2, calls
            expected_calls = [("execute", False), ("report",)] + [("execute", True), ("report",)] * (activations - 1)
            assert calls == expected_calls, calls
            # Asking the participant queries the execution's report once more.
            queried = len(calls)
            assert physics.last_output_wrote_without_range_history() is expected
            assert calls[queried:] == [("report",)], calls
        # Every malformed or raising report reaches the hook once.
        hook = [] if unraisable is None else [(unraisable, "last_output_wrote_without_range_history")]
        assert hooked == hook * calls.count(("report",)), hooked
    finally:
        unregister_simulation(simulation_id)
        if stage is not None:
            stage.close()


@pytest.mark.parametrize(
    "report, expected, unraisable",
    [
        (None, "existing_values", None),
        ("existing_values", "existing_values", None),
        ("structure", "structure", None),
        ("none", "none", None),
        ("continued_transform_journal", "continued_transform_journal", None),
        ("world_state_only", "structure", ValueError),
        ("Structure", "structure", ValueError),
        ("continued_transform_journal\0junk", "structure", ValueError),
        ("\ud800", "structure", UnicodeEncodeError),
        (1, "structure", TypeError),
        (RuntimeError, "structure", RuntimeError),
    ],
    ids=[
        "missing",
        "existing_values",
        "structure",
        "none",
        "continued_transform_journal",
        "world_state_only",
        "wrong_case",
        "embedded_nul",
        "unpaired_surrogate",
        "int",
        "exception",
    ],
)
def test_python_execution_reports_what_its_output_wrote(
    report: object,
    expected: str,
    unraisable: type[BaseException] | None,
    engine_populations: Callable[[str], None],
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Read a Python execution's report of each output; a missing report is existing values, a malformed one structure.

    Args:
        report: What the execution's report returns, the exception type it raises, or None for no report method.
        expected: The participant's report after the execution's latest output.
        unraisable: The error a malformed or raising report sends to the unraisable hook, if any.
        engine_populations: Registers the test engine's population.
        monkeypatch: Captures the unraisable hook.
    """
    calls: list[tuple[object, ...]] = []
    hooked: list[tuple[object, ...]] = []
    monkeypatch.setattr(sys, "unraisablehook", lambda raised: hooked.append((raised.exc_type, raised.object)))

    class Execution:
        def initialize(self, handle: int, stage_id: int, input_ordinal: int, output_ordinal: int) -> None:
            pass

        def execute(self, time: int, elapsed: int, input_ordinal: int, output_ordinal: int) -> bool:
            # Only activations that advance physics write output; every activation that may publish is reported on.
            calls.append(("execute", elapsed > 0))
            return elapsed > 0

        def close(self) -> None:
            pass

    class ReportingExecution(Execution):
        def __init__(self) -> None:
            self._report = report

        def last_output_writes(self) -> object:
            calls.append(("report",))
            # After close() the state is gone and asking would raise AttributeError.
            if isinstance(self._report, type):
                raise self._report("Report failed")
            return self._report

        def close(self) -> None:
            del self._report

    registration = SimulationBackend()
    registration.execution_factory = Execution if report is None else ReportingExecution
    simulation_id = register_simulation(registration, "output-writes-report-test")
    engine_populations("output-writes-report-test")
    stage = None
    try:
        stage = make_usd_context(Backend.OVSTAGE)
        stage.create_from_string(CUBE)
        config = PhysicsConfig()
        config.engine = "output-writes-report-test"
        with closing(make_physics(config)) as physics:
            with runtime.make_simulation(stage.stage_id) as simulation:
                simulation.create()
                simulation.attach_participant("physics", physics, position=1)
                simulation.step(1)
                simulation.step(50_000_000)
                simulation.stop()
            # The first activation has zero elapsed time and writes nothing; each later one writes. When the execution
            # has a report, each is reported on, also the one that returned False, which may still have written.
            outputs = calls.count(("execute", True))
            assert outputs >= 1, calls
            reported: list[tuple[object, ...]] = [] if report is None else [("report",)]
            assert calls == [("execute", False), *reported] + [("execute", True), *reported] * outputs, calls
            # The participant returns the report the simulation collected, without asking the execution again.
            queried = len(calls)
            assert physics.last_output_writes() == expected
            assert calls[queried:] == [], calls
        # The collected report survives the execution's close(), which drops the state the report reads.
        assert physics.last_output_writes() == expected
        assert calls[queried:] == [], calls
        # Every malformed or raising report reaches the hook once, during the run.
        hook = [] if unraisable is None else [(unraisable, "last_output_writes")]
        assert hooked == hook * calls.count(("report",)), hooked
    finally:
        unregister_simulation(simulation_id)
        if stage is not None:
            stage.close()


def test_a_joined_simulation_collects_what_physics_wrote(engine_populations: Callable[[str], None]) -> None:
    """Collect a Python execution's report in a process that joined a simulation hosted elsewhere, as a host does.

    Args:
        engine_populations: Registers the test engine's population.
    """
    reports: list[str] = []

    class Execution:
        def initialize(self, handle: int, stage_id: int, input_ordinal: int, output_ordinal: int) -> None:
            pass

        def execute(self, time: int, elapsed: int, input_ordinal: int, output_ordinal: int) -> bool:
            return True

        def last_output_writes(self) -> str:
            reports.append("structure")
            return "structure"

        def close(self) -> None:
            pass

    registration = SimulationBackend()
    registration.execution_factory = Execution
    simulation_id = register_simulation(registration, "joined-output-writes-test")
    engine_populations("joined-output-writes-test")
    with ExitStack() as cleanup:
        cleanup.callback(unregister_simulation, simulation_id)
        host_stage = make_usd_context(Backend.OVSTAGE)
        host_stage.create_from_string(CUBE)
        cleanup.callback(host_stage.close)
        # The server serves the host's run through the host's context over its stage, closed after the host.
        hosted = make_local_context(host_stage.stage_id, Backend.OVSTAGE)
        cleanup.callback(hosted.close)
        host = cleanup.enter_context(runtime.make_simulation(host_stage.stage_id))
        host.create()
        # The host serves the physics slot to the joined process, which runs the engine on its own stage.
        host.attach_participant("physics", position=1, initialization=True)
        listener = GrpcListener.create(GrpcListenerConfig("127.0.0.1:0"))
        server = SimulationServer.start(
            host,
            hosted,
            SimulationServerConfig("sim", [listener], bind_participant=host.endpoint_binder(RationalRate(60))),
        )
        cleanup.callback(server.shutdown)
        context = make_remote_context(
            GrpcConnection.create(GrpcConnectionConfig(f"127.0.0.1:{listener.port}")),
            "sim",
            poll_interval_ns=50_000_000,
        )
        cleanup.callback(context.close)
        context.create_from_string(CUBE)
        context.finalize()
        joined = context.simulation
        joined.create()
        config = PhysicsConfig()
        config.engine = "joined-output-writes-test"
        physics = cleanup.enter_context(closing(make_physics(config)))
        # Registered after physics, so it runs first: closing the joined simulation joins its worker before physics
        # closes, also when the test fails early.
        cleanup.callback(joined.close)
        assert physics.last_output_writes() == "none"
        joined.attach_participant("physics", physics, position=1)
        host.step(50_000_000)
        host.stop()
        joined.wait()
        joined.close()
        # The joined process asked after each activation, and the participant kept the latest report.
        assert reports, "the joined process never asked the execution what its output wrote"
        assert physics.last_output_writes() == "structure"


def test_an_execution_reporting_output_between_its_output_slots_fails_the_run(
    engine_populations: Callable[[str], None],
) -> None:
    """Fail physics whose execution reports output on a step that the output rate skips.

    Args:
        engine_populations: Registers the test engine's population.
    """
    output_ordinals = []

    class Execution:
        supports_output_rate = True

        def initialize(self, handle: int, stage_id: int, input_ordinal: int, output_ordinal: int) -> None:
            pass

        def execute(self, time: int, elapsed: int, input_ordinal: int, output_ordinal: int | None) -> bool:
            output_ordinals.append(output_ordinal)
            return True

        def close(self) -> None:
            pass

    registration = SimulationBackend()
    registration.execution_factory = Execution
    simulation_id = register_simulation(registration, "output-schedule-test")
    engine_populations("output-schedule-test")
    stage = None
    try:
        stage = make_usd_context(Backend.OVSTAGE)
        stage.create_from_string(CUBE)
        config = PhysicsConfig()
        config.engine = "output-schedule-test"
        with closing(make_physics(config)) as physics:
            with runtime.make_simulation(stage.stage_id) as simulation:
                simulation.create()
                # Physics steps at 60 Hz, so every second step falls between 30 Hz outputs.
                simulation.attach_participant("physics", physics, position=1, output_rate=RationalRate(30))
                with pytest.raises(runtime.StatusError, match="outside its output schedule"):
                    simulation.step(50_000_000)
        assert output_ordinals[0] is not None
        assert output_ordinals[1] is None
    finally:
        unregister_simulation(simulation_id)
        if stage is not None:
            stage.close()


def test_an_output_rate_on_an_execution_without_support_is_rejected(
    engine_populations: Callable[[str], None],
) -> None:
    """Reject an output rate for physics whose execution does not declare support for one.

    Args:
        engine_populations: Registers the test engine's population.
    """

    class Execution:
        def initialize(self, handle: int, stage_id: int, input_ordinal: int, output_ordinal: int) -> None:
            pass

        def execute(self, time: int, elapsed: int, input_ordinal: int, output_ordinal: int | None) -> bool:
            return True

        def close(self) -> None:
            pass

    registration = SimulationBackend()
    registration.execution_factory = Execution
    simulation_id = register_simulation(registration, "output-rate-unsupported-test")
    engine_populations("output-rate-unsupported-test")
    stage = None
    try:
        stage = make_usd_context(Backend.OVSTAGE)
        stage.create_from_string(CUBE)
        config = PhysicsConfig()
        config.engine = "output-rate-unsupported-test"
        with closing(make_physics(config)) as physics:
            with runtime.make_simulation(stage.stage_id) as simulation:
                simulation.create()
                with pytest.raises(runtime.StatusError) as raised:
                    simulation.attach_participant("physics", physics, position=1, output_rate=RationalRate(30))
                assert raised.value.code == runtime.StatusCode.NOT_SUPPORTED
                # Without an output rate, the same physics attaches.
                simulation.attach_participant("physics", physics, position=1)
    finally:
        unregister_simulation(simulation_id)
        if stage is not None:
            stage.close()


def test_make_physics_reports_status_errors() -> None:
    """Verify an unknown engine raises StatusError with NOT_FOUND."""
    config = PhysicsConfig()
    config.engine = "not-a-loaded-engine"
    with pytest.raises(runtime.StatusError) as raised:
        make_physics(config)
    assert raised.value.code == runtime.StatusCode.NOT_FOUND


_EXECUTION_FAILURES = {
    "factory": "RuntimeError: Execution factory failed",
    "factory_attribute": "AttributeError: Execution factory attribute failed",
    "bad_string": "Python physics execution failed",
    "initialize": "RuntimeError: Execution initialization failed",
    "execute": "RuntimeError: Execution step failed",
    "non_bool": "execute\\(\\) must return bool, got NoneType",
    "close": "RuntimeError: Execution close failed",
    "missing_initialize": "has no attribute 'initialize'",
    "missing_execute": "has no attribute 'execute'",
    "missing_close": "has no attribute 'close'",
    "not_callable": "attribute 'close' is not callable",
}
# Failures after the host constructed an execution, which then owes close().
_FAILURES_THAT_CLOSE = {"initialize", "execute", "non_bool", "close"}


@pytest.mark.parametrize("failure", [None, *_EXECUTION_FAILURES])
@pytest.mark.parametrize("configured", [False, True])
def test_python_engine_execution_lifetime_and_failures(
    failure: str | None, configured: bool, engine_populations: Callable[[str], None]
) -> None:
    """Drive Python execution callbacks through the native host and preserve callback failures."""
    calls = []

    class Execution:
        def initialize(self, handle: int, stage_id: int, input_ordinal: int, output_ordinal: int) -> None:
            calls.append(("initialize", handle, stage_id, input_ordinal, output_ordinal))
            if failure == "initialize":
                raise RuntimeError("Execution initialization failed")

        def execute(self, time: int, elapsed: int, input_ordinal: int, output_ordinal: int) -> bool:
            calls.append(("execute", time, elapsed, input_ordinal, output_ordinal))
            if failure == "execute":
                raise RuntimeError("Execution step failed")
            if failure == "non_bool":
                return None
            return False

        def close(self) -> None:
            calls.append(("close",))
            if failure == "close":
                raise RuntimeError("Execution close failed")

    references = []

    def factory() -> Execution:
        if failure == "factory":
            raise RuntimeError("Execution factory failed")
        if failure == "factory_attribute":
            raise AttributeError("Execution factory attribute failed")
        if failure == "bad_string":

            class BadStringError(RuntimeError):
                def __str__(self) -> str:
                    raise RuntimeError("Exception formatting failed")

            raise BadStringError()
        execution = Execution()
        references.append(weakref.ref(execution))
        return execution

    class Config(EngineConfig):
        def create_execution(self, engine: str) -> Execution:
            assert engine == "python-participant-test"
            return factory()

    if failure and failure.startswith("missing_"):
        delattr(Execution, failure.removeprefix("missing_"))
    if failure == "not_callable":
        Execution.close = 5
    registration = SimulationBackend()
    registration.execution_factory = factory
    assert registration.execution_factory is factory
    simulation_id = register_simulation(registration, "python-participant-test")
    engine_populations("python-participant-test")
    usd_context = None
    try:
        created = make_usd_context(Backend.OVSTAGE)
        created.create_from_string(CUBE)
        # Close only a created stage so a creation failure is reported, not masked by close().
        usd_context = created
        config = PhysicsConfig()
        config.engine = "python-participant-test"
        if configured:
            config.engine_config = Config()

        def run() -> None:
            with runtime.make_simulation(usd_context.stage_id) as simulation:
                simulation.create()
                physics = make_physics(config)
                simulation.attach_participant("physics", physics, position=1)
                simulation.step(50_000_000)
                simulation.stop()

        if failure:
            with pytest.raises(runtime.StatusError, match=_EXECUTION_FAILURES[failure]):
                run()
        else:
            run()
            initialize = calls[0]
            assert initialize[0] == "initialize"
            assert initialize[1] > 0 and initialize[2] == usd_context.stage_id
            assert initialize[4] > initialize[3]
            activations = [call for call in calls if call[0] == "execute"]
            assert activations[0][1:3] == (0, 0)
            assert len(activations) == 4
            assert all(call[4] > call[3] for call in activations)
        if failure is None or failure in _FAILURES_THAT_CLOSE:
            assert any(call[0] == "close" for call in calls)
        if configured and failure in {"missing_initialize", "missing_execute"}:
            # The configuration handed over an execution the bridge rejected, so creation rolled it back.
            assert calls == [("close",)]
    finally:
        unregister_simulation(simulation_id)
        if usd_context is not None:
            usd_context.close()
    gc.collect()
    assert all(reference() is None for reference in references)


def test_engine_config_without_create_execution_reports_type_error() -> None:
    """A configuration subclass that does not implement create_execution fails with the documented TypeError."""

    class IncompleteConfig(EngineConfig):
        pass

    config = PhysicsConfig()
    config.engine = "incomplete-backend"
    config.engine_config = IncompleteConfig()
    with pytest.raises(runtime.StatusError, match="EngineConfig subclasses must implement create_execution") as raised:
        make_physics(config)
    assert raised.value.code == runtime.StatusCode.INTERNAL_ERROR


def test_invalid_output_rate_capability_closes_the_configured_execution() -> None:
    """Report an invalid capability and release the execution returned by the factory."""
    closed = []

    class Execution:
        supports_output_rate = "yes"

        def initialize(self, *args: object) -> None:
            pass

        def execute(self, *args: object) -> bool:
            return False

        def close(self) -> None:
            closed.append(True)

    class Config(EngineConfig):
        def create_execution(self, engine: str) -> Execution:
            return Execution()

    config = PhysicsConfig()
    config.engine_config = Config()
    with pytest.raises(runtime.StatusError, match="supports_output_rate must be a bool"):
        make_physics(config)
    assert closed == [True]


def test_failed_rollback_close_preserves_the_creation_error(monkeypatch: pytest.MonkeyPatch) -> None:
    """A close() failure while rolling back a rejected execution does not replace the creation error."""
    closes = []
    unraisable = []
    monkeypatch.setattr(sys, "unraisablehook", unraisable.append)

    class IncompleteExecution:
        def initialize(self, handle: int, stage_id: int, input_ordinal: int, output_ordinal: int) -> None:
            pass

        def close(self) -> None:
            closes.append(True)
            raise RuntimeError("Rollback close failed")

    class Config(EngineConfig):
        def create_execution(self, engine: str) -> IncompleteExecution:
            return IncompleteExecution()

    config = PhysicsConfig()
    config.engine = "rollback-backend"
    config.engine_config = Config()
    with pytest.raises(runtime.StatusError, match="has no attribute 'execute'"):
        make_physics(config)
    assert closes == [True]
    # The rollback failure is reported as unraisable instead of being lost.
    assert [str(report.exc_value) for report in unraisable] == ["Rollback close failed"]


def test_an_engine_without_a_population_cannot_start_on_an_imported_stage() -> None:
    """Fail the start before initialization when the engine registered no population, but run on a created stage."""
    calls = []

    class Execution:
        def initialize(self, handle: int, stage_id: int, input_ordinal: int, output_ordinal: int) -> None:
            calls.append("initialize")

        def execute(self, time: int, elapsed: int, input_ordinal: int, output_ordinal: int) -> bool:
            return False

        def close(self) -> None:
            calls.append("close")

    registration = SimulationBackend()
    registration.execution_factory = Execution
    simulation_id = register_simulation(registration, "python-participant-unpopulated")
    try:
        config = PhysicsConfig()
        config.engine = "python-participant-unpopulated"
        imported = make_usd_context(Backend.OVSTAGE)
        imported.create_from_string(CUBE)
        try:
            with closing(make_physics(config)) as physics, runtime.make_simulation(imported.stage_id) as simulation:
                simulation.create()
                simulation.attach_participant("physics", physics, position=1)
                with pytest.raises(runtime.StatusError, match="python-participant-unpopulated") as raised:
                    simulation.step(1)
                assert raised.value.code == runtime.StatusCode.NOT_FOUND
            assert "initialize" not in calls
        finally:
            imported.close()

        created = make_usd_context(Backend.OVSTAGE)
        created.create()
        try:
            with closing(make_physics(config)) as physics, runtime.make_simulation(created.stage_id) as simulation:
                simulation.create()
                simulation.attach_participant("physics", physics, position=1)
                simulation.step(1)
                simulation.stop()
            assert "initialize" in calls
        finally:
            created.close()
    finally:
        unregister_simulation(simulation_id)


def test_cleared_execution_factory_reports_not_supported() -> None:
    """A simulation whose execution factory was cleared cannot run as a participant."""
    registration = SimulationBackend()
    registration.execution_factory = lambda: None
    registration.execution_factory = None
    assert registration.execution_factory is None
    simulation_id = register_simulation(registration, "python-participant-cleared")
    try:
        config = PhysicsConfig()
        config.engine = "python-participant-cleared"
        with pytest.raises(runtime.StatusError, match="cannot run as a participant") as raised:
            make_physics(config)
        assert raised.value.code == runtime.StatusCode.NOT_SUPPORTED
    finally:
        unregister_simulation(simulation_id)


@pytest.mark.usefixtures("physx_backend")
def test_native_execution_factory_has_no_python_callable() -> None:
    """A natively registered factory reads as absent from Python instead of breaking introspection."""
    from isaacsim.physics.registration import get_active_simulation_id, get_simulation

    simulation = get_simulation(get_active_simulation_id("physx"))
    assert not hasattr(simulation, "execution_factory")
    with pytest.raises(AttributeError, match="implemented natively"):
        simulation.execution_factory


@pytest.mark.usefixtures("physx_backend")
def test_a_controller_pushes_a_body_through_entity_views_between_physics_steps() -> None:
    """Verify a participant before physics applies a force through a rigid-body view, which the next step integrates."""
    PhysicsManager.get_instance().switch_physics_engine("physx")
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(CUBE)
    try:
        with runtime.make_simulation(stage.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("controller", position=1)
            simulation.attach_participant("physics", make_physics(), position=2)
            controller = simulation.bind_view(runtime.SimulationViewContext("controller", rate=RationalRate(60)))
            seen: list[float] = []
            failures: list[BaseException] = []

            def control() -> None:
                try:
                    cube = None
                    while controller.step():
                        # Entity views read and write the engine directly; activations never overlap a physics step.
                        if cube is None:
                            cube = RigidBody(PhysicsContext(), "/Cube")
                        linear, _ = cube.get_velocities()
                        seen.append(float(linear.numpy()[0][0]))
                        if len(seen) == 2:
                            cube.apply_forces(np.array([[6.0, 0.0, 0.0]], dtype=np.float32))
                except BaseException as error:  # noqa: BLE001 - reported by the test thread
                    failures.append(error)
                    # The owner's bounded step waits for this participant; end the run instead.
                    simulation.stop()

            worker = threading.Thread(target=control)
            worker.start()
            try:
                simulation.step(60_000_000)
            finally:
                simulation.stop()
                worker.join()
        assert not failures, failures
        assert len(seen) >= 4, seen
        # The controller reads before physics at each time: rest at 0 and 1/60 s; the force applied at 1/60 s acts in
        # that step, so 6 N on 2 kg for 1/60 s shows at 2/60 s and the force does not persist.
        assert seen[:2] == [0.0, 0.0]
        assert seen[2] == pytest.approx(6.0 / 2.0 / 60.0, rel=1e-5)
        assert seen[3] == pytest.approx(seen[2], rel=1e-5)
    finally:
        stage.close()


@contextmanager
def _python_engine_simulation(
    name: str, execute: Callable[[], None]
) -> Iterator[tuple[runtime.Simulation, LocalContext]]:
    """Create a simulation over CUBE whose physics is a Python execution that calls a function in each step.

    The engine and its population stay registered, under ``name``, until the block ends.

    Args:
        name: Name to register the engine under.
        execute: Called in each step of the execution, which holds the stage's exclusive use meanwhile.

    Yields:
        The created simulation, with physics attached, and a context over its stage.
    """

    class Execution:
        def initialize(self, handle: int, stage_id: int, input_ordinal: int, output_ordinal: int) -> None:
            pass

        def execute(self, time: int, elapsed: int, input_ordinal: int, output_ordinal: int) -> bool:
            execute()
            return False

        def close(self) -> None:
            pass

    with ExitStack() as cleanup:
        registration = SimulationBackend()
        registration.execution_factory = Execution
        cleanup.callback(unregister_simulation, register_simulation(registration, name))
        register_population(name, ovstage.population.Desc())
        cleanup.callback(unregister_population, name)
        stage = make_usd_context(Backend.OVSTAGE)
        cleanup.callback(stage.close)
        stage.create_from_string(CUBE)
        config = PhysicsConfig()
        config.engine = name
        physics = cleanup.enter_context(closing(make_physics(config)))
        simulation = cleanup.enter_context(runtime.make_simulation(stage.stage_id))
        simulation.create()
        simulation.attach_participant("physics", physics, position=1)
        context = cleanup.enter_context(closing(make_local_context(stage.stage_id, Backend.OVSTAGE)))
        yield simulation, context


def _run_during_first_step(simulation: runtime.Simulation, started: threading.Event, call: Callable[[], None]) -> None:
    """Step a simulation while another thread makes a call once its engine's first step has started.

    The call's thread keeps the interpreter lock until it blocks, as the interpreter's switch interval is raised: a
    thread that wants the lock takes it only once its holder blocks, so the threads take turns at their blocking calls.

    Args:
        simulation: Simulation to step.
        started: Set by the engine's first step.
        call: Call to make on the other thread; it raises what fails.
    """
    interval = sys.getswitchinterval()
    sys.setswitchinterval(1000.0)
    failures: list[BaseException] = []

    def run() -> None:
        try:
            assert started.wait(timeout=60)
            call()
        except BaseException as error:  # noqa: BLE001 - reported by the test thread
            failures.append(error)

    caller = threading.Thread(target=run)
    caller.start()
    try:
        simulation.step(1)
    finally:
        caller.join()
        sys.setswitchinterval(interval)
    assert not failures, failures


def _read_while_a_python_engine_steps() -> None:
    """Read through a client prim, which holds the interpreter lock, while a Python-backed engine's step needs it."""
    started = threading.Event()
    reading = threading.Event()
    order: list[str] = []

    def step() -> None:
        if not started.is_set():
            started.set()
            # The step goes on until the reader's read has begun.
            assert reading.wait(timeout=60)
            order.append("step")

    with _python_engine_simulation("interpreter-lock-read-test", step) as (simulation, context):
        cube = Prim(context, ["/Cube"])
        masses = []

        def read() -> None:
            reading.set()
            masses.append(cube.get_attribute_values("physics:mass").numpy().tolist())
            order.append("read")

        _run_during_first_step(simulation, started, read)
    assert masses == [[[2.0]]]
    # The read waited for the step to end.
    assert order == ["step", "read"], order


def test_a_read_holding_the_interpreter_lock_waits_for_a_python_engine_without_it() -> None:
    """A client prim read, which holds the interpreter lock, waits for a Python-backed engine's step without it.

    The step needs the lock to end, so a read that kept it would never return; the process then fails instead of
    hanging.
    """
    isaacsim_test.run_in_subprocess(__file__, "_read_while_a_python_engine_steps", timeout=120)


def _queue_behind_a_waiting_python_engine_step() -> None:
    """Make a call while a Python engine's step waits for another call's lease, and release that call.

    The step waits for the writer's lease, which a new call that then waits shows, so the reader, a client prim read
    that holds the interpreter lock, queues behind the step. The writer's engine setter and the step both need the lock,
    so a reader that kept it while it waits would never return.
    """
    name = "interpreter-lock-queue-test"
    steps: list[int] = []
    order: list[str] = []
    in_setter = threading.Event()
    release = threading.Event()

    def step() -> None:
        steps.append(1)
        if in_setter.is_set() and not order:
            order.append("step")

    class View(EntityView):
        def __init__(self, selection: list[str]) -> None:
            super().__init__(selection)
            self.count = len(selection)
            spec = TensorSpecification(dtype=wp.float32, shape_hint=[self.count, 6], device="cpu")
            self._register_implementation("velocities", ImplementationKind.Get, self._read, spec)
            self._register_implementation("velocities", ImplementationKind.Set, self._write, spec)

        def _read(self, indices: object, out: object) -> np.ndarray:
            # A write of the linear part merges into the packed velocities it reads.
            return np.zeros((self.count, 6), dtype=np.float32)

        def _write(self, data: object, indices: object) -> None:
            # Holds the writer's lease, and the step that waits for it, until released.
            in_setter.set()
            assert release.wait(timeout=60)

    with _python_engine_simulation(name, step) as (simulation, context):
        registry = get_registry()
        registry.register_entity(
            name, "rigid-body", lambda selection, options: View(selection), attributes={"velocities"}
        )
        registry.register_entity_type_resolver(name, lambda paths: ["rigid-body"] * len(paths))
        assert PhysicsManager.get_instance().switch_physics_engine(name)
        failures: list[BaseException] = []

        def run(call: Callable[[], None]) -> threading.Thread:
            def guarded() -> None:
                try:
                    call()
                except BaseException as error:  # noqa: BLE001 - reported by the test thread
                    failures.append(error)

            thread = threading.Thread(target=guarded)
            thread.start()
            return thread

        cube = Prim(context, ["/Cube"])

        def read() -> None:
            # A client prim read keeps the interpreter lock until it waits.
            cube.get_attribute_values("physics:mass")
            order.append("read")

        try:
            simulation.play()
            deadline = time.monotonic() + 30
            while len(steps) <= 2 and time.monotonic() < deadline:
                time.sleep(0.001)
            assert len(steps) > 2
            writer = run(lambda: context.write("/Cube", "physics:velocity", np.array([[1.0, 0.0, 0.0]], np.float32)))
            assert in_setter.wait(timeout=30), failures
            # Probe until a new call stops returning, so the writer's call is held. The probe does not show what the
            # call waits for; the reader below shows the step is waiting.
            probes: list[threading.Thread] = []
            deadline = time.monotonic() + 30
            while not (probes and probes[-1].is_alive()) and time.monotonic() < deadline:
                probes.append(run(lambda: context.read("/Cube", "size")))
                probes[-1].join(timeout=0.05)
            assert probes[-1].is_alive(), failures
            # With a long switch interval, a thread keeps the interpreter lock until it blocks, so once this thread runs
            # again the reader holds no lock and waits behind the step.
            interval = sys.getswitchinterval()
            sys.setswitchinterval(1000.0)
            try:
                reader = run(read)
                time.sleep(0.05)
                assert reader.is_alive() and not order, order
            finally:
                sys.setswitchinterval(interval)
            release.set()
            writer.join(timeout=60)
            reader.join(timeout=60)
            for probe in probes:
                probe.join(timeout=60)
            assert not writer.is_alive() and not reader.is_alive()
            assert not any(probe.is_alive() for probe in probes)
            assert not failures, failures
            # A reader that kept the interpreter lock while it waited would hold off the step until the run's
            # activation timeout failed it.
            assert simulation.state != runtime.SimulationState.FAILED, "the step was held off until the run failed"
            # The step that waited went first, then the reader that came after it.
            assert order == ["step", "read"], order
        finally:
            release.set()
            simulation.stop()
            registry.unregister_entity_type_resolver(name)
            registry.unregister_entity(name, "rigid-body")


def test_a_call_queued_behind_a_waiting_python_engine_step_waits_without_the_interpreter_lock() -> None:
    """A call that queues behind a Python engine's waiting step, holding the interpreter lock, waits without it.

    The process fails instead of hanging if the call kept the lock.
    """
    isaacsim_test.run_in_subprocess(__file__, "_queue_behind_a_waiting_python_engine_step", timeout=120)


def _write_while_a_python_engine_steps(attribute: str, published: str, engine_data: bool = False) -> None:
    """Write through a context while a Python engine steps, and read back what the run published.

    Args:
        attribute: Attribute to write.
        published: Attribute that holds the written value once the run takes the write.
        engine_data: Whether the attribute is engine data, which is taken once the step has ended and the
            simulation paused, and which is refused with the ``simulation_running`` detail while it still runs; which of
            the two the write meets once it stops waiting is not promised.
    """
    values = np.array([[5.0]], dtype=np.float32)
    started = threading.Event()
    writing = threading.Event()
    order: list[str] = []

    def step() -> None:
        if not started.is_set():
            started.set()
            assert writing.wait(timeout=60)
            order.append("step")

    with _python_engine_simulation("timed-write-test", step) as (simulation, context):

        def call() -> None:
            writing.set()
            # Input to the run after this step.
            try:
                context.write("/Cube", attribute, values)
            except StatusError as error:
                if not engine_data or not dict(error.details).get("simulation_running"):
                    raise
                order.append("refused")
                return
            order.append("write")

        _run_during_first_step(simulation, started, call)
        # The write waited for the step to end.
        assert order in (["step", "write"], ["step", "refused"]), order
        if order[-1] == "refused":
            return
        simulation.step(20_000_000)
        assert context.read("/Cube", published).numpy().item() == 5.0


def _write_a_value_while_a_python_engine_steps() -> None:
    """Write an attribute that the run takes as written."""
    _write_while_a_python_engine_steps("value", "value")


def _write_masses_while_a_python_engine_steps() -> None:
    """Write a body field, which the engine, implemented in Python, takes while it holds the interpreter lock."""
    _write_while_a_python_engine_steps("rigid-body:masses", "physics:mass", engine_data=True)


@pytest.mark.parametrize(
    "function",
    [
        "_write_a_value_while_a_python_engine_steps",
        "_write_masses_while_a_python_engine_steps",
    ],
)
def test_a_write_waits_for_a_python_engine_without_the_interpreter_lock(function: str) -> None:
    """A context write waits for a Python-backed engine's step without the interpreter lock.

    The step needs the lock to end, so a write that kept it would never return; the process then fails instead of
    hanging. Once the step ends, the next step publishes the written value.

    Args:
        function: Child-process function that writes one kind of attribute.
    """
    isaacsim_test.run_in_subprocess(__file__, function, timeout=120)
