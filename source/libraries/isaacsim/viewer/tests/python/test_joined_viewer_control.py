# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Run viewer control in a viewer process that joins a remote run and shows a camera sensor's output.

The host runs in a child process, and the joined viewer process in a child of its own that knows only the server's
address. Each has a deadline and prints every thread's traceback before it, so a wait that never ends fails the test
instead of blocking the suite.
"""

from __future__ import annotations

import json
import os
import tempfile
import threading
from collections.abc import Generator
from typing import Any

import isaacsim_test
import numpy as np
from isaacsim_test import SIMULATION_STAGE_HEADER

_TICK_NS = 10_000_000
_STEPS = 12
# The control activation, counted from zero, whose input navigates the camera.
_NAVIGATE_AT = 3
_CAMERA = "/Camera"
_PRODUCT = "/Render/Product"
_COLOR = _PRODUCT + "/Color"
# The joined process's server address and the file it reports to, from the host's process.
_ADDRESS_VARIABLE = "ISAACSIM_TEST_JOINED_VIEWER_ADDRESS"
_REPORT_VARIABLE = "ISAACSIM_TEST_JOINED_VIEWER_REPORT"
_SCENE = SIMULATION_STAGE_HEADER + """def Camera "Camera"
{
    float focalLength = 20
    float horizontalAperture = 40
}
def Scope "Render"
{
    def RenderProduct "Product"
    {
        rel camera = </Camera>
        rel orderedVars = [</Render/Product/Color>]
        uniform int2 resolution = (4, 2)
        def RenderVar "Color"
        {
            uniform string sourceName = "LdrColor"
        }
    }
}
"""


def _publish(view: Any, frame_id: int) -> None:
    """Write one 4x2 frame of the color output in an activation, as the sensor participant publishes it."""
    from isaacsim.sensors.outputs.bindings._bindings import (
        FRAME_END_TIME_ATTRIBUTE,
        FRAME_ID_ATTRIBUTE,
        FRAME_SCHEMA_VERSION_ATTRIBUTE,
        FRAME_START_TIME_ATTRIBUTE,
        FRAME_VALID_ATTRIBUTE,
        OUTPUT_SCHEMA_VERSION,
        SHAPE_SUFFIX,
        SIMPLE_FIELD,
        VALUE_SUFFIX,
        output_attribute,
    )

    pixels = np.full((2, 4, 4), frame_id % 256, dtype=np.uint8)
    view.write([_COLOR], FRAME_VALID_ATTRIBUTE, np.array([True]))
    view.write([_COLOR], FRAME_ID_ATTRIBUTE, np.array([frame_id], dtype=np.uint64))
    view.write([_COLOR], FRAME_START_TIME_ATTRIBUTE, np.array([frame_id * _TICK_NS], dtype=np.int64))
    view.write([_COLOR], FRAME_END_TIME_ATTRIBUTE, np.array([(frame_id + 1) * _TICK_NS], dtype=np.int64))
    view.write([_COLOR], FRAME_SCHEMA_VERSION_ATTRIBUTE, np.array([OUTPUT_SCHEMA_VERSION], dtype=np.uint32))
    view.write([_COLOR], output_attribute("LdrColor", SIMPLE_FIELD, VALUE_SUFFIX), pixels.reshape(1, -1))
    view.write(
        [_COLOR], output_attribute("LdrColor", SIMPLE_FIELD, SHAPE_SUFFIX), np.array([pixels.shape], dtype=np.int64)
    )


def _joined_viewer() -> None:
    """Join the host's run as a stage-free viewer process whose viewer control shows the sensor; report what it did.

    Checks that viewer control reads publications through its activation's view and sees them advance, and writes the
    activation time and camera eye of each pose it flushed to the report file.
    """
    import isaacsim.usd.ovstage  # noqa: F401  # Isaac Sim's OpenUSD build loads before any other
    from isaacsim.common.interfaces import SimulationState
    from isaacsim.context.remote import make_remote_context
    from isaacsim.transport.grpc import GrpcConnection, GrpcConnectionConfig
    from isaacsim.viewer import Viewer, ViewerConfig
    from isaacsim.viewports.adapters import CameraNavigation, SensorOutputSource, Viewport

    connection = GrpcConnection.create(GrpcConnectionConfig(os.environ[_ADDRESS_VARIABLE]))
    context = make_remote_context(connection, "sim", stage_free=True, poll_interval_ns=50_000_000)
    source = SensorOutputSource(context, _PRODUCT)
    viewport = Viewport(source, navigation=CameraNavigation(path=_CAMERA, eye=(4.0, -6.0, 3.0)))
    viewer = Viewer(viewport, ViewerConfig(desktop=False)).start()
    # Per control activation: whether the publication read used the activation's view, and what it returned.
    reads: list[tuple[bool, tuple[int, int]]] = []
    # Activation time and camera eye of each pose flushed.
    flushes: list[tuple[int, list[float]]] = []
    read_publication, flush_camera = viewport.read_publication, viewport.flush_camera

    def read(*, context: Any = None) -> tuple[int, int]:
        if len(reads) == _NAVIGATE_AT:
            # As a client's gesture that arrives before this activation, which flushes it.
            viewport.navigate({"orbit": [90.0, 0.0]})
        published = read_publication(context=context)
        reads.append((context is not None and context is viewer._active_view, published))
        return published

    def flush(*, context: Any = None) -> bool:
        flushed = flush_camera(context=context)
        if flushed:
            flushes.append((viewer.control.activation.time, list(viewport.navigation_state()["eye"])))
        return flushed

    viewport.read_publication, viewport.flush_camera = read, flush
    joined = context.simulation
    joined.create()
    joined.attach_participant("viewer_control", viewer.control, position=1)
    joined.wait()
    assert joined.state == SimulationState.COMPLETED
    joined.close()
    viewer.close()
    viewport.close()
    context.close()

    # Viewer control, at its own 60 Hz cadence, observed the sensor's publications through its activation's view
    # advance: never backwards, one generation, and non-zero once the sensor at the later position has published.
    assert len(reads) > _NAVIGATE_AT + 1, reads
    assert all(through_view for through_view, _ in reads), reads
    captures = [capture for _, (_, capture) in reads]
    assert all(generation in (0, 1) for _, (generation, _) in reads), reads
    assert captures == sorted(captures) and captures[-1] >= 5, reads
    assert len({capture for capture in captures if capture}) >= 4, reads
    with open(os.environ[_REPORT_VARIABLE], "w", encoding="utf-8") as report:
        json.dump(flushes, report)


def _host_with_a_joined_viewer() -> None:
    """Serve a run with a sensor publisher and a camera reader, joined by a viewer process; check the camera poses."""
    import isaacsim.usd.ovstage  # noqa: F401  # Isaac Sim's OpenUSD build loads before any other
    from isaacsim.context.local import LocalContext
    from isaacsim.server.simulation import SimulationServer, SimulationServerConfig
    from isaacsim.simulation import PythonParticipant, RationalRate, make_simulation
    from isaacsim.transport.grpc import GrpcListener, GrpcListenerConfig

    rate = RationalRate(100)
    holder: dict[str, PythonParticipant] = {}
    # The host reader's camera eye per activation, after viewer control and the sensor in the same step.
    eyes: list[tuple[int, np.ndarray]] = []

    def sense(view: Any) -> Generator[None, None, None]:
        frame_id = 0
        while True:
            _publish(view, frame_id)
            frame_id += 1
            yield None

    def read(view: Any) -> Generator[None, None, None]:
        while True:
            camera = np.asarray(view.read(_CAMERA, "omni:xform").numpy(), dtype=np.float64).reshape(4, 4)
            eyes.append((holder["reader"].activation.time, camera[3, :3].copy()))
            yield None

    holder["reader"] = PythonParticipant(read, rate=rate)
    host = LocalContext()
    host.create_from_string(_SCENE)
    host.finalize()
    errors: list[BaseException] = []
    with tempfile.TemporaryDirectory() as directory:
        report = os.path.join(directory, "flushes.json")
        simulation = make_simulation(host.stage_id, startup_timeout_ns=30_000_000_000)
        try:
            simulation.create()
            simulation.attach_participant("viewer_control", position=1)
            simulation.attach_participant("sensors", PythonParticipant(sense, rate=rate), position=2)
            simulation.attach_participant("reader", holder["reader"], position=9)
            listener = GrpcListener.create(GrpcListenerConfig("127.0.0.1:0"))
            config = SimulationServerConfig("sim", [listener], bind_participant=simulation.endpoint_binder(rate))
            server = SimulationServer.start(simulation, host, config)
            os.environ[_ADDRESS_VARIABLE] = f"127.0.0.1:{listener.port}"
            os.environ[_REPORT_VARIABLE] = report

            def run_joined() -> None:
                try:
                    isaacsim_test.run_in_subprocess(__file__, "_joined_viewer", timeout=45)
                except BaseException as error:  # noqa: BLE001 - reported by the host below
                    errors.append(error)

            joined = threading.Thread(target=run_joined)
            joined.start()
            try:
                simulation.step_to(_STEPS * _TICK_NS)
            finally:
                simulation.stop()
                joined.join(timeout=50)
                server.shutdown()
            assert not joined.is_alive() and not errors, errors
        finally:
            simulation.close()
            host.close()
        with open(report, encoding="utf-8") as flushed:
            flushes = [(time, np.asarray(eye)) for time, eye in json.load(flushed)]

    # Viewer control flushed the initial pose in its first activation and the navigated one later. Each pose is what the
    # host reader reads from the first activation at or after the control activation that wrote it, in the same step,
    # until the next pose.
    assert [time for time, _ in flushes][:1] == [0] and len(flushes) == 2, flushes
    assert not np.allclose(flushes[0][1], flushes[1][1])
    assert any(time >= flushes[1][0] for time, _ in eyes), (flushes, eyes)
    for time, eye in eyes:
        expected = [pose for written, pose in flushes if written <= time][-1]
        np.testing.assert_allclose(eye, expected, atol=1e-6, err_msg=f"reader activation at {time}")


def test_viewer_control_in_a_joined_viewer_process_writes_the_camera_and_observes_publications() -> None:
    """Verify joined viewer control's camera writes land in the same step and it observes advancing publications."""
    isaacsim_test.run_in_subprocess(__file__, "_host_with_a_joined_viewer", timeout=60)
