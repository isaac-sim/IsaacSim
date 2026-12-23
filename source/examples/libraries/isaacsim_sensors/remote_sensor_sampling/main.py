# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Host a falling, spinning cube's physics at 60 Hz, and sample its IMU and contact sensor in a process it starts."""

from __future__ import annotations

import argparse
import subprocess
import sys
import threading
from contextlib import ExitStack
from dataclasses import dataclass
from pathlib import Path

import isaacsim.physics_engines.physx  # noqa: F401  Importing registers OvPhysX.
import numpy as np
from isaacsim.context.local import LocalContext, make_local_context
from isaacsim.physics.manager import PhysicsConfig, make_physics
from isaacsim.sensors.outputs import read_output_frames
from isaacsim.server.simulation import SimulationServer, SimulationServerConfig
from isaacsim.simulation import Period, make_simulation
from isaacsim.transport.grpc import GrpcListener, GrpcListenerConfig
from scene import (
    CONTACT_OUTPUTS,
    IMU_OUTPUTS,
    RATE,
    SENSOR_RATES_HZ,
    SIMULATION_ID,
    TICKS,
    TIMEOUT_NS,
    author_scene,
)
from sensors import make_sensors

HERE = Path(__file__).parent


@dataclass(frozen=True)
class Frame:
    """One output's current frame as the host read it, with its values as raw bytes."""

    status: str
    frame_id: int | None
    start_time: int
    end_time: int
    dtype: str | None
    shape: tuple[int, ...] | None
    data: bytes


@dataclass(frozen=True)
class Tick:
    """The frames of every output after the host ran to ``time_ns``, keyed by output name."""

    time_ns: int
    frames: dict[str, Frame]


def read_frames(context: LocalContext, products: list[str]) -> dict[str, Frame]:
    """Read the current frame of each output of both sensors, in one read.

    Args:
        context: The host's context, read while the simulation is paused.
        products: The RenderProduct paths of the IMU and the contact sensor.

    Returns:
        The frames, keyed by output name.
    """
    names = [*IMU_OUTPUTS, *CONTACT_OUTPUTS]
    paths = [f"{products[0]}/{name}" for name in IMU_OUTPUTS] + [f"{products[1]}/{name}" for name in CONTACT_OUTPUTS]
    frames = read_output_frames(context, paths).frames
    result = {}
    for name, frame in zip(names, frames, strict=True):
        values = frame.field().numpy() if frame.valid else None
        result[name] = Frame(
            status=frame.status.name,
            frame_id=frame.frame_id,
            start_time=frame.start_time,
            end_time=frame.end_time,
            dtype=None if values is None else str(values.dtype),
            shape=None if values is None else values.shape,
            data=b"" if values is None else values.tobytes(),
        )
    return result


def print_tick(tick: Tick) -> None:
    """Print one line for each sensor: its sample time and values, or that it has no valid sample."""
    frames = tick.frames
    for sensor, outputs in (("IMU", IMU_OUTPUTS), ("contact", CONTACT_OUTPUTS)):
        if not all(frames[name].status == "VALID" for name in outputs):
            print(f"{tick.time_ns / 1e9:5.3f} s  {sensor:<7} no valid sample", flush=True)
            continue
        arrays = {name: np.frombuffer(frames[name].data, frames[name].dtype) for name in outputs}
        values = "  ".join(
            f"{name} {np.array2string(array, precision=3, separator=', ')}" for name, array in arrays.items()
        )
        print(
            f"{tick.time_ns / 1e9:5.3f} s  {sensor:<7} sampled at {frames[outputs[0]].end_time / 1e9:5.3f} s  {values}",
            flush=True,
        )


def main(sensor_rate_hz: int = 60, *, in_process: bool = False) -> list[Tick]:
    """Own the scene and the run, run PhysX, and sample the sensors in their own process or in this one.

    Args:
        sensor_rate_hz: Rate at which both sensors sample, 60 or 30 Hz.
        in_process: Run the sensors in this process, on its own context, instead of in a process of their own.

    Returns:
        The frames of every output: once just after time zero, then after each physics step for one second.

    Raises:
        StatusError: The run failed, for example because the sensor process exited during it.
        RuntimeError: The sensor process failed after the run ended, or an output had no valid frame in the run.
    """
    period = Period(RATE)
    ticks: list[Tick] = []
    with ExitStack() as cleanup:
        context = make_local_context()
        context.create()
        cleanup.callback(context.close)
        products = author_scene(context, sensor_rate_hz)
        context.finalize()
        simulation = make_simulation(context.stage_id, startup_timeout_ns=TIMEOUT_NS, activation_timeout_ns=TIMEOUT_NS)
        cleanup.enter_context(simulation)
        simulation.create()
        physics_config = PhysicsConfig()
        physics_config.rate = RATE
        # Physics publishes no transforms, so the IMU reads the cube's pose from the engine, in either mode, as it
        # reads its velocities and accelerations. Every value the sensors sample then comes from the same engine
        # state wherever they run.
        physics_config.publish_transforms = False
        simulation.attach_participant("physics", make_physics(physics_config), position=1)

        child = watcher = None
        shutting_down = threading.Event()
        if in_process:
            simulation.attach_participant("sensors", make_sensors(context), position=2)
        else:
            # The sensors run in another process, so their slot here has no participant. Time zero waits for the
            # slot's initialization activation, in which the sensor process creates its sensors.
            simulation.attach_participant("sensors", position=2, initialization=True)
            listener = GrpcListener.create(GrpcListenerConfig("127.0.0.1:0"))
            config = SimulationServerConfig(
                SIMULATION_ID, [listener], bind_participant=simulation.endpoint_binder(RATE)
            )
            # This process's context answers the sensor process's reads.
            cleanup.enter_context(SimulationServer.start(simulation, context, config))

        # The sensor process ends only when the run ends. One that exits before, for any reason and with any status,
        # fails the run instead of leaving the slot waiting.
        def watch(process: subprocess.Popen) -> None:
            code = process.wait()
            if not shutting_down.is_set():
                simulation.fail(f"The sensor process exited with status {code} during the run")

        try:
            if not in_process:
                # The child is kept and watched as soon as it starts, so the cleanup below covers it whatever fails.
                command = [
                    sys.executable,
                    str(HERE / "sensors.py"),
                    f"127.0.0.1:{listener.port}",
                    "--sensor-rate",
                    str(sensor_rate_hz),
                ]
                child = subprocess.Popen(command)
                # Kept only once started, so the cleanup joins only a thread that runs.
                thread = threading.Thread(target=watch, args=(child,), name="watch")
                thread.start()
                watcher = thread
            # Run to just past time zero, whose activations run but emit no frame, then one physics step at a
            # time, to absolute times so nothing drifts. The host reads the frames between steps, when nothing runs.
            simulation.step_to(1)
            ticks.append(Tick(simulation.current_time, read_frames(context, products)))
            for index in range(1, TICKS + 1):
                simulation.step_to(period.time_at(index))
                ticks.append(Tick(period.time_at(index), read_frames(context, products)))
                if index % 3 == 0:
                    print_tick(ticks[-1])
        finally:
            shutting_down.set()
            # Stop ends the run while the server is up, so the sensor process sees it end and finishes. It gets a
            # minute to exit; one that hangs is then killed.
            simulation.stop()
            if child is not None:
                if watcher is not None:
                    watcher.join(timeout=60.0)
                if child.poll() is None:
                    child.kill()
                if watcher is not None:
                    watcher.join()
                child.wait()
    if child is not None and child.returncode != 0:
        raise RuntimeError(f"The sensor process failed with status {child.returncode}")
    # A sensor that cannot be created only logs a warning, in whichever process runs it, and is tried again at each
    # activation, first in the initialization of the sensors' slot. An output without any valid frame means that.
    missing = [name for name in ticks[-1].frames if not any(tick.frames[name].status == "VALID" for tick in ticks)]
    if missing:
        raise RuntimeError(
            f"No valid frame of {', '.join(missing)} in the whole run: the sensors were not created. Check "
            "initialization (sensor creation in the sensors' slot) in the warnings of the process that runs them."
        )
    return ticks


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sensor-rate", type=int, choices=SENSOR_RATES_HZ, default=60, help="Sensor rate in Hz.")
    parser.add_argument("--in-process", action="store_true", help="Run the sensors in this process.")
    arguments = parser.parse_args()
    try:
        main(arguments.sensor_rate, in_process=arguments.in_process)
    except KeyboardInterrupt:
        raise SystemExit(130) from None
