# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Scene, participants, and validation of the physics sensor benchmark."""

from __future__ import annotations

import gc
import json
import math
import posixpath
import subprocess
import sys
import threading
import time
from contextlib import ExitStack, closing
from pathlib import Path

# Import Isaac Sim's native libraries first. They need Isaac Sim's OpenUSD build loaded before any other.
import isaacsim.usd.ovstage  # noqa: F401
import numpy as np
import ovperf_collector as ovpc
from isaacsim.client.prims import Prim
from isaacsim.client.prims.composites import GroundPlane
from isaacsim.client.prims.physics import ColliderBody, RigidBody
from isaacsim.client.prims.physics_scenes import PhysicsScene, PhysxScene
from isaacsim.client.prims.sensors.physics import ContactSensor, ImuSensor, JointStateSensor
from isaacsim.client.prims.shapes import Cube
from isaacsim.client.stage import Stage
from isaacsim.common.interfaces import IStage
from isaacsim.context.local import make_local_context
from isaacsim.performance.benchmarking import benchmark
from isaacsim.physics.manager import PhysicsConfig, PhysicsManager, make_physics
from isaacsim.sensors.outputs import OutputSelection, read_output_frames
from isaacsim.sensors.participant import make_participant
from isaacsim.sensors.physics.sensor import PROVIDER_TOKEN, Contact, Imu, JointState, make_physics_provider
from isaacsim.server.simulation import SimulationServer, SimulationServerConfig
from isaacsim.simulation import IParticipant, Period, RationalRate, make_simulation
from isaacsim.storage.native import get_asset_root_path
from isaacsim.transport.grpc import GrpcListener, GrpcListenerConfig
from phases import FRAME_REGION, REMOTE_CAPTURE_KEY

SENSORS = ("imu", "joint_state", "contact")
ENGINES = ("physx", "newton")
DEVICES = ("cpu", "gpu")
# physics: the physics participant only. sensors: add the sensor participant. full: also read the sensor output on the
# host every frame.
MODES = ("physics", "sensors", "full")
# in-process: the sensor participant runs in the benchmark's process. remote: it runs in a process that joins the run
# over a RemoteContext, and reads the engine through the benchmark's SimulationServer.
PLACEMENTS = ("in-process", "remote")
SIMULATION_ID = "benchmarks.sensors.physics"

GRAVITY = 9.81  # m/s^2
CUBE = "/World/Cube"
CUBE_MASS = 1.0  # kg
ROBOT_USD = posixpath.join(get_asset_root_path(), "Isaac/Robots/IsaacSim/SimpleArticulation/simple_articulation.usd")
ROBOT = "/World/Articulation"

# Each sensor: its prim path, the model that the physics provider runs for it, and the outputs that it publishes.
SENSOR_PATHS = {"imu": f"{CUBE}/Imu", "joint_state": f"{ROBOT}/JointState", "contact": f"{CUBE}/ContactSensor"}
SENSOR_MODELS = {"imu": Imu, "joint_state": JointState, "contact": Contact}
OUTPUT_NAMES = {
    "imu": ("SpecificForce", "AngularVelocity"),
    "joint_state": ("Positions", "Velocities", "Efforts"),
    "contact": ("ForceMagnitude", "InContact"),
}

# Newton compiles its Warp kernels on the first step, which can take minutes when the cache is cold. The orchestrator
# waits this long for a participant to start and to activate.
TIMEOUT_NS = 420_000_000_000
SETTLE_NS = 500_000_000

# Every frame runs inside this recorded region, so the phases that participants record on their own threads can be
# assigned to the frame that contains them.
FRAME_CATEGORY = "benchmarks.sensors.physics"


def _create_physics(engine: str, physics_device: str, rate: RationalRate, sensor: str) -> IParticipant:
    """Make ``engine`` the active physics engine and return the participant that steps it.

    Args:
        engine: ``"physx"`` or ``"newton"``.
        physics_device: ``"cpu"`` or ``"gpu"``.
        rate: Physics step rate.
        sensor: The sensor that the benchmark runs.

    Returns:
        The physics participant.

    Raises:
        RuntimeError: If the engine is unavailable.
    """
    config = PhysicsConfig()
    config.engine = engine
    config.rate = rate
    if engine == "physx":
        import isaacsim.physics_engines.physx  # noqa: F401  Importing registers OvPhysX.
    else:
        from isaacsim.physics_engines.newton import MuJoCoSolverConfig, NewtonConfig, NewtonSolverOutputConfig

        # Newton reports the accelerations that an IMU reads only with the MuJoCo-Warp solver.
        device = "cuda:0" if physics_device == "gpu" else "cpu"
        # The joint state sensor reports the projected joint forces as its Efforts, which Newton computes only on request.
        config.engine_config = NewtonConfig(
            device=device,
            solver=MuJoCoSolverConfig(),
            solver_outputs=NewtonSolverOutputConfig(link_incoming_joint_force=sensor == "joint_state"),
        )
    physics = make_physics(config)
    if not PhysicsManager.get_instance().switch_physics_engine(engine):
        physics.close()
        raise RuntimeError(f"The {engine} physics engine is unavailable.")
    return physics


def author_scene(context: IStage, sensor: str, engine: str, physics_device: str, sensor_rate: RationalRate) -> str:
    """Author the physics scene, the sensed body, and the sensor, the same in the benchmark and its sensor process.

    Args:
        context: A context before it is finalized.
        sensor: ``"imu"``, ``"joint_state"``, or ``"contact"``.
        engine: ``"physx"`` or ``"newton"``.
        physics_device: ``"cpu"`` or ``"gpu"``.
        sensor_rate: The sensor's frame rate.

    Returns:
        The sensor's RenderProduct path.
    """
    Stage(context).define_prim("/World")
    if engine == "physx":
        scene = PhysxScene.define(context, "/World/PhysicsScene")
        scene.set_enabled_gpu_dynamics(physics_device == "gpu")
        scene.set_broadphase_types("GPU" if physics_device == "gpu" else "MBP")
    else:
        scene = PhysicsScene.define(context, "/World/PhysicsScene")
    scene.set_gravities([0.0, 0.0, -GRAVITY])
    outputs = list(OUTPUT_NAMES[sensor])
    path = SENSOR_PATHS[sensor]
    if sensor == "joint_state":
        # The robot stands still: the read costs the same whether the joints move or not, and a drive would need
        # another participant in every frame.
        Stage(context).add_reference(ROBOT_USD, ROBOT)
        prim = JointStateSensor.define(context, [path], outputs=outputs, provider=PROVIDER_TOKEN)
    else:
        # A cube rests on the ground from the start, so every frame has the same contacts and no landing.
        GroundPlane.define(context, "/World/Ground", sizes=10.0)
        Cube.define(context, [CUBE], sizes=1.0).set_local_poses(translations=[[0.0, 0.0, 0.5]])
        ColliderBody.apply(context, [CUBE])
        body = RigidBody.apply(context, [CUBE], masses=[[CUBE_MASS]])
        # A body at rest falls asleep, and PhysX then reports no contacts for it: keep it awake.
        body.set_sleep_thresholds(np.array([[0.0]]))
        if sensor == "imu":
            prim = ImuSensor.define(context, [path], outputs=outputs, provider=PROVIDER_TOKEN)
        else:
            # PhysX reports the contacts of the bodies that carry this schema. Newton reports them for any body.
            Prim(context, [CUBE]).apply_api("PhysxContactReportAPI")
            prim = ContactSensor.define(context, [path], outputs=outputs, provider=PROVIDER_TOKEN)
    prim.set_frame_rates(sensor_rate)
    return prim.get_render_products().paths[0]


def make_sensors(
    context: IStage, sensor: str, rate: RationalRate, first_step_deadline: float | None = None
) -> IParticipant:
    """Make the sensor participant, which serves the RenderProducts whose provider token names its provider.

    Args:
        context: The context that the participant and its provider read the engine through.
        sensor: ``"imu"``, ``"joint_state"``, or ``"contact"``.
        rate: The participant's rate.
        first_step_deadline: Seconds for the first activation to create and sample the sensor; ``None`` gives it three
            quarters of the simulation's activation limit, or 10 s in a joined process.

    Returns:
        The participant, to attach right after physics.
    """
    return make_participant(
        context=context,
        rate=rate,
        name=f"benchmarks.sensors.physics.{sensor}",
        providers={PROVIDER_TOKEN: make_physics_provider(models=[SENSOR_MODELS[sensor]()])},
        first_step_deadline=first_step_deadline,
    )


def clock_offset() -> float:
    """Return a clock that all processes share minus the collector's clock, in seconds.

    Recorded times move between processes through the shared clock, ``time.perf_counter``. On Linux it and the
    collector both read the monotonic clock, which is verified. On Windows it is the performance counter, where
    ``time.monotonic`` ticks only every 15.6 ms, and its pairing with the collector's clock is unverified. The
    narrowest of several readings is the least delayed.
    """
    readings = []
    for _ in range(7):
        before = time.perf_counter()
        now = ovpc.now()
        after = time.perf_counter()
        readings.append((after - before, (before + after) / 2 - now))
    return min(readings)[1]


class Workload:
    """Step physics and one physics sensor, one physics period per frame.

    Args:
        sensor: ``"imu"``, ``"joint_state"``, or ``"contact"``.
        engine: ``"physx"`` or ``"newton"``.
        physics_device: ``"cpu"`` or ``"gpu"``.
        time_step: Simulated seconds per frame, which is also the physics step.
        sensor_rate: Sensor sampling rate in Hz, at most the physics rate. Zero samples at the physics rate.
        mode: ``"physics"``, ``"sensors"``, or ``"full"``.
        placement: ``"in-process"``, or ``"remote"`` to run the sensor participant in a process of its own.
    """

    #: Where a remote run saves the regions that its sensor process recorded, in this process's collector time. main.py
    #: sets it before the run when it captures the collector; ``None`` records nothing in the sensor process. It is not
    #: a constructor parameter, which the result would record among the benchmark's parameters.
    remote_capture: Path | None = None

    def __init__(
        self,
        sensor: str = "imu",
        engine: str = "physx",
        physics_device: str = "cpu",
        time_step: float = 0.005,
        sensor_rate: float = 0.0,
        mode: str = "full",
        placement: str = "in-process",
    ) -> None:
        if sensor not in SENSORS or engine not in ENGINES or physics_device not in DEVICES or mode not in MODES:
            raise ValueError("unknown sensor, engine, physics device, or mode")
        if placement not in PLACEMENTS or (placement == "remote" and mode == "physics"):
            raise ValueError("placement must be in-process or remote, and remote needs the sensors")
        if not math.isfinite(time_step) or time_step <= 0:
            raise ValueError("time_step must be finite and positive")
        if not math.isfinite(sensor_rate) or sensor_rate < 0 or sensor_rate > 1.0 / time_step + 1e-9:
            raise ValueError("sensor_rate must be zero or positive, and at most the physics rate")
        self.sensor = sensor
        self.engine = engine
        self.physics_device = physics_device
        self.mode = mode
        self.placement = placement
        self.time_step = time_step
        self.sensor_hz = sensor_rate
        self.rate = RationalRate.from_hz(1.0 / time_step)
        # The sensor's frame rate is authored as an integer (numerator, denominator) pair, such as 1000/3 Hz.
        self.sensor_rate = RationalRate.from_hz(sensor_rate) if sensor_rate else self.rate
        self.period = Period(self.rate)
        self.resources = ExitStack()
        self.frames = 0
        self.frame_region = ovpc.Region(
            FRAME_REGION, category=ovpc.Category(FRAME_CATEGORY), modes=ovpc.InstrumentationMode.RECORD
        )
        self.offset: float | None = None
        self.child: subprocess.Popen | None = None
        self.stopping = threading.Event()

    def setup(self) -> None:
        """Author the scene and the sensor, attach the participants, and complete time zero."""
        physics = _create_physics(self.engine, self.physics_device, self.rate, self.sensor)
        if self.engine == "newton":
            # Collect Newton view callback cycles after the participants close, outside the timed frames.
            self.resources.callback(gc.collect)
        # Close physics after the simulation and the stage.
        self.resources.callback(physics.close)
        context = self.resources.enter_context(closing(make_local_context()))
        context.create()
        self.product = author_scene(context, self.sensor, self.engine, self.physics_device, self.sensor_rate)
        # Move the authored stage to OVStage, which the participants simulate.
        context.finalize()
        self.simulation = self.resources.enter_context(
            make_simulation(context.stage_id, startup_timeout_ns=TIMEOUT_NS, activation_timeout_ns=TIMEOUT_NS)
        )
        self.simulation.create()
        # Outputs are read through the context that the simulation steps.
        self.context = context
        # Physics runs first at each time, so the sensors read the state of the step that just completed.
        self.simulation.attach_participant("physics", physics, position=1)
        if self.placement == "remote":
            self._start_sensor_process()
        elif self.mode != "physics":
            self.simulation.attach_participant("ovsensors", make_sensors(context, self.sensor, self.rate), position=2)
        # Time zero attaches the engines and publishes the initial state without integrating.
        self.simulation.step(1)
        # The body starts touching the ground and settles within this time, so every frame measures a body at rest.
        self.simulation.step(SETTLE_NS)
        self.initial_time = self.simulation.current_time
        self.selections = [OutputSelection(f"{self.product}/{output}") for output in OUTPUT_NAMES[self.sensor]]

    def _start_sensor_process(self) -> None:
        """Serve the simulation, and start the sensor process that joins it and fills the sensors' slot."""
        # The slot has no participant here. Time zero waits for its initialization, in which the sensor process joins
        # and creates its sensor.
        self.simulation.attach_participant("ovsensors", position=2, initialization=True)
        listener = GrpcListener.create(GrpcListenerConfig("127.0.0.1:0"))
        config = SimulationServerConfig(
            SIMULATION_ID, [listener], bind_participant=self.simulation.endpoint_binder(self.rate)
        )
        # This process's context answers the sensor process's engine reads.
        self.resources.enter_context(SimulationServer.start(self.simulation, self.context, config))
        command = [
            sys.executable,
            str(Path(__file__).with_name("sensors.py")),
            f"127.0.0.1:{listener.port}",
            *("--sensor", self.sensor, "--engine", self.engine, "--physics-device", self.physics_device),
            *("--time-step", repr(self.time_step), "--sensor-rate", repr(self.sensor_hz)),
        ]
        if self.remote_capture is not None:
            command += ["--capture", str(self.remote_capture)]
        self.child = subprocess.Popen(command)
        # Runs before the server closes: the sensor process sees the run end and exits.
        self.resources.callback(self._join_sensor_process)

        # A sensor process that exits during the run fails it instead of leaving the slot waiting.
        def watch(child: subprocess.Popen) -> None:
            code = child.wait()
            if not self.stopping.is_set():
                self.simulation.fail(f"The sensor process exited with status {code} during the run")

        self.watcher = threading.Thread(target=watch, args=(self.child,), name="watch", daemon=True)
        self.watcher.start()

    def _join_sensor_process(self) -> None:
        """Wait a minute for the sensor process to exit, then move its recorded regions to this process's clock.

        Raises:
            RuntimeError: The sensor process failed.
        """
        try:
            self.child.wait(timeout=60.0)
        except subprocess.TimeoutExpired:
            self.child.kill()
            self.child.wait()
        self.watcher.join(timeout=10.0)
        if self.child.returncode != 0:
            raise RuntimeError(f"The sensor process failed with status {self.child.returncode}")
        if self.remote_capture is not None and self.offset is not None:
            capture = json.loads(self.remote_capture.read_text(encoding="utf-8"))
            for entry in capture["series"]:
                entry["t"] = [t - self.offset for t in entry["t"]]
            capture["clock"] = "collector"
            self.remote_capture.write_text(json.dumps(capture), encoding="utf-8")

    def prepare_sample(self) -> None:
        """Before the first sample, outside its timing: pair the clocks and name the sensor process's capture."""
        if self.offset is None and self.remote_capture is not None:
            # The runner calls this after it initializes the collector, whose clock starts then.
            self.offset = clock_offset()
            ovpc.set_metadata(REMOTE_CAPTURE_KEY, self.remote_capture.name)

    def run(self) -> None:
        """Complete one physics period, and in ``full`` mode read the sensor's output on the host."""
        with self.frame_region:
            with benchmark.measure("step"):
                self.simulation.step(self.period.time_at(self.frames + 1) - self.period.time_at(self.frames))
            if self.mode == "full":
                with benchmark.measure("read"):
                    read_output_frames(self.context, self.selections)
        self.frames += 1

    def validate(self) -> bool:
        """Check the simulated time and, unless only physics ran, a valid, current, and plausible sensor sample."""
        if self.frames == 0 or self.simulation.current_time - self.initial_time != self.period.time_at(self.frames):
            return False
        if self.mode == "physics":
            return True
        outputs = read_output_frames(self.context, self.selections).frames
        if not all(frame.valid for frame in outputs):
            return False
        values = [frame.field().numpy().astype(np.float64).reshape(-1) for frame in outputs]
        if not all(value.size > 0 and np.isfinite(value).all() for value in values):
            return False
        # The latest sample is at most one sensor period old.
        age = (self.simulation.current_time - outputs[0].end_time) * 1e-9
        if not -1e-6 <= age <= self.sensor_rate.period_s + 1e-6:
            return False
        if self.sensor == "imu":
            # At rest on the ground, the specific force is the ground's push against gravity.
            return bool(abs(np.linalg.norm(values[0]) - GRAVITY) < 0.5)
        if self.sensor == "contact":
            return bool(values[1][0]) and bool(abs(values[0][0] - CUBE_MASS * GRAVITY) < 0.1 * CUBE_MASS * GRAVITY)
        return True

    def teardown(self) -> None:
        """Stop the simulation, then close it with its participants and the stage it borrows."""
        simulation = getattr(self, "simulation", None)
        self.stopping.set()
        if simulation is not None:
            simulation.stop()
        self.resources.close()
