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

"""Simulate IMUs slower than, at, and faster than the physics rate with ovsensors, run as simulation participants.

Each IMU is an ``IsaacImuSensor`` prim authored through the client API, all three on one tumbling cube. The
simulation runs a physics participant, a sensor participant that physics triggers for the IMUs at or below the
physics rate, and a fixed-rate sensor participant for the IMU faster than physics. ``main()`` prints the latest IMU
samples every 255 ms.

``--engine`` selects the physics engine, ``physx`` (the default) or ``newton``. Newton is configured with the
MuJoCo-Warp solver, which requires ``mujoco-warp``, because the IMUs need the engine's accelerations.
"""

from __future__ import annotations

import argparse
import gc
from contextlib import ExitStack

# Import Isaac Sim's native libraries first. They need Isaac Sim's OpenUSD build loaded before any other, including
# `pxr` and the physics engines.
import isaacsim.usd.ovstage  # noqa: F401
import numpy as np
from isaacsim.client.prims.composites import GroundPlane
from isaacsim.client.prims.physics import ColliderBody, RigidBody
from isaacsim.client.prims.physics_scenes import PhysicsScene
from isaacsim.client.prims.sensors.physics import ImuSensor
from isaacsim.client.prims.shapes import Cube
from isaacsim.client.stage import Stage
from isaacsim.common.interfaces import IStage
from isaacsim.context.local import LocalContext, make_local_context
from isaacsim.physics.manager import PhysicsConfig, PhysicsManager, make_physics
from isaacsim.sensors.outputs import OutputSelection, read_output_frames
from isaacsim.sensors.participant import make_participant
from isaacsim.sensors.physics.sensor import PROVIDER_TOKEN, Imu, NoisyImu, make_physics_provider
from isaacsim.simulation import IParticipant, RationalRate, make_simulation

ENGINES = ("physx", "newton")
DEFAULT_ENGINE = "physx"

# The sensors read the engine's latest state. The sensor participant that physics triggers runs right after each
# physics step, so an IMU at or below the physics rate samples a fresh state: its frame rate picks the steps it samples.
# An IMU faster than physics needs a participant on its own, faster clock, which repeats the latest physics state
# between steps. Rates are (numerator, denominator) in Hz. Neither the slow nor the fast rate divides into, or is a
# multiple of, the physics rate.
PHYSICS_HZ = 60
SLOW_IMU_RATE = (31, 2)  # 15.5 Hz
IMU_RATE = (PHYSICS_HZ, 1)
FAST_IMU_RATE = (200, 1)
FAST_HOST = 1  # the host of the fast IMU's participant; the other IMUs have the default host, 0

# Each IMU is a child of the cube it measures, so all three see the same motion.
CUBE = "/World/Cube"
SLOW_IMU = f"{CUBE}/SlowImu"
IMU = f"{CUBE}/Imu"
FAST_IMU = f"{CUBE}/FastImu"

# The 60 Hz IMU is noisy: its provider adds Gaussian noise, and the IMU averages four samples of its linear
# acceleration and angular velocity (its filter widths), which reduces the noise. The other two are ideal.
IMU_FILTER_WIDTHS = [4, 4, 1]  # linear acceleration, angular velocity, orientation
NOISE = {"linear_acceleration_stddev": 0.2, "angular_velocity_stddev": 0.02, "seed": 1}  # m/s^2, rad/s

# Newton compiles its Warp kernels on the first step, which can take minutes when the cache is cold. The orchestrator
# waits this long for a participant to start and to activate.
TIMEOUT_NS = 420_000_000_000
# 255 ms is 15.3 physics steps, so each of the 8 reports falls between physics steps. The 200 Hz IMU then shows a later
# sample than the 60 Hz IMU, one that repeats the state of the last physics step.
REPORT_INTERVAL_NS = 255_000_000
REPORTS = 8


def _create_physics(engine: str) -> IParticipant:
    """Set up ``engine`` as the active physics engine and return the participant that steps it.

    Args:
        engine: The physics engine, ``"physx"`` or ``"newton"``.

    Returns:
        The physics participant.

    Raises:
        RuntimeError: If the engine is unavailable.
    """
    config = PhysicsConfig()
    config.engine = engine
    config.rate = RationalRate(PHYSICS_HZ, 1)
    if engine == "physx":
        import isaacsim.physics_engines.physx  # noqa: F401  Importing registers OvPhysX.
    else:
        from isaacsim.physics_engines.newton import MuJoCoSolverConfig, NewtonConfig

        # Newton reports accelerations only with the MuJoCo-Warp solver, not with its default XPBD solver.
        config.engine_config = NewtonConfig(device="cpu", solver=MuJoCoSolverConfig())
    physics = make_physics(config)
    if not PhysicsManager.get_instance().switch_physics_engine(engine):
        physics.close()
        raise RuntimeError(f"The {engine} physics engine is unavailable.")
    return physics


def _author_scene(stage: IStage) -> None:
    """Author a ground plane and a rigid cube, tilted so it tumbles when it lands, under gravity.

    Args:
        stage: The local context, before it is finalized.
    """
    Stage(stage).define_prim("/World")
    GroundPlane.define(stage, "/World/Ground", sizes=100.0)
    Cube.define(stage, [CUBE], sizes=1.0).set_local_poses(
        translations=[[0.0, 0.0, 3.0]],
        orientations=[[0.183, 0.183, 0.0, 0.9659]],  # (x, y, z, w)
    )
    PhysicsScene.define(stage, "/World/PhysicsScene")
    ColliderBody.apply(stage, [CUBE])
    RigidBody.apply(stage, [CUBE], masses=[[1.0]])


def _define_imu(
    stage: IStage,
    path: str,
    rate: tuple[int, int],
    filter_widths: list[int] | None = None,
    provider: str = PROVIDER_TOKEN,
    host: int | None = None,
) -> str:
    """Define an IMU with the sensor authoring API and return its RenderProduct path.

    Args:
        stage: The local context, before it is finalized.
        path: The IMU prim path, a child of the rigid body it measures.
        rate: The IMU's frame rate as (numerator, denominator) in Hz.
        filter_widths: The rolling-average widths of the linear acceleration, angular velocity and orientation, or None
            for the schema's default of 1 (no averaging).
        provider: The token of the provider that serves the IMU.
        host: The host of the sensor participant that serves the IMU, or None for the schema's default, 0.

    Returns:
        The RenderProduct path.
    """
    # Creates the IMU prim, a RenderProduct on it that names the given provider and host, and a RenderVar per output.
    # Each participant serves the enabled products of its own host, so a product of another participant names it.
    imu = ImuSensor.define(stage, [path], provider=provider, host=host, frame_rate=RationalRate(*rate))
    if filter_widths is not None:
        imu.set_filter_widths(np.array(filter_widths))
    return imu.get_render_products().paths[0]


def _read_sample(context: LocalContext, product: str) -> tuple[int, np.ndarray, np.ndarray] | None:
    """Read the current sample of one IMU from the output attributes on its two RenderVars.

    One read takes both RenderVars' frames while nothing runs between steps, so the specific force and angular velocity
    belong to the same step.

    Args:
        context: The local context over the simulation's stage, read while the simulation is paused.
        product: The IMU's RenderProduct path.

    Returns:
        The sample's end time in nanoseconds, its specific force and its angular velocity, or None if either current
        frame is invalid.
    """
    force, rate = read_output_frames(
        context,
        [OutputSelection(f"{product}/{source}") for source in (ImuSensor.SPECIFIC_FORCE, ImuSensor.ANGULAR_VELOCITY)],
    ).frames
    if not force.valid or not rate.valid:
        return None
    return force.end_time, force.field().numpy().reshape(-1), rate.field().numpy().reshape(-1)


def _print_samples(context: LocalContext, products: list[str]) -> int:
    """Print the latest sample of each IMU and return how many were valid.

    Args:
        context: The local context over the simulation's stage, read while the simulation is paused.
        products: The IMUs' RenderProduct paths.

    Returns:
        The number of valid samples.
    """
    valid = 0
    fixed = {"formatter": {"float_kind": "{:7.3f}".format}, "separator": ", "}
    for product in products:
        imu = product.removesuffix("/RenderProduct")
        sample = _read_sample(context, product)
        if sample is None:
            print(f"t=  n/a    {imu:<22} invalid  the sensor has no valid sample")
            continue
        time, force, rate = sample
        values = (
            f"specific force {np.array2string(force, **fixed)} m/s^2  "
            f"angular velocity {np.array2string(rate, **fixed)} rad/s"
        )
        print(f"t={time / 1e9:5.3f} s  {imu:<22} valid    {values}")
        valid += 1
    return valid


def main(engine: str = DEFAULT_ENGINE) -> None:
    """Run the example on ``engine``: simulate the IMUs and print their samples.

    Args:
        engine: The physics engine, ``"physx"`` or ``"newton"``.

    Raises:
        RuntimeError: If the engine is unavailable.

    Example:

    .. code-block:: python

        main("physx")
    """
    # 1. Set up the physics engine.
    with ExitStack() as cleanup:
        if engine == "newton":
            # Collect Newton view callback cycles after the participants close, while native bindings are available.
            cleanup.callback(gc.collect)
        physics = _create_physics(engine)
        cleanup.callback(physics.close)
        # 2. Author the scene and the IMUs on a local context, which writes through OpenUSD. `finalize()` then
        #    moves it to OVStage, which the simulation borrows until it is released.
        stage = make_local_context()
        stage.create()
        cleanup.callback(stage.close)
        _author_scene(stage)
        # The physics-triggered participant runs an ideal and a noisy IMU provider, which both claim the IMU schema,
        # so each of its IMUs names its provider: the token selects the model.
        slow_product = _define_imu(stage, SLOW_IMU, SLOW_IMU_RATE, provider="imu_ideal")
        imu_product = _define_imu(stage, IMU, IMU_RATE, filter_widths=IMU_FILTER_WIDTHS, provider="imu_noisy")
        # The fast IMU belongs to the second participant, which serves host 1.
        fast_product = _define_imu(stage, FAST_IMU, FAST_IMU_RATE, host=FAST_HOST)
        products = [slow_product, imu_product, fast_product]
        stage.finalize()

        valid_samples = 0
        simulation = None
        try:
            simulation = make_simulation(
                stage.stage_id, startup_timeout_ns=TIMEOUT_NS, activation_timeout_ns=TIMEOUT_NS
            )
            with simulation:
                simulation.create()

                # 3. Attach the participants, physics first. Each runs on its own thread, paced by the
                #    orchestrator. Physics triggers the first sensor participant each time it publishes, and that
                #    participant serves the IMUs at or below the physics rate. The second runs at its own 200 Hz,
                #    after physics, for the IMU faster than physics. A provider serves one participant, so each
                #    participant gets its own; all read rigid bodies through `stage`. Each participant discovers the
                #    enabled RenderProducts of its host on the stage: the first serves host 0, the default, and the
                #    second host 1, which the fast IMU's product authors.
                imus = make_participant(
                    context=stage,
                    rate=None,  # attached reactively, triggered by physics
                    name="isaacsim.example.imu",
                    providers={
                        "imu_ideal": make_physics_provider(models=[Imu()]),
                        "imu_noisy": make_physics_provider(models=[NoisyImu(**NOISE)]),
                    },
                )
                fast_imus = make_participant(
                    context=stage,
                    rate=RationalRate(*FAST_IMU_RATE),
                    name="isaacsim.example.fast_imu",
                    host=FAST_HOST,
                    providers={PROVIDER_TOKEN: make_physics_provider(models=[Imu()])},
                )
                simulation.attach_participant("physics", physics, position=1)
                simulation.attach_participant(
                    "ovsensors", imus, position=2, reactive=True, trigger_producers=["physics"]
                )
                simulation.attach_participant("ovsensors_fast", fast_imus, position=3)

                # 4. Advance simulation time and read the IMUs. Each `step()` blocks until the interval has
                #    passed; the reads then see the latest value every participant wrote.
                try:
                    for _ in range(REPORTS):
                        simulation.step(REPORT_INTERVAL_NS)
                        valid_samples += _print_samples(stage, products)
                    # The cube has landed, so its ideal 200 Hz IMU reads the gravity reaction, +9.81 m/s^2 up.
                    sample = _read_sample(stage, fast_product)
                    if sample is None:
                        raise RuntimeError("The cube's 200 Hz IMU has no valid sample.")
                    _, force, _ = sample
                    print(f"The cube's 200 Hz IMU at rest reads {force[2]:.2f} m/s^2 up (specific force z).")
                finally:
                    simulation.stop()
        finally:
            # Release the simulation, which borrows `stage`, before `stage` closes, also when the run failed.
            simulation = None
    print(f"Read {valid_samples} valid IMU samples from {len(products)} IMUs.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--engine", choices=ENGINES, default=DEFAULT_ENGINE, help="physics engine (default: physx)")
    arguments = parser.parse_args()
    try:
        main(arguments.engine)
    except KeyboardInterrupt:
        raise SystemExit(130) from None
