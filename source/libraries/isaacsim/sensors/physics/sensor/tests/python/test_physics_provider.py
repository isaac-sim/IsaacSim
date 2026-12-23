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
"""Tests for the physics provider and its sensor models, and a participant that takes the provider.

A bad configuration is refused when the model, the provider or the participant is created, not at the first step.
"""

import math
import sys
from collections.abc import Iterator, Mapping

# Isaac Sim's native libraries first: they need Isaac Sim's OpenUSD build loaded before any other.
import isaacsim.usd.ovstage  # noqa: F401
import pytest
from isaacsim.common.exceptions import StatusCode, StatusError
from isaacsim.common.interfaces import IParticipant, RationalRate
from isaacsim.context.local import make_local_context
from isaacsim.sensors.interfaces import SensorModel, SensorProvider
from isaacsim.sensors.participant import make_participant
from isaacsim.sensors.physics.sensor import PROVIDER_TOKEN, Contact, Imu, JointState, NoisyImu, make_physics_provider

GRAVITY = [0.0, 0.0, -9.81]


@pytest.fixture
def context():
    """A local context that serves no stage: enough to build a participant, which reads nothing until it runs."""
    return make_local_context()


def _make(context, **overrides):
    arguments = {
        "context": context,
        "rate": RationalRate(60, 1),
        "name": "test.imu",
    }
    arguments.update(overrides)
    if "providers" not in arguments:
        models = [Imu(gravity=GRAVITY)]
        # Made without a context or a name, the provider reads through the participant's context, named by its token.
        arguments["providers"] = {PROVIDER_TOKEN: make_physics_provider(models=models)}
    return make_participant(**arguments)


def test_the_default_models_make_an_available_provider(context):
    provider = make_physics_provider(context, "test.imu")
    assert isinstance(provider, SensorProvider)
    assert provider.available


def test_models_are_sensor_models_that_name_their_schemas():
    for model in (Imu(), Imu(gravity=GRAVITY), NoisyImu(), JointState(), Contact()):
        assert isinstance(model, SensorModel)
    assert Imu().schema == "IsaacImuSensorAPI"
    assert NoisyImu(linear_acceleration_stddev=0.2, angular_velocity_stddev=0.02, seed=1).schema == (
        "IsaacImuSensorAPI"
    )
    assert JointState().schema == "IsaacJointStateSensorAPI"
    assert Contact().schema == "IsaacContactSensorAPI"


def test_the_imu_reads_back_its_gravity():
    assert Imu().gravity is None
    assert Imu(gravity=GRAVITY).gravity == (0.0, 0.0, -9.81)
    assert Imu(gravity=(1.0, 2.0, 3.0)).gravity == (1.0, 2.0, 3.0)


def test_the_noisy_imu_reads_back_its_settings():
    default = NoisyImu()
    assert default.linear_acceleration_stddev == 0.0
    assert default.angular_velocity_stddev == 0.0
    assert default.seed == 0
    assert default.gravity is None
    noisy = NoisyImu(linear_acceleration_stddev=0.2, angular_velocity_stddev=0.02, seed=7, gravity=GRAVITY)
    assert noisy.linear_acceleration_stddev == 0.2
    assert noisy.angular_velocity_stddev == 0.02
    assert noisy.seed == 7
    assert noisy.gravity == (0.0, 0.0, -9.81)


def test_model_settings_are_read_only():
    with pytest.raises(AttributeError):
        Imu().gravity = (0.0, 0.0, 0.0)
    with pytest.raises(AttributeError):
        NoisyImu().seed = 1
    with pytest.raises(AttributeError):
        JointState().schema = "OtherAPI"
    with pytest.raises(AttributeError):
        Contact().schema = "OtherAPI"


def test_models_take_keyword_arguments_only():
    with pytest.raises(TypeError):
        Imu(GRAVITY)
    with pytest.raises(TypeError):
        NoisyImu(0.2)
    with pytest.raises(TypeError):
        JointState("OtherAPI")
    with pytest.raises(TypeError):
        Contact("OtherAPI")


@pytest.mark.parametrize("model_type", [Imu, NoisyImu, JointState, Contact])
def test_models_cannot_be_subclassed(model_type):
    with pytest.raises(TypeError):
        type("Custom", (model_type,), {})


def test_chosen_models_make_a_provider(context):
    noisy = NoisyImu(linear_acceleration_stddev=0.2, angular_velocity_stddev=0.02, seed=1, gravity=GRAVITY)
    assert make_physics_provider(context, "test.imu", models=[noisy, JointState(), Contact()]).available
    assert make_physics_provider(context, "test.noisy", models=[NoisyImu(seed=2)]).available


def test_one_model_serves_several_providers(context):
    imu = Imu(gravity=GRAVITY)
    first = make_physics_provider(context, "test.first", models=[imu])
    second = make_physics_provider(context, "test.second", models=[imu])
    assert first.available and second.available


@pytest.mark.parametrize(
    ("make", "message"),
    [
        (lambda: Imu(gravity=[0.0, 0.0, math.nan]), "finite"),
        (lambda: Imu(gravity=[math.inf, 0.0, 0.0]), "finite"),
        (lambda: NoisyImu(gravity=[0.0, math.inf, 0.0]), "finite"),
        (lambda: NoisyImu(linear_acceleration_stddev=-0.1), "standard deviations"),
        (lambda: NoisyImu(angular_velocity_stddev=-0.1), "standard deviations"),
        (lambda: NoisyImu(linear_acceleration_stddev=math.nan), "standard deviations"),
        (lambda: NoisyImu(angular_velocity_stddev=math.nan), "standard deviations"),
        (lambda: NoisyImu(angular_velocity_stddev=math.inf), "standard deviations"),
    ],
)
def test_bad_model_configuration_is_refused(make, message):
    with pytest.raises(ValueError, match=message):
        make()


@pytest.mark.parametrize("gravity", [[0.0, 0.0], [0.0, 0.0, -9.81, 0.0]])
def test_a_gravity_of_the_wrong_length_is_refused(gravity):
    with pytest.raises(TypeError):
        Imu(gravity=gravity)
    with pytest.raises(TypeError):
        NoisyImu(gravity=gravity)


@pytest.mark.parametrize("seed", [0, 2**64 - 1])
def test_every_64_bit_seed_is_accepted(seed):
    assert NoisyImu(seed=seed).seed == seed


@pytest.mark.parametrize("seed", [-1, 2**64])
def test_a_seed_outside_64_bits_is_refused(seed):
    with pytest.raises(TypeError):
        NoisyImu(seed=seed)


@pytest.mark.parametrize(
    ("overrides", "message"),
    [
        ({"models": []}, "no sensor models"),
        ({"models": [Imu(), None]}, "missing"),
        ({"models": [Imu(), NoisyImu()]}, "two sensor models serve the IsaacImuSensorAPI schema"),
        ({"models": [JointState(), JointState()]}, "two sensor models serve the IsaacJointStateSensorAPI schema"),
    ],
)
def test_bad_provider_configuration_is_refused(context, overrides, message):
    arguments = {"context": context, "name": "test.imu"}
    arguments.update(overrides)
    with pytest.raises(StatusError, match=message) as raised:
        make_physics_provider(**arguments)
    assert raised.value.code == StatusCode.INVALID_ARGUMENT


def test_models_must_be_sensor_models(context):
    with pytest.raises(TypeError):
        make_physics_provider(context, "test.imu", models=["IsaacImuSensorAPI"])


def test_a_participant_takes_the_provider(context):
    provider = make_physics_provider(context, "test.imu")
    assert isinstance(_make(context, providers={"physics": provider}), IParticipant)
    assert not provider.available


@pytest.mark.skipif(sys.implementation.name != "cpython", reason="relies on CPython reference counting")
def test_provider_values_stay_alive_through_argument_conversion(context) -> None:
    # sys.getrefcount is CPython-specific: the strong reference that the binding keeps to the converted provider is
    # what raises its count above the one measured at lookup.
    provider = None
    references_at_lookup = 0

    class Providers(Mapping[str, SensorProvider]):
        def __iter__(self) -> Iterator[str]:
            return iter(("physics",))

        def __len__(self) -> int:
            return 1

        def __getitem__(self, token: str) -> SensorProvider:
            nonlocal provider, references_at_lookup
            if token != "physics":
                raise KeyError(token)
            provider = make_physics_provider(context, "test.imu")
            # Hold one reference so the test can safely inspect the handle after conversion.
            references_at_lookup = sys.getrefcount(provider)
            return provider

    class RowLimit:
        def __index__(self) -> int:
            # The binding has converted the mapping by the time it converts this last argument.
            assert provider is not None and sys.getrefcount(provider) > references_at_lookup
            return 0

    assert isinstance(_make(context, providers=Providers(), max_merged_row_bytes=RowLimit()), IParticipant)
    assert provider is not None and not provider.available


def test_a_taken_provider_cannot_serve_another_participant(context):
    provider = make_physics_provider(context, "test.imu")
    _make(context, providers={"physics": provider})
    fresh = make_physics_provider(context, "test.other")
    with pytest.raises(StatusError, match="the provider physics is not available"):
        _make(context, providers={"other": fresh, "physics": provider})
    # The refused call takes no provider.
    assert fresh.available


def test_a_missing_provider_is_refused_and_none_is_taken(context):
    provider = make_physics_provider(context, "test.imu")
    with pytest.raises(StatusError, match="the provider b is None"):
        _make(context, providers={"a": provider, "b": None})
    assert provider.available


def test_a_provider_refusal_without_a_name_names_the_sensor_participant(context):
    provider = make_physics_provider(context, "test.imu")
    with pytest.raises(StatusError, match="^sensor participant: the provider b is None"):
        _make(context, name="", providers={"a": provider, "b": None})
    assert provider.available


def test_one_provider_under_two_tokens_is_refused_and_not_taken(context):
    provider = make_physics_provider(context, "test.imu")
    with pytest.raises(StatusError, match="passed under another token"):
        _make(context, providers={"a": provider, "b": provider})
    assert provider.available


@pytest.mark.parametrize(
    ("overrides", "message"),
    [
        ({"name": ""}, "name"),
    ],
)
def test_a_refused_participant_still_takes_the_providers(context, overrides, message):
    provider = make_physics_provider(context, "test.imu")
    with pytest.raises(StatusError, match=message):
        _make(context, providers={"physics": provider}, **overrides)
    assert not provider.available


def test_an_empty_token_is_refused(context):
    with pytest.raises(StatusError, match="token is empty"):
        _make(context, providers={"": make_physics_provider(context, "test.imu")})


def test_the_merged_row_limit_is_set_at_construction(context):
    assert isinstance(_make(context, max_merged_row_bytes=0), IParticipant)
    assert isinstance(_make(context, max_merged_row_bytes=1 << 20), IParticipant)
    with pytest.raises(TypeError):
        _make(context, max_merged_row_bytes=-1)


def test_missing_participant_context_is_refused(context):
    provider = make_physics_provider(context, "test.imu")
    with pytest.raises(StatusError, match="^sensor participant: no simulation data context"):
        _make(None, providers={"physics": provider})
    # The participant took the provider before it refused the call.
    assert not provider.available


def test_a_participant_without_a_rate_attached_at_a_fixed_rate_fails_the_run():
    """A participant made with rate=None has no fixed-rate schedule, so a fixed-rate attachment fails the run."""
    from isaacsim.simulation import make_simulation

    context = make_local_context()
    try:
        context.create()
        context.finalize()
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("sensors", _make(context, rate=None), position=1)
            with pytest.raises(StatusError) as failed:
                simulation.step(100_000_000)
            assert failed.value.code == StatusCode.PRECONDITION_FAILED
            assert "can only be attached reactively" in str(failed.value)
    finally:
        context.close()


@pytest.mark.parametrize("reactive", [False, True])
def test_an_imu_at_its_bodys_origin_is_created_and_samples_during_a_run(reactive, capfd):
    """Create an IMU in the participant's initialization while a simulation runs, over a local context and PhysX.

    The authoring API stores an identity local matrix on the IMU prim, which the mount check reads. Attached
    reactively, triggered by physics, the participant needs no rate. An IMU without a provider token is not served,
    and the participant warns about it once.
    """
    pytest.importorskip("isaacsim.physics_engines.physx")
    import numpy as np
    from isaacsim.client.prims.physics import ColliderBody, RigidBody
    from isaacsim.client.prims.physics_scenes import PhysicsScene
    from isaacsim.client.prims.sensors.physics import ImuSensor
    from isaacsim.client.prims.shapes import Cube
    from isaacsim.client.stage import Stage
    from isaacsim.common import logging
    from isaacsim.physics.manager import PhysicsManager, make_physics
    from isaacsim.sensors.outputs import read_output_frames
    from isaacsim.simulation import make_simulation

    manager = PhysicsManager.get_instance()
    previous = [name for name, active in manager.get_registered_physics_engines() if active]
    assert manager.switch_physics_engine("physx")
    physics = make_physics()
    context = make_local_context()
    try:
        context.create()
        Stage(context).define_prim("/World")
        Cube.define(context, ["/World/Cube"], sizes=1.0).set_local_poses(translations=[[0.0, 0.0, 10.0]])
        PhysicsScene.define(context, "/World/PhysicsScene").set_gravities(GRAVITY)
        ColliderBody.apply(context, ["/World/Cube"])
        RigidBody.apply(context, ["/World/Cube"], masses=[[1.0]])
        imu = ImuSensor.define(context, ["/World/Cube/Imu"])
        imu.set_frame_rates(RationalRate(60))
        product = imu.get_render_products().paths[0]
        untokened = ImuSensor.define(context, ["/World/Cube/Untokened"], provider=None).get_render_products().paths[0]
        context.finalize()
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("physics", physics, position=1)
            if reactive:
                sensors = _make(context, rate=None)
                simulation.attach_participant(
                    "sensors", sensors, position=2, reactive=True, trigger_producers=["physics"]
                )
            else:
                simulation.attach_participant("sensors", _make(context), position=2)
            flush = logging.GlobalLoggingConfig()
            flush.standard_stream_flush = True
            assert logging.configure_global(flush) is logging.ConfigureResult.SUCCESS
            try:
                simulation.step(100_000_000)
                logging.flush()
                output = capfd.readouterr()
            finally:
                flush.standard_stream_flush = False
                assert logging.configure_global(flush) is logging.ConfigureResult.SUCCESS
            missing = f"sensor {untokened} is not served (missing provider token)"
            assert (output.out + output.err).count(missing) == 1
            frame = read_output_frames(context, [f"{product}/SpecificForce"]).frames[0]
            assert frame.valid, frame.status
            # The falling cube carries the IMU, so it measures no specific force.
            assert np.all(np.abs(frame.field().numpy().reshape(-1)) < 0.1), frame.field().numpy()
            simulation.stop()
    finally:
        physics.close()
        if context.stage_id != -1:
            context.close()
        # Leave the engine selection as the test found it, for the tests after it in this process.
        if len(previous) == 1 and previous != ["physx"]:
            manager.switch_physics_engine(previous[0])
