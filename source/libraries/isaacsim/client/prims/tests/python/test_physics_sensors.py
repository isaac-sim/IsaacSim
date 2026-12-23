# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Validate physics sensor authoring on OpenUSD and OVStage."""

from __future__ import annotations

import subprocess
import sys
from collections.abc import Iterator
from pathlib import Path

import numpy as np
import pytest
from isaacsim.client.prims import Prim, Xform
from isaacsim.client.prims.render import RenderProduct, RenderVar
from isaacsim.client.prims.sensors import Sensor
from isaacsim.client.prims.sensors.physics import (
    ContactSensor,
    ImuSensor,
    JointStateSensor,
    PhysicsSensor,
    RaycastSensor,
)
from isaacsim.client.prims.sensors.rendered import LidarSensor
from isaacsim.common.exceptions import StatusError
from isaacsim.common.interfaces import RationalRate
from isaacsim.context.usd import Backend, UsdContext, make_usd_context
from isaacsim_test import SIMULATION_STAGE_HEADER


@pytest.fixture(params=[Backend.OPENUSD, Backend.OVSTAGE])
def context(request: pytest.FixtureRequest) -> Iterator[UsdContext]:
    """Provide a created stage for each backend.

    Args:
        request: Parameterized backend selection.

    Yields:
        Created simulation context, closed after the test.
    """
    stage = make_usd_context(request.param)
    stage.create()
    try:
        yield stage
    finally:
        stage.close()


@pytest.mark.parametrize("wrapper", [ContactSensor, ImuSensor, JointStateSensor, RaycastSensor])
def test_create_wrap_and_shared_configuration(
    context: UsdContext, wrapper: type[ContactSensor] | type[ImuSensor] | type[RaycastSensor]
) -> None:
    """Validate model membership, wrapping, shared attributes, and rejected creation paths.

    Args:
        context: Empty simulation context.
        wrapper: Physics sensor class under test.
    """
    sensors = wrapper.define(context, ["/Sensors/A", "/Sensors/B"])
    assert isinstance(sensors, PhysicsSensor)
    assert isinstance(sensors, Sensor)
    assert isinstance(sensors, Xform)
    assert sensors.get_type_name() == [f"Isaac{wrapper.__name__}"] * 2
    assert sensors.is_a("OmniSensor").numpy().all()
    assert sensors.is_a("Xformable").numpy().all()
    products = sensors.get_render_products()
    assert products.paths == ["/Sensors/A/RenderProduct", "/Sensors/B/RenderProduct"]
    assert products.get_camera_paths() == sensors.paths
    np.testing.assert_array_equal(products.get_resolutions().numpy(), [[640, 480], [640, 480]])
    expected = {
        ContactSensor: (["ForceMagnitude", "InContact"], ["float", "bool"]),
        ImuSensor: (["SpecificForce", "AngularVelocity", "Orientation"], ["float3", "float3", "float4"]),
        JointStateSensor: (["Positions", "Velocities", "Efforts"], ["float", "float", "float"]),
        RaycastSensor: (["PointCloud"], ["float3"]),
    }
    names, types = expected[wrapper]
    assert products.get_ordered_var_paths() == [[f"{path}/{name}" for name in names] for path in products.paths]
    variables = sensors.get_render_vars()
    assert variables.get_source_names() == names * 2
    assert variables.get_data_types() == types * 2
    assert variables.get_source_types() == ["raw"] * (len(names) * 2)
    if wrapper is RaycastSensor:
        assert variables.has_api("RenderVarChannelsAPI").numpy().all()
        assert variables.get_attribute_values("channels") == [["Coordinates", "Distance", "Flags", "HitNormal"]] * 2
    else:
        assert not variables.has_api("RenderVarChannelsAPI").numpy().any()
    assert sensors.get_model_schemas() == [f"Isaac{wrapper.__name__}API"] * 2
    assert sensors.has_api("OmniSensorAPI").numpy().all()
    sensors.set_frame_rates(RationalRate(30000, 1001))
    sensors.set_local_poses(translations=np.array([[1.0, 2.0, 3.0]]))
    assert sensors.get_frame_rates() == [RationalRate(30000, 1001)] * 2
    before = context.export_to_string() if context.backend == Backend.OPENUSD else None
    assert wrapper(context, sensors.paths).paths == sensors.paths
    if before is not None:
        assert context.export_to_string() == before
    with pytest.raises(ValueError):
        wrapper.define(context, ["/New", "/Sensors/A"])
    assert not Prim.resolve_paths(context, "/New", raise_on_mixed_paths=False)[0]
    # The native type wrapper must not silently interpret another physics model.
    other = ImuSensor if wrapper is ContactSensor else ContactSensor
    with pytest.raises(ValueError):
        other(context, sensors.paths)
    sensors.apply_api("IsaacImuSensorAPI" if wrapper is ContactSensor else "IsaacContactSensorAPI")
    with pytest.raises(ValueError):
        wrapper(context, sensors.paths)


@pytest.mark.parametrize("wrapper", [ContactSensor, ImuSensor, JointStateSensor, RaycastSensor])
def test_custom_products_and_nonmutating_wrapping(
    context: UsdContext, wrapper: type[ContactSensor] | type[ImuSensor] | type[RaycastSensor]
) -> None:
    """Create separate products, validate associations, and keep wrapping nonmutating.

    Args:
        context: Empty simulation context.
        wrapper: Physics sensor class under test.
    """
    paths = ["/Sensors/A", "/Sensors/B"]
    product_paths = ["/Products/A", "/Products/B"]
    sensors = wrapper.define(context, paths, product_paths=product_paths)
    assert sensors.get_render_products().paths == product_paths
    before = context.export_to_string() if context.backend == Backend.OPENUSD else None
    wrapped = wrapper(context, paths, product_paths=product_paths)
    assert wrapped.get_render_products().get_camera_paths() == paths
    if before is not None:
        assert context.export_to_string() == before
    products = sensors.get_render_products()
    products.set_camera_paths(paths[::-1])
    with pytest.raises(ValueError, match="camera targets"):
        sensors.get_render_products()
    # Product validation is deferred so older sensor assets still wrap.
    assert wrapper(context, paths).paths == paths
    with pytest.raises(RuntimeError):
        wrapper(context, paths).get_render_products()


def test_contact_validation_and_indexing(context: UsdContext) -> None:
    """Verify contact updates and reject invalid bounds before writing.

    Args:
        context: Empty simulation context.
    """
    sensors = ContactSensor.define(context, ["/A", "/B"])
    sensors.set_thresholds(np.array([0.1, 100.0]))
    sensors.set_thresholds(np.array([0.5, 20.0]), indices=np.array([1]))
    sensors.set_radii(np.array([[-1.0], [0.2]]))
    np.testing.assert_allclose(sensors.get_thresholds().numpy(), [[0.1, 100], [0.5, 20]])
    np.testing.assert_allclose(sensors.get_radii().numpy(), [[-1], [0.2]])
    before = context.export_to_string() if context.backend == Backend.OPENUSD else None
    for values in ([1.0, 0.0], [-1.0, 2.0], [0, np.inf], [0, np.nan]):
        with pytest.raises(ValueError):
            sensors.set_thresholds(np.array(values))
    for radius in (-2, -0.5, np.nan, np.inf):
        with pytest.raises(ValueError, match="'radii'"):
            sensors.set_radii(np.array([radius]))
    with pytest.raises(ValueError, match="'thresholds'"):
        sensors.set_thresholds(np.array([1.0, 0.0]))
    if before is not None:
        assert context.export_to_string() == before
    # descriptive keyword names
    sensors.set_thresholds(thresholds=np.array([0.2, 30.0]), indices=np.array([0]))
    sensors.set_radii(radii=np.array([0.5]), indices=np.array([0]))
    sensors.set_frame_rates(frame_rates=RationalRate(60))
    np.testing.assert_allclose(sensors.get_thresholds(indices=np.array([0])).numpy(), [[0.2, 30]])
    np.testing.assert_allclose(sensors.get_radii(indices=np.array([0])).numpy(), [[0.5]])
    assert sensors.get_frame_rates() == [RationalRate(60)] * 2


def test_model_requires_physics_and_sensor_apis(context: UsdContext) -> None:
    """Reject a physics model that lacks the shared physics sensor API.

    Args:
        context: Empty simulation context.
    """
    sensors = ContactSensor.define(context, "/A")
    sensors.remove_api("IsaacPhysicsSensorAPI")
    if "IsaacPhysicsSensorAPI" in sensors.get_applied_schemas()[0]:
        pytest.skip("The backend composes IsaacPhysicsSensorAPI from the prim type")
    with pytest.raises(ValueError, match="IsaacPhysicsSensorAPI and OmniSensorAPI on the prim at '/A'"):
        ContactSensor(context, "/A")


def test_imu_filter_widths(context: UsdContext) -> None:
    """Verify batched integer filter widths and validation.

    Args:
        context: Empty simulation context.
    """
    sensors = ImuSensor.define(context, ["/A", "/B"])
    sensors.set_filter_widths(np.array([1, 2, 3]))
    sensors.set_filter_widths(np.array([4, 5, 6]), indices=np.array([0]))
    np.testing.assert_array_equal(sensors.get_filter_widths().numpy(), [[4, 5, 6], [1, 2, 3]])
    before = context.export_to_string() if context.backend == Backend.OPENUSD else None
    for values in ([0, 1, 1], [1, 1.5, 1], [1, 1, np.nan], [1, 2**31, 1]):
        with pytest.raises(ValueError, match="'filter_widths'"):
            sensors.set_filter_widths(np.array(values))
    if before is not None:
        assert context.export_to_string() == before
    sensors.set_filter_widths(filter_widths=np.array([7, 8, 9]), indices=np.array([1]))
    np.testing.assert_array_equal(sensors.get_filter_widths(indices=np.array([1])).numpy(), [[7, 8, 9]])


def test_raycast_patterns(context: UsdContext) -> None:
    """Verify per-sensor ray patterns and reject invalid rays before writing.

    Args:
        context: Empty simulation context.
    """
    sensors = RaycastSensor.define(context, ["/A", "/B"])
    origins = np.array([[0, 0, 0], [0, 1, 0]], dtype=np.float32)
    directions = np.array([[1, 0, 0], [2, 0, 0]], dtype=np.float32)
    sensors.set_rays(origins, directions, time_offsets=np.array([0, 0.01]))
    sensors.set_rays(origins[:1], directions[:1], indices=np.array([1]))
    np.testing.assert_array_equal(sensors.get_attribute_values("numRays").numpy(), [[2], [1]])
    arrays = [sensors.get_attribute_values("rayOrigins", indices=np.array([i])).numpy() for i in range(2)]
    assert [a.shape for a in arrays] == [(1, 2, 3), (1, 1, 3)]
    np.testing.assert_array_equal(arrays[0][0], origins)
    sensors.set_ranges(np.array([[0.1, 10.0], [0.2, 20.0]]))
    np.testing.assert_allclose(sensors.get_ranges().numpy(), [[0.1, 10], [0.2, 20]])
    sensors.set_output_frames(["SENSOR", "WORLD"])
    assert sensors.get_attribute_values("outputFrameOfReference") == ["SENSOR", "WORLD"]
    assert sensors.get_output_frames() == ["SENSOR", "WORLD"]
    assert sensors.get_output_frames(indices=np.array([1])) == ["WORLD"]
    sensors.set_output_frames(output_frames="WORLD", indices=np.array([0]))
    sensors.set_ranges(ranges=np.array([0.1, 10.0]), indices=np.array([1]))
    assert sensors.get_output_frames() == ["WORLD", "WORLD"]
    np.testing.assert_allclose(sensors.get_ranges().numpy(), [[0.1, 10], [0.1, 10]])
    before = context.export_to_string() if context.backend == Backend.OPENUSD else None
    for bad_origins, bad_directions, offsets in (
        (origins, directions[:1], None),
        (origins, np.zeros((2, 3)), None),
        (origins, directions, np.array([0.1])),
        (origins, directions, np.array([0.1, np.nan])),
        (np.empty((0, 3)), np.empty((0, 3)), None),
    ):
        with pytest.raises(ValueError):
            sensors.set_rays(bad_origins, bad_directions, time_offsets=offsets)
    with pytest.raises(ValueError, match="'output_frames'"):
        sensors.set_output_frames("BODY")
    with pytest.raises(ValueError, match="'directions'"):
        sensors.set_rays(origins, np.zeros((2, 3)))
    if before is not None:
        assert context.export_to_string() == before


@pytest.mark.parametrize("wrapper", [ContactSensor, ImuSensor])
def test_legacy_period_has_no_effect(
    context: UsdContext, wrapper: type[ContactSensor] | type[ImuSensor] | type[RaycastSensor]
) -> None:
    """Keep a period value, which no schema defines, independent of frame-rate authoring.

    Args:
        context: Empty simulation context.
        wrapper: Physics sensor class under test.
    """
    sensors = wrapper.define(context, "/Sensor")
    sensors.create_attribute("sensorPeriod", "float")
    sensors.set_attribute_values("sensorPeriod", np.array([999.0]))
    sensors.set_frame_rates(RationalRate(60))
    assert sensors.get_frame_rates() == [RationalRate(60)]
    np.testing.assert_array_equal(sensors.get_attribute_values("sensorPeriod").numpy(), [[999]])
    sensors.set_attribute_values("sensorPeriod", np.array([0.0]))
    assert wrapper(context, "/Sensor").get_model_schemas() == sensors.get_model_schemas()
    assert sensors.get_frame_rates() == [RationalRate(60)]


@pytest.mark.parametrize("wrapper", [ContactSensor, ImuSensor, JointStateSensor, RaycastSensor])
def test_legacy_enabled_has_no_effect(
    context: UsdContext, wrapper: type[ContactSensor] | type[ImuSensor] | type[RaycastSensor]
) -> None:
    """Preserve an enabled value, which no schema defines, without using it for sensor configuration.

    Args:
        context: Empty simulation context.
        wrapper: Physics sensor class under test.
    """
    sensor = wrapper.define(context, "/Sensor")
    sensor.set_frame_rates(RationalRate(60))
    sensor.create_attribute("enabled", "bool")
    for enabled in (False, True):
        sensor.set_attribute_values("enabled", np.array([enabled]))
        wrapped = wrapper(context, "/Sensor")
        assert wrapped.get_model_schemas() == [f"Isaac{wrapper.__name__}API"]
        assert wrapped.get_render_products().get_camera_paths() == ["/Sensor"]
        assert wrapped.get_frame_rates() == [RationalRate(60)]
        np.testing.assert_array_equal(wrapped.get_attribute_values("enabled").numpy(), [[enabled]])
    assert not hasattr(sensor, "set_enabled")
    assert not hasattr(sensor, "get_enabled")


@pytest.mark.parametrize("typed", [False, True])
def test_population_resolves_physics_and_common_defaults(context: UsdContext, typed: bool, tmp_path: Path) -> None:
    """Populate composed defaults through each backend without Python schema registration.

    The contact and IMU prims also author sensorPeriod and enabled, which no schema defines, so this checks that the
    asset opens from its file, its sensors wrap, and the values stay readable.

    Args:
        context: Empty simulation context.
        typed: Whether the asset uses the retained sensor type names.
        tmp_path: Directory for the asset.
    """
    context.close()
    asset = SIMULATION_STAGE_HEADER + """    def OmniSensor "Contact" (prepend apiSchemas = ["IsaacContactSensorAPI"]) {
        float sensorPeriod = 0.01
        bool enabled = false
        float radius = 0.25
    }
    def OmniSensor "Imu" (prepend apiSchemas = ["IsaacImuSensorAPI"]) {
        bool enabled = true
        float sensorPeriod = 0.0166
        int linearAccelerationFilterWidth = 10
    }
    def OmniSensor "JointState" (prepend apiSchemas = ["IsaacJointStateSensorAPI"]) {}
    def OmniSensor "Raycast" (prepend apiSchemas = ["IsaacRaycastSensorAPI"]) {}
    """
    if typed:
        for model in ("Contact", "Imu", "JointState", "Raycast"):
            asset = asset.replace(
                f'OmniSensor "{model}" (prepend apiSchemas = ["Isaac{model}SensorAPI"])',
                f'Isaac{model}Sensor "{model}"',
            )
    path = tmp_path / "sensors.usda"
    path.write_text(asset)
    context.create(str(path))
    for model, wrapper in (
        ("Contact", ContactSensor),
        ("Imu", ImuSensor),
        ("JointState", JointStateSensor),
        ("Raycast", RaycastSensor),
    ):
        sensor = wrapper(context, "/" + model)
        assert sensor.get_type_name() == [f"Isaac{model}Sensor" if typed else "OmniSensor"]
        assert sensor.get_model_schemas() == [f"Isaac{model}SensorAPI"]
        assert sensor.is_a("OmniSensor").numpy().all()
        assert sensor.has_api("OmniSensorAPI").numpy().all()
        with pytest.raises(RuntimeError):
            sensor.get_render_products()

    contact = ContactSensor(context, "/Contact")
    np.testing.assert_array_equal(contact.get_radii().numpy(), [[0.25]])
    np.testing.assert_allclose(contact.get_attribute_values("sensorPeriod").numpy(), [[0.01]])
    np.testing.assert_allclose(contact.get_thresholds().numpy(), [[0.01, 100000]])
    assert contact.get_frame_rates() == [None]
    np.testing.assert_array_equal(contact.get_attribute_values("enabled").numpy(), [[False]])
    imu = ImuSensor(context, "/Imu")
    np.testing.assert_array_equal(imu.get_filter_widths().numpy(), [[10, 1, 1]])
    np.testing.assert_allclose(imu.get_attribute_values("sensorPeriod").numpy(), [[0.0166]], rtol=1e-6)
    np.testing.assert_array_equal(imu.get_attribute_values("enabled").numpy(), [[True]])
    raycast = RaycastSensor(context, "/Raycast")
    np.testing.assert_allclose(raycast.get_ranges().numpy(), [[0.4, 100]])
    np.testing.assert_array_equal(raycast.get_attribute_values("rayDirections").numpy(), [[[1, 0, 0]]])
    np.testing.assert_array_equal(raycast.get_attribute_values("numRays").numpy(), [[1]])
    # New sensors author neither removed attribute, and the schemas give them no fallback.
    new = ContactSensor.define(context, "/NewContact")
    for name in ("sensorPeriod", "enabled"):
        with pytest.raises(StatusError):
            new.get_attribute_values(name)


@pytest.mark.parametrize(
    ("wrapper", "outputs", "channels", "types"),
    [
        (
            ContactSensor,
            ["Contacts", "InContact"],
            {"Contacts": ["Normal", "Impulse", "Position"]},
            ["float3", "bool"],
        ),
        (ImuSensor, ["Orientation", "CoordinateAcceleration"], {}, ["float4", "float3"]),
        (JointStateSensor, ["Efforts", "Positions"], {}, ["float", "float"]),
        (
            RaycastSensor,
            ["PointCloud"],
            {"PointCloud": ["ObjectId", "Flags", "OriginWorld", "EndPointWorld"]},
            ["float3"],
        ),
    ],
)
def test_selected_outputs(
    context: UsdContext, wrapper: type, outputs: list[str], channels: dict[str, list[str]], types: list[str]
) -> None:
    """Preserve selected output and channel order for each sensor in a batch.

    Args:
        context: Empty stage.
        wrapper: Sensor class.
        outputs: Ordered measurement names.
        channels: Selected channels by output.
        types: Expected USD data types.
    """
    sensors = wrapper.define(
        context,
        ["/A", "/B"],
        product_paths=["/Products/A", "/Products/B"],
        outputs=outputs,
        output_channels=channels,
    )
    variables = sensors.get_render_vars()
    assert variables.get_source_names() == outputs * 2
    assert variables.get_data_types() == types * 2
    for source, selected in channels.items():
        composite = sensors.get_render_vars(source)
        assert composite.has_api("RenderVarChannelsAPI").numpy().all()
        assert composite.get_attribute_values("channels") == [selected] * 2
    assert (
        wrapper(context, sensors.paths, product_paths=sensors.get_render_products().paths).get_render_vars().paths
        == variables.paths
    )
    with pytest.raises(ValueError, match="No associated render variables match"):
        sensors.get_render_vars("Unknown")


def test_default_contact_channels(context: UsdContext) -> None:
    """Select all contact channels when no override is supplied.

    Args:
        context: Empty stage.
    """
    sensor = ContactSensor.define(context, "/Contact", outputs=["Contacts"])
    assert sensor.get_render_vars().get_attribute_values("channels") == [["Position", "Normal", "Impulse"]]


@pytest.mark.parametrize("channel", ["Object0Id", "Object1Id"])
def test_contact_object_identifiers_are_not_channels(context: UsdContext, channel: str) -> None:
    """Reject the body identifiers, which a contact sensor does not report.

    Args:
        context: Empty stage.
        channel: Identifier channel name.
    """
    with pytest.raises(ValueError, match="Unsupported channel"):
        ContactSensor.define(context, "/Contact", outputs=["Contacts"], output_channels={"Contacts": [channel]})


def test_render_var_accessor_uses_current_relationships(context: UsdContext) -> None:
    """Read current product relationships and reject missing or invalid variables.

    Args:
        context: Empty stage.
    """
    sensors = ContactSensor.define(context, ["/A", "/B"])
    products = sensors.get_render_products()
    custom = RenderVar.define(context, "/Custom")
    custom.set_source_names("CustomForce")
    products.set_ordered_var_paths([["/Custom", "/A/RenderProduct/InContact"], ["/Custom"]])
    assert sensors.get_render_vars().paths == ["/Custom", "/A/RenderProduct/InContact"]
    assert sensors.get_render_vars("CustomForce").paths == ["/Custom"]
    products.set_ordered_var_paths([[], []])
    assert ContactSensor(context, sensors.paths).paths == sensors.paths
    with pytest.raises(ValueError, match="No associated render variables"):
        sensors.get_render_vars()
    products.set_ordered_var_paths([["/Missing"], []])
    with pytest.raises(RuntimeError):
        sensors.get_render_vars()
    products.set_ordered_var_paths([["/A"], []])
    with pytest.raises((RuntimeError, ValueError)):
        sensors.get_render_vars()


@pytest.mark.parametrize(
    ("wrapper", "model"),
    [
        (ContactSensor, "OmniSensorGenericLidarCoreAPI"),
        (ContactSensor, "OmniSensorGenericCameraCoreAPI"),
        (LidarSensor, "IsaacContactSensorAPI"),
        (LidarSensor, "IsaacImuSensorAPI"),
        (LidarSensor, "IsaacRaycastSensorAPI"),
    ],
)
def test_reject_conflicting_sensor_families(context: UsdContext, wrapper: type, model: str) -> None:
    """Reject model schemas from a conflicting sensor family.

    Args:
        context: Empty stage.
        wrapper: Sensor class.
        model: Conflicting model API.
    """
    sensor = wrapper.define(context, "/Sensor")
    sensor.apply_api(model)
    with pytest.raises(ValueError, match="sensor model"):
        sensor.get_model_schemas()
    with pytest.raises(ValueError):
        wrapper(context, sensor.paths)


def test_model_query_selection_and_auxiliary_apis(context: UsdContext) -> None:
    """Limit model validation to selected sensors and allow auxiliary APIs.

    Args:
        context: Empty stage.
    """
    sensors = ContactSensor.define(context, ["/A", "/B"])
    sensors.apply_api("SemanticsAPI", instance_name="label")
    assert sensors.get_model_schemas(indices=np.array([], dtype=np.int64)) == []
    Prim(context, "/B").apply_api("IsaacImuSensorAPI")
    assert sensors.get_model_schemas(indices=np.array([0, 0])) == ["IsaacContactSensorAPI"] * 2
    with pytest.raises(ValueError):
        sensors.get_model_schemas()


@pytest.mark.parametrize("selection", [[2, 0], []])
@pytest.mark.parametrize("offsets", [None, [], [0.01, 0.02]])
def test_raycast_batch_selection(context: UsdContext, selection: list[int], offsets: list[float] | None) -> None:
    """Update only selected sensors while preserving ray order and offsets.

    Args:
        context: Empty stage.
        selection: Sensor indices to update.
        offsets: Shared ray time offsets.
    """
    sensors = RaycastSensor.define(context, ["/A", "/B", "/C"])
    initial_origins = np.array([[0, 0, 0]], dtype=np.float32)
    initial_directions = np.array([[1, 0, 0]], dtype=np.float32)
    sensors.set_rays(initial_origins, initial_directions, time_offsets=np.array([0.5]))
    origins = np.array([[3, 4, 5], [6, 7, 8]], dtype=np.float32)
    directions = np.array([[0, 1, 0], [0, 0, 2]], dtype=np.float32)
    sensors.set_rays(
        origins,
        directions,
        indices=np.array(selection, dtype=np.int64),
        time_offsets=None if offsets is None else np.array(offsets, dtype=np.float32),
    )
    for index in range(3):
        selected = index in selection
        indices = np.array([index])
        np.testing.assert_array_equal(
            sensors.get_attribute_values("rayOrigins", indices=indices).numpy()[0],
            origins if selected else initial_origins,
        )
        np.testing.assert_array_equal(
            sensors.get_attribute_values("rayDirections", indices=indices).numpy()[0],
            directions if selected else initial_directions,
        )
        np.testing.assert_allclose(
            sensors.get_attribute_values("rayTimeOffsets", indices=indices).numpy().reshape(-1),
            (offsets or []) if selected else [0.5],
        )
        np.testing.assert_array_equal(
            sensors.get_attribute_values("numRays", indices=indices).numpy(),
            [[2 if selected else 1]],
        )


def test_raycast_batch_rejects_duplicate_selection(context: UsdContext) -> None:
    """Reject duplicate write targets without changing the ray origins.

    Args:
        context: Empty stage.
    """
    sensor = RaycastSensor.define(context, "/Rays")
    origins = np.array([[0, 0, 0]], dtype=np.float32)
    directions = np.array([[1, 0, 0]], dtype=np.float32)
    sensor.set_rays(origins, directions)
    with pytest.raises(StatusError, match="Prim written more than once"):
        sensor.set_rays(origins + 1, directions, indices=np.array([0, 0]))
    np.testing.assert_array_equal(sensor.get_attribute_values("rayOrigins").numpy()[0], origins)


@pytest.mark.parametrize("wrapper", [ContactSensor, LidarSensor])
@pytest.mark.parametrize(
    ("paths", "products"),
    [
        (["/A", "/B"], ["/Products/OnlyOne"]),
        (["/A", "/B"], ["/Products/Same", "/Products/Same"]),
        (["/A", "/B"], ["/A", "/Products/B"]),
        (["/A", "/B"], ["/Existing", "/Products/B"]),
        (["/A", "/B"], ["/Products/A", "relative"]),
        (["/A/Deep/Nested", "/A"], ["/Products/P0", "/Products/P1"]),
        (["/Products/P/Deep/A", "/B"], ["/Products/P", "/Products/Q"]),
        (["/A", "/B"], ["/B/Deep/Product", "/Elsewhere/Product"]),
        (["/A", "/B"], ["/Products/P", "/Products/P/Deep/Q"]),
        (["/A", "/B"], ["/Products/P/Deep/Q", "/Products/P"]),
    ],
)
def test_sensor_ancestor_collisions_precede_mutation(
    context: UsdContext, wrapper: type, paths: list[str], products: list[str]
) -> None:
    """Reject conflicting sensor and product paths before creating prims.

    Args:
        context: Empty stage.
        wrapper: Sensor class.
        paths: Proposed sensor paths.
        products: Proposed product paths.
    """
    context.define_prim(["/Keep"], "Xform")
    RenderProduct.define(context, "/Existing")
    before = context.export_to_string() if context.backend == Backend.OPENUSD else None
    with pytest.raises(ValueError):
        wrapper.define(context, paths, product_paths=products)
    assert not Prim.resolve_paths(
        context, [path for path in paths + products if path != "/Existing"], raise_on_mixed_paths=False
    )[0]
    assert not Prim.resolve_paths(context, ["/Products", "/Elsewhere"], raise_on_mixed_paths=False)[0]
    assert RenderProduct(context, "/Existing").paths == ["/Existing"]
    assert Prim.resolve_paths(context, "/Keep")[0] == ["/Keep"]
    if before is not None:
        assert context.export_to_string() == before


@pytest.mark.parametrize("wrapper", [ContactSensor, LidarSensor])
def test_shared_path_prefixes_and_batched_output_order(context: UsdContext, wrapper: type) -> None:
    """Allow distinct shared prefixes and retain batch output order.

    Args:
        context: Empty stage.
        wrapper: Sensor class.
    """
    paths = ["/World/A_B", "/World/A", "/World/AB"]
    products = ["/World/A_B/Deep/Output", "/Products/P", "/Products/P_Child"]
    outputs = ["Contacts", "InContact", "ForceMagnitude"] if wrapper is ContactSensor else ["PointCloud"]
    channels = {"Contacts": ["Normal", "Impulse"]} if wrapper is ContactSensor else {"PointCloud": ["Flags", "Counts"]}
    sensors = wrapper.define(context, paths, product_paths=products, outputs=outputs, output_channels=channels)
    assert sensors.get_render_products().get_camera_paths() == paths
    assert sensors.get_render_products().get_ordered_var_paths() == [
        [f"{product}/{output}" for output in outputs] for product in products
    ]
    variables = sensors.get_render_vars()
    assert variables.get_source_names() == outputs * len(paths)
    assert variables.get_source_types() == ["raw"] * (len(paths) * len(outputs))
    for output, selected in channels.items():
        assert sensors.get_render_vars(output).get_attribute_values("channels") == [selected] * len(paths)


def test_native_registration_rejects_legacy_sensor_plugin() -> None:
    """Reject a legacy plugin before the OpenUSD backend creates a stage."""
    script = """
import json
import tempfile
from pathlib import Path
from pxr import Plug
with tempfile.TemporaryDirectory() as directory:
    manifest = {"Plugins": [{"Name": "isaacSensorSchema", "Type": "resource",
                             "Root": ".", "ResourcePath": ".", "Info": {}}]}
    Path(directory, "plugInfo.json").write_text(json.dumps(manifest))
    Plug.Registry().RegisterPlugins(directory)
    from isaacsim.context.usd import make_usd_context
    from isaacsim.common.exceptions import StatusError
    context = make_usd_context()
    try:
        context.create()
    except StatusError as error:
        assert "Incompatible isaacSensorSchema" in str(error), error
    else:
        context.close()
        raise AssertionError("An incompatible plugin was accepted")
"""
    result = subprocess.run([sys.executable, "-c", script], capture_output=True, text=True, check=False)
    assert result.returncode == 0, result.stdout + result.stderr


def test_each_class_names_its_outputs(context: UsdContext) -> None:
    """Name each output, and the Contacts channels, as constants of the sensor class that selects it.

    Args:
        context: Empty simulation context.
    """
    imu = ImuSensor.define(context, "/Imu")
    assert imu.get_render_vars().get_source_names() == [
        ImuSensor.SPECIFIC_FORCE,
        ImuSensor.ANGULAR_VELOCITY,
        ImuSensor.ORIENTATION,
    ]
    optional = ImuSensor.define(context, "/OptionalImu", outputs=[ImuSensor.COORDINATE_ACCELERATION])
    assert optional.get_render_vars().get_source_names() == ["CoordinateAcceleration"]
    contact = ContactSensor.define(context, "/Contact")
    assert contact.get_render_vars().get_source_names() == [ContactSensor.FORCE_MAGNITUDE, ContactSensor.IN_CONTACT]
    contacts = ContactSensor.define(context, "/Contacts", outputs=[ContactSensor.CONTACTS])
    assert contacts.get_render_vars().get_attribute_values("channels") == [
        [ContactSensor.POSITION_CHANNEL, ContactSensor.NORMAL_CHANNEL, ContactSensor.IMPULSE_CHANNEL]
    ]
    joints = JointStateSensor.define(context, "/Robot/JointState")
    assert joints.get_render_vars().get_source_names() == [
        JointStateSensor.POSITIONS,
        JointStateSensor.VELOCITIES,
        JointStateSensor.EFFORTS,
    ]
