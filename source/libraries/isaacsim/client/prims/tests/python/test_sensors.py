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

"""Exercise sensor authoring on both supported stage backends."""

from __future__ import annotations

from collections.abc import Iterator
from pathlib import Path

import numpy as np
import pytest
from isaacsim.client.prims import Prim, Xform
from isaacsim.client.prims.render import RenderProduct, RenderVar
from isaacsim.client.prims.sensors import Sensor
from isaacsim.client.prims.sensors.physics import ContactSensor, ImuSensor, PhysicsSensor, RaycastSensor
from isaacsim.client.prims.sensors.rendered import (
    AcousticSensor,
    CameraSensor,
    DepthCameraSensor,
    LidarSensor,
    RadarSensor,
    RenderedSensor,
    StructuredLightSensor,
)
from isaacsim.common.exceptions import StatusCode, StatusError
from isaacsim.common.interfaces import RationalRate
from isaacsim.context.usd import Backend, UsdContext, make_usd_context

#: The textures that ``StructuredLightSensor.define`` requires, for tests that define several sensor classes.
TEXTURES = {"pattern_textures": ["/textures/one.png"], "direction_texture": "/textures/direction.exr"}


@pytest.fixture(params=[Backend.OPENUSD, Backend.OVSTAGE])
def context(request: pytest.FixtureRequest) -> Iterator[UsdContext]:
    """Provide an empty stage, closed after each test.

    Args:
        request: Fixture backend selection.

    Yields:
        Created stage, closed after the test.
    """
    stage = make_usd_context(request.param)
    stage.create()
    try:
        yield stage
    finally:
        stage.close()


@pytest.mark.parametrize(
    ("wrapper", "type_name", "schema", "rate"),
    [
        (LidarSensor, "OmniLidar", "OmniSensorGenericLidarWpmAPI", 10),
        (RadarSensor, "OmniRadar", "OmniSensorGenericRadarWpmDmatAPI", 20),
        (AcousticSensor, "OmniAcoustic", "OmniSensorGenericAcousticWpmAPI", 30),
        (CameraSensor, "Camera", "OmniSensorAPI", 0),
        (DepthCameraSensor, "Camera", "OmniSensorGenericDepthSensorSingleViewAPI", 0),
    ],
)
def test_batch_creation_and_nonmutating_wrap(
    context: UsdContext, wrapper: type, type_name: str, schema: str, rate: int
) -> None:
    """Author complete batches, verify required schemas, and preserve state on wrap.

    Args:
        context: Empty simulation context.
        wrapper: Sensor class to exercise.
        type_name: Expected USD prim type.
        schema: Required applied schema.
        rate: Frame rate value under test.
    """
    paths = ["/Sensors/A", "/Sensors/B"]
    sensor = wrapper.define(context, paths)
    assert isinstance(sensor, RenderedSensor)
    assert isinstance(sensor, Sensor)
    assert isinstance(sensor, Xform)
    assert Sensor.get_model_schemas(sensor) == [schema] * 2
    assert sensor.paths == paths
    assert sensor.get_type_name() == [type_name] * 2
    assert sensor.has_api(schema).numpy().all()
    if context.backend == Backend.OPENUSD:
        # The model's fallback: a rate, or the provider's cadence, a zero numerator.
        assert sensor.get_frame_rates() == [RationalRate(rate) if rate else None] * 2
        assert "omni:sensor:frameRate" not in context.export_to_string()
    else:
        with pytest.raises(StatusError) as error:
            sensor.get_frame_rates()
        assert error.value.code == StatusCode.INVALID_ARGUMENT and "absent" in error.value.details
    products = sensor.get_render_products()
    assert isinstance(products, RenderProduct)
    assert products.get_camera_paths() == paths
    variables = sensor.get_render_vars()
    assert isinstance(variables, RenderVar)
    assert all(products.get_ordered_var_paths())
    before = context.export_to_string() if context.backend == Backend.OPENUSD else None
    wrapped = wrapper(context, paths)
    assert wrapped.get_render_products().paths == products.paths
    if before is not None:
        assert context.export_to_string() == before
    Sensor.set_frame_rates(sensor, RationalRate(30000, 1001))
    sensor.set_frame_rates(RationalRate(12), indices=np.array([1]))
    assert Sensor.get_frame_rates(sensor) == [RationalRate(30000, 1001), RationalRate(12)]
    sensor.set_local_poses(translations=np.array([[1.0, 2.0, 3.0]]))
    if type_name == "Camera":
        assert sensor.get_cameras().paths == paths
    else:
        with pytest.raises(ValueError):
            sensor.get_cameras()
        assert variables.has_api("RenderVarChannelsAPI").numpy().all()
    if wrapper is DepthCameraSensor:
        assert sensor.has_api("OmniSensorGenericDepthSensorSingleViewAPI").numpy().all()
        if context.backend == Backend.OPENUSD:
            np.testing.assert_allclose(sensor.get_attribute_values("omni:sensor:depthSensor:baselineMM").numpy(), 55)
        assert {"Camera3dPositionSD", "DistanceToImagePlaneSD", "LdrColor"}.issubset(variables.get_source_names())


@pytest.mark.parametrize("context", [Backend.OPENUSD], indirect=True)
def test_configuration_and_multiapply(context: UsdContext) -> None:
    """Configure acoustic topology with schema-aware types and selected rows.

    Args:
        context: Empty simulation context.
    """
    sensors = AcousticSensor.define(context, ["/A", "/B"])
    sensors.set_configuration("omni:sensor:WpmAcoustic:centerFrequency", np.array([[40000.0], [42000.0]]))
    np.testing.assert_array_equal(
        sensors.get_attribute_values("omni:sensor:WpmAcoustic:centerFrequency").numpy(), [[40000], [42000]]
    )
    Sensor.apply_sensor_api(sensors, "OmniSensorWpmAcousticSensorMountAPI", instance_name="m002")
    name = "omni:sensor:WpmAcoustic:sensorMount:m002:position"
    sensors.set_configuration(name, np.array([[1.0, 0.0, 0.0]]), indices=np.array([1]))
    sensors.apply_sensor_api("OmniSensorWpmAcousticSensorMountAPI", instance_name="m002")
    np.testing.assert_array_equal(sensors.get_attribute_values(name).numpy(), [[0, 0, 0], [1, 0, 0]])
    with pytest.raises(ValueError):
        sensors.set_configuration("unknown", np.array([1.0]))


@pytest.mark.parametrize("dtype", [np.float32, np.float64, np.int32])
@pytest.mark.parametrize("context", [Backend.OPENUSD], indirect=True)
def test_configuration_uses_generic_numeric_writes(context: UsdContext, dtype: type) -> None:
    """Preserve values when configuration and generic writes use different input dtypes.

    Args:
        context: Empty simulation context.
        dtype: Numeric input type to convert to the schema's declared type.
    """
    sensors = LidarSensor.define(context, ["/A", "/B"])
    name = "omni:sensor:LidarWpm:nearRangeM"
    sensors.set_configuration(name, np.array([2], dtype=dtype))
    np.testing.assert_array_equal(sensors.get_attribute_values(name).numpy(), [[2], [2]])
    sensors.set_attribute_values(name, np.array([3], dtype=dtype), indices=np.array([1]))
    np.testing.assert_array_equal(sensors.get_attribute_values(name).numpy(), [[2], [3]])
    name = "omni:sensor:LidarWpm:firingPattern:p001:azimuthDeg"
    sensors.set_configuration(name, np.array([[1, 2, 3]], dtype=dtype))
    np.testing.assert_array_equal(sensors.get_attribute_values(name).numpy().reshape(2, 3), [[1, 2, 3], [1, 2, 3]])


@pytest.mark.parametrize("context", [Backend.OPENUSD], indirect=True)
def test_configuration_string_broadcast(context: UsdContext) -> None:
    """Broadcast scalar strings through the generic writer and retain per-sensor rows.

    Args:
        context: Empty simulation context.
    """
    sensors = LidarSensor.define(context, ["/A", "/B"])
    name = "omni:sensor:LidarWpm:elementsCoordsType"
    for values in ("cartesian", ["cartesian"]):
        sensors.set_configuration(name, values)
        assert sensors.get_attribute_values(name) == ["cartesian", "cartesian"]
    sensors.set_configuration(name, ["cartesian", "spherical"])
    assert sensors.get_attribute_values(name) == ["cartesian", "spherical"]


@pytest.mark.parametrize("context", [Backend.OPENUSD], indirect=True)
def test_configuration_selection_and_array_shapes(context: UsdContext) -> None:
    """Write nothing for an empty selection and reject array attributes without a batch dimension.

    Args:
        context: Empty simulation context.
    """
    sensors = LidarSensor.define(context, ["/A", "/B"])
    before = context.export_to_string()
    sensors.set_configuration("omni:sensor:LidarWpm:nearRangeM", np.array([2.0]), indices=np.array([], dtype=np.int64))
    sensors.set_configuration("unknown", np.array([2.0]), indices=np.array([], dtype=np.int64))
    assert context.export_to_string() == before
    name = "omni:sensor:LidarWpm:firingPattern:p001:azimuthDeg"
    with pytest.raises(ValueError, match="leading batch dimension"):
        sensors.set_configuration(name, np.array(1.0))


@pytest.mark.parametrize("wrapper_class", [Sensor, RenderedSensor, PhysicsSensor])
def test_abstract_define(context: UsdContext, wrapper_class: type) -> None:
    """Reject defining prims through the abstract sensor bases.

    Args:
        context: Empty simulation context.
        wrapper_class: Abstract sensor base under test.
    """
    with pytest.raises(TypeError, match=f"{wrapper_class.__name__} cannot define prims"):
        wrapper_class.define(context, "/Sensor")
    assert Prim.resolve_paths(context, "/Sensor") == ([], ["/Sensor"])


def test_apply_sensor_api_requires_omni_sensor_schema(context: UsdContext) -> None:
    """Reject a schema outside the OmniSensor family before inspecting the backend.

    Args:
        context: Empty simulation context.
    """
    sensors = LidarSensor.define(context, "/A")
    with pytest.raises(ValueError, match="'PhysicsRigidBodyAPI'"):
        sensors.apply_sensor_api("PhysicsRigidBodyAPI")
    assert not sensors.has_api("PhysicsRigidBodyAPI").numpy().any()


@pytest.mark.parametrize("rate", [[-1, 1], [1, 0], [np.nan, 1], [1, np.inf]])
def test_frame_rate_validation(context: UsdContext, rate: list[float]) -> None:
    """Reject invalid frame rates before changing any values.

    ``set_frame_rates`` takes only ``RationalRate`` or None, which cannot hold these rates, and a rate for each sensor
    or one for all; ``set_configuration`` refuses the attribute.

    Args:
        context: Empty simulation context.
        rate: Frame rate value under test.
    """
    sensors = LidarSensor.define(context, ["/A", "/B"])
    before = context.export_to_string() if context.backend == Backend.OPENUSD else None
    with pytest.raises(TypeError):
        sensors.set_frame_rates(np.array(rate))
    with pytest.raises(ValueError, match="one rate per selected sensor"):
        sensors.set_frame_rates([RationalRate(10)] * 3)
    with pytest.raises(ValueError, match="set_frame_rates"):
        sensors.set_configuration("omni:sensor:frameRate", np.array(rate))
    if before is not None:
        assert context.export_to_string() == before


def test_none_is_the_provider_cadence(context: UsdContext) -> None:
    """Author ``(0, 1)`` for None, alone or mixed with rates, and read it back as None.

    Args:
        context: Empty simulation context.
    """
    sensors = LidarSensor.define(context, ["/A", "/B"])
    sensors.set_frame_rates(None)
    np.testing.assert_array_equal(sensors.get_attribute_values("omni:sensor:frameRate").numpy(), [[0, 1]] * 2)
    assert sensors.get_frame_rates() == [None, None]
    sensors.set_frame_rates([RationalRate(30000, 1001), None])
    assert sensors.get_frame_rates() == [RationalRate(30000, 1001), None]
    # A list of one rate is that rate for every selected sensor.
    sensors.set_frame_rates([RationalRate(12)])
    assert sensors.get_frame_rates() == [RationalRate(12)] * 2
    # ovsensors takes any zero numerator over a positive denominator as the cadence.
    sensors.set_attribute_values("omni:sensor:frameRate", np.array([[0.0, 2.0]]), indices=np.array([1]))
    assert sensors.get_frame_rates() == [RationalRate(12), None]


@pytest.mark.parametrize("value", [[29.97, 1], [-1, 1], [1, 0], [1, -2], [2**53 + 2, 1], [np.nan, 1]])
def test_get_frame_rates_refuses_values_that_are_neither_rates_nor_the_cadence(
    context: UsdContext, value: list[float]
) -> None:
    """Refuse an authored value that is not integers of at most 2^53 over a positive denominator, naming the sensor.

    Args:
        context: Empty simulation context.
        value: Authored ``(numerator, denominator)`` under test.
    """
    sensors = LidarSensor.define(context, ["/A", "/B"], frame_rate=RationalRate(10))
    sensors.set_attribute_values("omni:sensor:frameRate", np.array([value], dtype=np.float64), indices=np.array([1]))
    with pytest.raises(RuntimeError, match="'/B'.*neither a frame rate nor the provider's cadence"):
        sensors.get_frame_rates()
    assert sensors.get_frame_rates(indices=np.array([0])) == [RationalRate(10)]


@pytest.mark.parametrize("wrapper", [CameraSensor, LidarSensor, ContactSensor, StructuredLightSensor])
def test_define_authors_the_frame_rate(context: UsdContext, wrapper: type) -> None:
    """Author a RationalRate frame rate on every sensor that define() creates, and none without one.

    Args:
        context: Empty simulation context.
        wrapper: Sensor class whose ``define`` binding is checked.
    """
    textures = TEXTURES if wrapper is StructuredLightSensor else {}
    sensors = wrapper.define(context, ["/A", "/B"], frame_rate=RationalRate(30000, 1001), **textures)
    assert sensors.get_frame_rates() == [RationalRate(30000, 1001)] * 2
    plain = wrapper.define(context, "/C", **textures)
    if context.backend == Backend.OPENUSD:
        # Only the two sensors defined with a rate author one; the third reads its model's fallback.
        assert context.export_to_string().count("omni:sensor:frameRate") == 2
    else:
        with pytest.raises(StatusError):
            plain.get_frame_rates()
    with pytest.raises(TypeError):
        wrapper.define(context, "/D", frame_rate=np.array([10.0, 1.0]), **textures)


@pytest.mark.parametrize("values", ["24", ["24", "1"], [["24", "1"]]])
def test_frame_rate_configuration_rejects_non_numeric_values(context: UsdContext, values: object) -> None:
    """Reject string values for omni:sensor:frameRate with ValueError rather than a variant access error.

    Args:
        context: Empty simulation context.
        values: Non-array value under test.
    """
    sensors = LidarSensor.define(context, ["/A", "/B"])
    with pytest.raises(ValueError, match="frameRate"):
        sensors.set_configuration("omni:sensor:frameRate", values)


def test_custom_products_and_outputs(context: UsdContext) -> None:
    """Support external product locations and arbitrary renderer outputs.

    Args:
        context: Empty simulation context.
    """
    sensors = CameraSensor.define(
        context,
        ["/A", "/B"],
        product_paths=["/Render/A", "/Render/B"],
    )
    products = sensors.get_render_products()
    depth = RenderVar.define(context, [path + "/Depth" for path in products.paths])
    depth.set_source_names("Depth")
    depth.set_data_types("float")
    products.set_ordered_var_paths(
        [row + [path] for row, path in zip(products.get_ordered_var_paths(), depth.paths, strict=True)]
    )
    assert sensors.get_render_vars("Depth").paths == ["/Render/A/Depth", "/Render/B/Depth"]
    wrapped = CameraSensor(context, sensors.paths, product_paths=sensors.get_render_products().paths)
    assert wrapped.paths == sensors.paths
    sensors.get_render_products().set_camera_paths("/Wrong")
    with pytest.raises(ValueError):
        CameraSensor(context, sensors.paths, product_paths=["/Render/A", "/Render/B"])
    # an existing wrapper checks the camera targets again on access; the products are retargeted directly
    with pytest.raises(ValueError, match="camera targets"):
        sensors.get_render_products()
    RenderProduct(context, ["/Render/A", "/Render/B"]).set_camera_paths(sensors.paths)
    assert sensors.get_render_products().get_camera_paths() == sensors.paths


def test_creation_failure_preserves_existing_data(context: UsdContext) -> None:
    """Reject collisions and overlapping batches without modifying existing prims.

    Args:
        context: Empty simulation context.
    """
    existing = CameraSensor.define(context, "/Existing")
    before = context.export_to_string() if context.backend == Backend.OPENUSD else None
    for paths, products in [
        (["/New", "/Existing"], []),
        (["/New", "/New/Child"], []),
        (["/New"], existing.get_render_products().paths),
        (["/New"], ["/New"]),
        (["/New", "/New"], []),
    ]:
        with pytest.raises((ValueError, RuntimeError)):
            LidarSensor.define(context, paths, product_paths=products)
        if before is not None:
            assert context.export_to_string() == before
        assert Prim.resolve_paths(context, "/New") == ([], ["/New"])
    with pytest.raises((ValueError, RuntimeError)):
        LidarSensor(context, "/Existing")


def test_structured_light_batch(context: UsdContext) -> None:
    """Configure projector poses and select independent patterns without renderer ownership.

    Args:
        context: Empty simulation context.
    """
    camera = StructuredLightSensor.define(
        context,
        ["/A", "/B"],
        pattern_textures=["/textures/one.png", "/textures/two.png"],
        direction_texture="/textures/direction.exr",
    )
    lights = camera.get_pattern_lights()
    assert lights.has_api("ShapingAPI").numpy().all()
    assert lights.get_attribute_values("isProjector").numpy().all()
    assert not lights.get_attribute_values("visibleInPrimaryRay").numpy().any()
    assert lights.get_attribute_values("inputs:texture:file") == ["/textures/one.png", "/textures/two.png"] * 2
    np.testing.assert_array_equal(lights.get_visibilities().numpy().flatten(), [True, False, True, False])
    camera.set_active_patterns(np.array([[1], [-1]]))
    np.testing.assert_array_equal(lights.get_visibilities().numpy().flatten(), [False, True, False, False])
    camera.set_active_patterns(np.array([0]), indices=np.array([-1]))
    camera.set_active_patterns(np.array([0]), indices=np.array([], dtype=np.int64))
    camera.get_projectors().set_local_poses(translations=np.array([[0.05, 0, 0]]))
    wrapped = StructuredLightSensor(context, camera.paths)
    assert wrapped.get_pattern_paths() == camera.get_pattern_paths()
    np.testing.assert_array_equal(lights.get_visibilities().numpy().flatten(), [False, True, True, False])
    for invalid in [2, -2, 0.5, np.nan]:
        with pytest.raises(ValueError):
            camera.set_active_patterns(np.array([invalid]))
        np.testing.assert_array_equal(lights.get_visibilities().numpy().flatten(), [False, True, True, False])
    np.testing.assert_array_equal(camera.get_active_patterns().numpy(), [[1], [0]])
    np.testing.assert_array_equal(wrapped.get_active_patterns(indices=np.array([1, 0])).numpy(), [[0], [1]])
    assert camera.get_active_patterns(indices=np.array([], dtype=np.int64)).numpy().shape == (0, 1)
    camera.set_active_patterns(active_patterns=np.array([-1]), indices=np.array([0]))
    np.testing.assert_array_equal(camera.get_active_patterns().numpy(), [[-1], [0]])
    with pytest.raises(ValueError, match="'active_patterns'"):
        camera.set_active_patterns(np.array([2]))


def test_structured_light_validation(context: UsdContext) -> None:
    """Validate projector assets and reserved paths before creating cameras.

    Args:
        context: Empty simulation context.
    """
    with pytest.raises(ValueError):
        StructuredLightSensor.define(context, "/Camera", pattern_textures=[], direction_texture="/direction.exr")
    for products in (["/Camera/Projector", "/Products/B"], ["/Products/A", "/Camera/Projector/Deep/Product"]):
        with pytest.raises(ValueError):
            StructuredLightSensor.define(
                context,
                ["/Camera", "/Second"],
                pattern_textures=["/pattern.png"],
                direction_texture="/direction.exr",
                product_paths=products,
            )
    # a relative product path is rejected by the shared authoring
    with pytest.raises(ValueError):
        StructuredLightSensor.define(
            context,
            "/Camera",
            pattern_textures=["/pattern.png"],
            direction_texture="/direction.exr",
            product_paths=["Product"],
        )
    assert Prim.resolve_paths(context, "/Camera") == ([], ["/Camera"])


def test_structured_light_projector_validation(context: UsdContext) -> None:
    """Reject projector counts and projectors without pattern lights when wrapping.

    Args:
        context: Empty simulation context.
    """
    camera = StructuredLightSensor.define(
        context, "/Camera", pattern_textures=["/pattern.png"], direction_texture="/direction.exr"
    )
    with pytest.raises(ValueError, match="'projector_paths'"):
        StructuredLightSensor(context, camera.paths, projector_paths=["/Camera/Projector", "/Other"])
    context.define_prim(["/Other", "/Other/Child"], "Xform")
    with pytest.raises(ValueError, match="'/Other' has no RectLight child"):
        StructuredLightSensor(context, camera.paths, projector_paths=["/Other"])
    assert StructuredLightSensor(context, camera.paths, projector_paths=["/Camera/Projector"]).paths == camera.paths


def test_depth_input_order_and_types(context: UsdContext) -> None:
    """Put typed renderer inputs before the standard depth outputs.

    Args:
        context: Empty simulation context.
    """
    camera = DepthCameraSensor.define(context, "/Camera")
    variables = camera.get_render_vars()
    assert variables.get_source_names() == [
        "Camera3dPositionSD",
        "DistanceToImagePlaneSD",
        "LdrColor",
        "DepthSensorDistance",
        "DepthSensorImager",
        "DepthSensorPointCloudPosition",
        "DepthSensorPointCloudColor",
    ]
    assert variables.get_data_types() == ["float3", "float", "color4f", "float", "float", "float3", "color4f"]


def test_empty_product_rejected_on_wrap(context: UsdContext) -> None:
    """Require output associations independently for each sensor in the batch.

    Args:
        context: Empty simulation context.
    """
    sensors = LidarSensor.define(context, ["/A", "/B"])
    sensors.get_render_products().set_ordered_var_paths([[]], indices=np.array([1]))
    with pytest.raises(ValueError):
        LidarSensor(context, sensors.paths)


def test_physical_exposure_is_explicit(context: UsdContext) -> None:
    """Leave renderer exposure untouched until the application opts in.

    Args:
        context: Empty simulation context.
    """
    camera = CameraSensor.define(context, ["/A", "/B"])
    if context.backend == Backend.OPENUSD:
        assert "exposure:time" not in context.export_to_string()
        camera.set_configuration("exposure:time", np.array([0.01]))
    else:
        camera.create_attribute("exposure:time", "float")
        camera.set_attribute_values("exposure:time", np.array([0.01]))
    np.testing.assert_allclose(camera.get_attribute_values("exposure:time").numpy(), [[0.01], [0.01]])


def test_shared_outputs_and_live_relationships(context: UsdContext) -> None:
    """Deduplicate shared variables in order and reflect changed associations.

    Args:
        context: Empty simulation context.
    """
    sensors = CameraSensor.define(context, ["/A", "/B"])
    shared = RenderVar.define(context, ["/Shared/Color", "/Shared/Normals"])
    shared.set_source_names(["LdrColor", "NormalSD"])
    products = sensors.get_render_products()
    products.set_ordered_var_paths([[shared.paths[0]], shared.paths])
    assert sensors.get_render_vars().paths == shared.paths
    assert sensors.get_render_vars("LdrColor").paths == [shared.paths[0]]
    products.set_ordered_var_paths([[shared.paths[1]]])
    assert sensors.get_render_vars().paths == [shared.paths[1]]
    with pytest.raises(ValueError):
        sensors.get_render_vars("LdrColor")


@pytest.mark.parametrize("context", [Backend.OPENUSD], indirect=True)
def test_configuration_with_different_applied_schemas(context: UsdContext) -> None:
    """Validate every distinct schema composition before writing a mixed batch.

    Args:
        context: Empty simulation context.
    """
    sensors = AcousticSensor.define(context, ["/A", "/B", "/C"])
    sensors.apply_sensor_api("OmniSensorWpmAcousticSensorMountAPI", instance_name="m002", indices=np.array([1]))
    sensors.set_configuration("omni:sensor:WpmAcoustic:centerFrequency", np.array([42000.0]))
    np.testing.assert_array_equal(
        sensors.get_attribute_values("omni:sensor:WpmAcoustic:centerFrequency").numpy(), [[42000]] * 3
    )
    name = "omni:sensor:WpmAcoustic:sensorMount:m002:position"
    with pytest.raises(ValueError):
        sensors.set_configuration(name, np.array([1.0, 2.0, 3.0]))
    np.testing.assert_array_equal(sensors.get_attribute_values(name, indices=np.array([1])).numpy(), [[0, 0, 0]])


def test_depth_wrap_validates_inputs_by_source(context: UsdContext) -> None:
    """Accept renamed inputs but reject missing or incorrectly typed depth dependencies.

    Args:
        context: Empty simulation context.
    """
    sensor = DepthCameraSensor.define(context, ["/A", "/B"])
    products = sensor.get_render_products()
    original = products.get_ordered_var_paths()
    products.set_ordered_var_paths([original[1][3:]], indices=np.array([1]))
    with pytest.raises(ValueError, match="required sensor input"):
        DepthCameraSensor(context, sensor.paths)
    products.set_ordered_var_paths(original)
    position = sensor.get_render_vars("Camera3dPositionSD")
    position.set_data_types("float", indices=np.array([1]))
    with pytest.raises(ValueError, match="required sensor input"):
        DepthCameraSensor(context, sensor.paths)
    position.set_data_types("float3")
    position.set_source_types("primvar", indices=np.array([1]))
    with pytest.raises(ValueError, match="required sensor input"):
        DepthCameraSensor(context, sensor.paths)
    position.set_source_types("raw")
    renamed = RenderVar.define(context, "/CustomPosition")
    renamed.set_source_names("Camera3dPositionSD")
    renamed.set_data_types("float3")
    renamed.set_source_types("raw")
    products.set_ordered_var_paths([[*renamed.paths, *original[1][1:]]], indices=np.array([1]))
    before = context.export_to_string() if context.backend == Backend.OPENUSD else None
    assert DepthCameraSensor(context, sensor.paths).paths == sensor.paths
    if before is not None:
        assert context.export_to_string() == before


def test_depth_wrap_shared_inputs_preserves_product_order(context: UsdContext) -> None:
    """Validate shared inputs per product, using the first matching source in each product.

    Args:
        context: Empty simulation context.
    """
    sensors = DepthCameraSensor.define(context, ["/A", "/B"])
    products = sensors.get_render_products()
    original = products.get_ordered_var_paths()
    shared = original[0][:3]
    products.set_ordered_var_paths([shared + row[3:] for row in original])
    assert DepthCameraSensor(context, sensors.paths).paths == sensors.paths

    invalid = RenderVar.define(context, "/InvalidPosition")
    invalid.set_source_names("Camera3dPositionSD")
    invalid.set_data_types("float")
    invalid.set_source_types("raw")
    # A later duplicate source does not replace the first matching input.
    products.set_ordered_var_paths([shared + invalid.paths + original[1][3:]], indices=np.array([1]))
    DepthCameraSensor(context, sensors.paths)
    products.set_ordered_var_paths([invalid.paths + shared + original[1][3:]], indices=np.array([1]))
    with pytest.raises(ValueError, match="required sensor input"):
        DepthCameraSensor(context, sensors.paths)


def test_structured_light_failure_removes_created_rig(context: UsdContext) -> None:
    """Remove cameras and external products after a backend rejects a projector asset.

    Args:
        context: Empty simulation context.
    """
    if context.backend != Backend.OVSTAGE:
        pytest.skip("OVStage rejects relative asset paths during authoring")
    existing = CameraSensor.define(context, "/Existing")
    paths = ["/BrokenA", "/BrokenB"]
    products = ["/Render/First", "/Render/Second"]
    with pytest.raises(StatusError, match="absolute paths or URIs"):
        StructuredLightSensor.define(
            context,
            paths,
            pattern_textures=["/textures/valid.png", "relative.png"],
            direction_texture="/textures/direction.exr",
            product_paths=products,
        )
    assert Prim.resolve_paths(context, paths + products) == ([], paths + products)
    assert CameraSensor(context, existing.paths).paths == existing.paths


@pytest.mark.parametrize("context", [Backend.OPENUSD], indirect=True)
def test_lidar_models_share_one_modality_class(context: UsdContext) -> None:
    """Create and wrap Wpm and legacy Core sensors together without changing their models.

    Args:
        context: Empty simulation context.
    """
    wpm = LidarSensor.define(context, "/Wpm")
    core = LidarSensor.define(context, "/Core", model_schema="OmniSensorGenericLidarCoreAPI")
    assert wpm.get_attribute_values("omni:sensor:modelName") == ["LidarWpm"]
    assert core.get_attribute_values("omni:sensor:modelName") == ["LidarCore"]
    before = context.export_to_string() if context.backend == Backend.OPENUSD else None
    sensors = LidarSensor(context, ["/Core", "/Wpm"])
    assert sensors.get_model_schemas() == ["OmniSensorGenericLidarCoreAPI", "OmniSensorGenericLidarWpmAPI"]
    assert sensors.get_model_schemas(indices=np.array([1])) == ["OmniSensorGenericLidarWpmAPI"]
    if before is not None:
        assert context.export_to_string() == before
    sensors.set_frame_rates([RationalRate(12), RationalRate(20)])
    assert sensors.get_frame_rates() == [RationalRate(12), RationalRate(20)]
    sensors.set_configuration("omni:sensor:LidarWpm:nearRangeM", np.array([0.5]), indices=np.array([1]))
    with pytest.raises(ValueError, match="not declared"):
        sensors.set_configuration("omni:sensor:LidarWpm:nearRangeM", np.array([1.0]))
    wpm.apply_sensor_api("OmniSensorGenericLidarWpmFiringPatternAPI", instance_name="p002")
    assert wpm.has_api("OmniSensorGenericLidarWpmFiringPatternAPI", instance_name="p002").numpy().all()
    np.testing.assert_array_equal(
        wpm.get_attribute_values("omni:sensor:LidarWpm:firingPattern:p002:azimuthDeg").numpy(),
        wpm.get_attribute_values("omni:sensor:LidarWpm:firingPattern:p001:azimuthDeg").numpy(),
    )


@pytest.mark.parametrize(
    "schema",
    [
        "OmniSensorGenericRadarWpmDmatAPI",
        "OmniSensorAPI",
        "OmniSensorEncryptionAPI",
        "OmniSensorMissingAPI",
        "OmniSensorGenericLidarWpmFiringPatternAPI:p002",
    ],
)
def test_incompatible_models_rejected_before_creation(context: UsdContext, schema: str) -> None:
    """Reject incompatible, missing, and auxiliary schemas without authoring a sensor.

    Args:
        context: Empty simulation context.
        schema: Invalid model API selection.
    """
    before = context.export_to_string() if context.backend == Backend.OPENUSD else None
    if context.backend == Backend.OVSTAGE and schema in ("OmniSensorEncryptionAPI", "OmniSensorMissingAPI"):
        with pytest.raises(StatusError) as error:
            LidarSensor.define(context, "/Sensor", model_schema=schema)
        assert error.value.code == StatusCode.NOT_SUPPORTED
    else:
        with pytest.raises(ValueError):
            LidarSensor.define(context, "/Sensor", model_schema=schema)
    assert Prim.resolve_paths(context, "/Sensor") == ([], ["/Sensor"])
    if before is not None:
        assert context.export_to_string() == before


@pytest.mark.parametrize("context", [Backend.OPENUSD], indirect=True)
def test_model_application_is_not_migration(context: UsdContext) -> None:
    """Reject additive model replacement and detect conflicting model schemas on wrap.

    Args:
        context: Empty simulation context.
    """
    sensor = LidarSensor.define(context, "/Lidar")
    before = sensor.get_applied_schemas()
    with pytest.raises(ValueError, match="not a migration"):
        sensor.apply_sensor_api("OmniSensorGenericLidarCoreAPI")
    assert sensor.get_applied_schemas() == before
    assert sensor.get_attribute_values("omni:sensor:modelName") == ["LidarWpm"]
    sensor.apply_api("OmniSensorGenericLidarCoreAPI")
    with pytest.raises(ValueError, match="Multiple sensor model"):
        LidarSensor(context, sensor.paths)
    sensor.remove_api("OmniSensorGenericLidarCoreAPI")
    assert LidarSensor(context, sensor.paths).get_model_schemas() == ["OmniSensorGenericLidarWpmAPI"]


@pytest.mark.parametrize("context", [Backend.OPENUSD], indirect=True)
def test_incompatible_sensor_api_is_rejected(context: UsdContext) -> None:
    """Reject an OmniSensor-only API on cameras without changing the batch.

    Args:
        context: Empty simulation context.
    """
    sensors = CameraSensor.define(context, ["/A", "/B"])
    before = sensors.get_applied_schemas()
    with pytest.raises(ValueError, match="not applicable"):
        sensors.apply_sensor_api("OmniSensorEncryptionAPI")
    assert sensors.get_applied_schemas() == before
    assert sensors.get_frame_rates() == [None, None]


@pytest.mark.parametrize("existing_parent", [False, True])
def test_failed_creation_cleans_new_ancestors(context: UsdContext, existing_parent: bool) -> None:
    """Remove implicit parents after failure while preserving existing ancestors.

    Args:
        context: Empty simulation context.
        existing_parent: Whether the sensor parent existed before creation.
    """
    if existing_parent:
        context.define_prim(["/Sensors"], "Xform")
    with pytest.raises(ValueError, match="Missing required sensor schema"):
        DepthCameraSensor.define(
            context, "/Sensors/Nested/Bad", product_paths=["/Products/Nested/Bad"], model_schema="OmniSensorAPI"
        )
    assert not Prim.resolve_paths(context, ["/Sensors/Nested", "/Products"])[0]
    assert bool(Prim.resolve_paths(context, "/Sensors")[0]) == existing_parent


@pytest.mark.parametrize("context", [Backend.OPENUSD], indirect=True)
def test_model_frame_rate_fallbacks(context: UsdContext) -> None:
    """Read each model's registered fallback in mixed camera batches.

    Args:
        context: Empty simulation context.
    """
    CameraSensor.define(context, "/Camera")
    core = CameraSensor.define(context, "/CoreCamera", model_schema="OmniSensorGenericCameraCoreAPI")
    cameras = CameraSensor(context, ["/Camera", "/CoreCamera"])
    assert cameras.get_model_schemas() == ["OmniSensorAPI", "OmniSensorGenericCameraCoreAPI"]
    assert "omni:sensor:frameRate" not in context.export_to_string()
    assert cameras.get_frame_rates() == [None, RationalRate(30)]
    assert cameras.get_frame_rates(indices=np.array([1, 0])) == [RationalRate(30), None]
    core.set_frame_rates(RationalRate(24))
    assert cameras.get_frame_rates() == [None, RationalRate(24)]


def test_frame_rate_batch_reads_preserve_indices(context: UsdContext) -> None:
    """Keep authored rows, missing fallbacks, and repeated or empty selections distinct.

    Args:
        context: Empty simulation context.
    """
    sensors = LidarSensor.define(context, ["/A", "/B", "/C"])
    sensors.set_frame_rates([RationalRate(12), RationalRate(24), RationalRate(30000, 1001)])
    indices = np.array([2, 0, 2], dtype=np.int64)
    expected = [RationalRate(30000, 1001), RationalRate(12), RationalRate(30000, 1001)]
    assert sensors.get_frame_rates(indices=indices) == expected
    assert sensors.get_frame_rates(indices=np.array([], dtype=np.int64)) == []
    context.remove_prim_attribute(["/B"], "omni:sensor:frameRate")
    if context.backend == Backend.OPENUSD:
        assert sensors.get_frame_rates() == [RationalRate(12), RationalRate(10), RationalRate(30000, 1001)]
    else:
        with pytest.raises(StatusError) as error:
            sensors.get_frame_rates()
        assert error.value.code == StatusCode.INVALID_ARGUMENT and "absent" in error.value.details
    assert sensors.get_frame_rates(indices=indices) == expected


@pytest.mark.parametrize(
    ("model", "api", "namespace", "first", "second"),
    [
        (
            "OmniSensorGenericLidarWpmAPI",
            "OmniSensorGenericLidarWpmFiringPatternAPI",
            "LidarWpm:firingPattern",
            "p001",
            "p002",
        ),
        (
            "OmniSensorGenericLidarCoreAPI",
            "OmniSensorGenericLidarCoreEmitterStateAPI",
            "Core:emitterState",
            "s001",
            "s002",
        ),
    ],
)
@pytest.mark.parametrize("context", [Backend.OPENUSD], indirect=True)
def test_lidar_multi_apply_instances(
    context: UsdContext, model: str, api: str, namespace: str, first: str, second: str
) -> None:
    """Configure an additional instance on a selected sensor without changing other states.

    Args:
        context: Empty simulation context.
        model: Lidar implementation schema.
        api: Multi-apply configuration schema.
        namespace: Model-specific attribute namespace.
        first: Instance included by the model schema.
        second: Additional instance to author.
    """
    sensors = LidarSensor.define(context, ["/A", "/B"], model_schema=model)
    first_name = f"omni:sensor:{namespace}:{first}:azimuthDeg"
    second_name = f"omni:sensor:{namespace}:{second}:azimuthDeg"
    original = sensors.get_attribute_values(first_name).numpy().copy()
    selection = np.array([1])
    sensors.apply_sensor_api(api, instance_name=second, indices=selection)
    np.testing.assert_array_equal(sensors.has_api(api, instance_name=second).numpy().reshape(-1), [False, True])
    changed = original[1].reshape(1, -1) + 1.0
    sensors.set_configuration(second_name, changed, indices=selection)
    sensors.apply_sensor_api(api, instance_name=second, indices=selection)
    np.testing.assert_array_equal(
        sensors.get_attribute_values(second_name, indices=selection).numpy().reshape(changed.shape), changed
    )
    np.testing.assert_array_equal(sensors.get_attribute_values(first_name).numpy(), original)
    assert LidarSensor(context, sensors.paths).get_model_schemas() == [model, model]


@pytest.mark.parametrize("wrapper", [CameraSensor, StructuredLightSensor])
def test_selected_camera_outputs(context: UsdContext, wrapper: type) -> None:
    """Preserve requested image order and types across a batch.

    Args:
        context: Empty simulation context.
        wrapper: Camera modality.
    """
    arguments = {"outputs": ["NormalSD", "HdrColor"], **(TEXTURES if wrapper is StructuredLightSensor else {})}
    sensors = wrapper.define(context, ["/A", "/B"], **arguments)
    variables = sensors.get_render_vars()
    assert variables.get_source_names() == ["NormalSD", "HdrColor"] * 2
    assert variables.get_data_types() == ["float3", "color4f"] * 2
    assert variables.get_source_types() == ["raw"] * 4
    assert wrapper(context, sensors.paths).get_render_products().get_ordered_var_paths() == [
        [f"{sensor}/RenderProduct/{name}" for name in arguments["outputs"]] for sensor in sensors.paths
    ]
    assert not Prim.resolve_paths(context, [f"{sensor}/RenderProduct/LdrColor" for sensor in sensors.paths])[0]


@pytest.mark.parametrize("wrapper,channel", [(LidarSensor, "Intensity"), (RadarSensor, "RCS")])
def test_selected_point_cloud_channels(context: UsdContext, wrapper: type, channel: str) -> None:
    """Author requested channel arrays and their API for each product.

    Args:
        context: Empty simulation context.
        wrapper: Sensor modality.
        channel: Modality-specific channel.
    """
    channels = ["Counts", channel, "Coordinates"]
    sensors = wrapper.define(context, ["/A", "/B"], outputs=["PointCloud"], output_channels={"PointCloud": channels})
    variables = sensors.get_render_vars()
    assert variables.has_api("RenderVarChannelsAPI").numpy().all()
    assert variables.get_attribute_values("channels") == [channels, channels]
    assert variables.get_source_names() == ["PointCloud", "PointCloud"]


@pytest.mark.parametrize(
    "wrapper,arguments",
    [
        (ContactSensor, {"outputs": ["ForceMagnitude"], "output_channels": {"Contacts": ["Position"]}}),
        (ContactSensor, {"outputs": ["ForceMagnitude"], "output_channels": {"ForceMagnitude": ["Position"]}}),
        (ContactSensor, {"outputs": ["Contacts"], "output_channels": {"Contacts": ["Time"]}}),
        (ContactSensor, {"outputs": ["Contacts"], "output_channels": {"Contacts": ["Dt"]}}),
        (ContactSensor, {"outputs": ["Contacts"], "output_channels": {"Contacts": ["Body0Id"]}}),
        (ContactSensor, {"outputs": ["Contacts"], "output_channels": {"Contacts": ["Body0Path"]}}),
        (ImuSensor, {"outputs": ["ImuSpecificForce"], "output_channels": {}}),
        (ImuSensor, {"outputs": None, "output_channels": {"Orientation": []}}),
        (RaycastSensor, {"outputs": ["Raycast"], "output_channels": {}}),
        (RaycastSensor, {"outputs": None, "output_channels": {"PointCloud": ["HitPrimPath"]}}),
        (RaycastSensor, {"outputs": None, "output_channels": {"PointCloud": ["TimeOffsetNs"]}}),
        (RaycastSensor, {"outputs": None, "output_channels": {"PointCloud": ["Intensity"]}}),
        (CameraSensor, {"outputs": []}),
        (CameraSensor, {"outputs": ["LdrColor", "LdrColor"]}),
        (CameraSensor, {"outputs": ["PointCloud"]}),
        (CameraSensor, {"outputs": ["DepthSensorDistance"]}),
        (CameraSensor, {"output_channels": {"LdrColor": ["Coordinates"]}}),
        (LidarSensor, {"outputs": ["LdrColor"]}),
        (LidarSensor, {"output_channels": {"PointCloud": []}}),
        (LidarSensor, {"output_channels": {"PointCloud": ["Coordinates", "Coordinates"]}}),
        (LidarSensor, {"output_channels": {"PointCloud": ["RCS"]}}),
        (LidarSensor, {"output_channels": {"PointCloud": ["TickId"]}}),
        (LidarSensor, {"output_channels": {"Missing": ["Coordinates"]}}),
        (RadarSensor, {"output_channels": {"PointCloud": ["Intensity"]}}),
        (AcousticSensor, {"outputs": ["PointCloud"]}),
        (AcousticSensor, {"output_channels": {"SignalWays": ["Amplitudes"]}}),
        (DepthCameraSensor, {"outputs": ["NotAnOutput"]}),
    ],
)
def test_invalid_output_request_is_atomic(context: UsdContext, wrapper: type, arguments: dict) -> None:
    """Reject bad selections before authoring any part of a batch.

    Args:
        context: Empty simulation context.
        wrapper: Sensor modality.
        arguments: Invalid output selection.
    """
    CameraSensor.define(context, "/Existing")
    before = context.export_to_string() if context.backend == Backend.OPENUSD else None
    with pytest.raises(ValueError):
        wrapper.define(context, ["/NewA", "/NewB"], product_paths=["/Products/A", "/Products/B"], **arguments)
    if before is not None:
        assert context.export_to_string() == before
    assert not Prim.resolve_paths(context, ["/NewA", "/NewB", "/Products/A", "/Products/B"])[0]
    assert CameraSensor(context, "/Existing").get_render_vars().get_source_names() == ["LdrColor"]


def test_depth_output_dependencies(context: UsdContext) -> None:
    """Prepend depth inputs once and omit unrequested output prims.

    Args:
        context: Empty simulation context.
    """
    sensors = DepthCameraSensor.define(context, ["/A", "/B"], outputs=["DepthSensorDistance", "LdrColor", "NormalSD"])
    assert (
        sensors.get_render_vars().get_source_names()
        == ["Camera3dPositionSD", "DistanceToImagePlaneSD", "LdrColor", "DepthSensorDistance", "NormalSD"] * 2
    )
    assert not Prim.resolve_paths(context, "/A/RenderProduct/DepthSensorImager")[0]
    DepthCameraSensor(context, sensors.paths)


def test_acoustic_signal_ways(context: UsdContext) -> None:
    """Expose the acoustic composite output with its complete channel set.

    Args:
        context: Empty simulation context.
    """
    channels = ["TransmitterIds", "ReceiverIds", "ChannelIds", "Amplitudes", "TimeOffsetNs", "Flags"]
    defaults = AcousticSensor.define(context, "/Default")
    explicit = AcousticSensor.define(
        context, "/Explicit", outputs=["SignalWays"], output_channels={"SignalWays": channels}
    )
    for sensor in (defaults, explicit):
        assert sensor.get_render_vars().get_source_names() == ["SignalWays"]
        assert sensor.get_render_vars().get_attribute_values("channels") == [channels]


def test_lidar_model_channels(context: UsdContext) -> None:
    """Distinguish channels specific to the Wpm and Core model implementations.

    Args:
        context: Empty simulation context.
    """
    LidarSensor.define(context, "/Wpm", output_channels={"PointCloud": ["FiringPatternIndex"]})
    LidarSensor.define(
        context, "/Core", model_schema="OmniSensorGenericLidarCoreAPI", output_channels={"PointCloud": ["TickId"]}
    )
    with pytest.raises(ValueError):
        LidarSensor.define(
            context,
            "/Bad",
            model_schema="OmniSensorGenericLidarCoreAPI",
            output_channels={"PointCloud": ["FiringPatternIndex"]},
        )


def test_sensor_family_api_boundary() -> None:
    """Keep rendered sensor configuration off the common sensor base, which owns the render products of every family."""
    assert issubclass(StructuredLightSensor, RenderedSensor)
    assert RenderedSensor.__bases__ == (Sensor,)
    assert Sensor.__bases__ == (Xform,)
    assert hasattr(Sensor, "get_attribute_values")
    assert hasattr(Sensor, "set_attribute_values")
    assert not hasattr(Sensor, "set_configuration")
    assert hasattr(Sensor, "get_render_products")
    assert hasattr(Sensor, "get_render_vars")


@pytest.mark.parametrize("context", [Backend.OVSTAGE], indirect=True)
def test_ovstage_explicit_sensor_attributes(context: UsdContext) -> None:
    """Author native sensor values without schema inspection or synthesized defaults.

    Args:
        context: Empty OVStage context.
    """
    sensors = LidarSensor.define(context, ["/A", "/B"])
    assert sensors.get_model_schemas() == ["OmniSensorGenericLidarWpmAPI"] * 2
    name = "omni:sensor:LidarWpm:nearRangeM"
    for attribute in (name, "omni:sensor:modelName"):
        with pytest.raises(StatusError) as error:
            sensors.get_attribute_values(attribute)
        assert error.value.code == StatusCode.INVALID_ARGUMENT and "absent" in error.value.details
    with pytest.raises(StatusError) as error:
        sensors.set_configuration(name, np.array([2.0]))
    assert error.value.code == StatusCode.NOT_SUPPORTED
    sensors.create_attribute(name, "float")
    sensors.set_attribute_values(name, np.array([2.0]))
    sensors.set_attribute_values(name, np.array([3.0]), indices=np.array([1]))
    np.testing.assert_array_equal(sensors.get_attribute_values(name).numpy(), [[2], [3]])
    # Generic authoring stores API identifiers; it cannot validate their applicability.
    api = "OmniSensorGenericLidarWpmFiringPatternAPI"
    with pytest.raises(StatusError) as error:
        sensors.apply_sensor_api(api, instance_name="p002")
    assert error.value.code == StatusCode.NOT_SUPPORTED
    sensors.apply_api(api, instance_name="p002")
    assert sensors.has_api(api, instance_name="p002").numpy().all()
    name = "omni:sensor:LidarWpm:firingPattern:p002:azimuthDeg"
    sensors.create_attribute(name, "float[]")
    sensors.set_attribute_values(name, np.array([[1.0, 2.0], [3.0, 4.0]]))
    np.testing.assert_array_equal(sensors.get_attribute_values(name).numpy().reshape(2, 2), [[1, 2], [3, 4]])
    sensors.set_frame_rates(RationalRate(24))
    assert sensors.get_frame_rates() == [RationalRate(24)] * 2
    assert LidarSensor(context, sensors.paths).get_model_schemas() == sensors.get_model_schemas()
    sensors.apply_api("OmniSensorGenericLidarCoreAPI")
    with pytest.raises(ValueError, match="Multiple sensor model"):
        LidarSensor(context, sensors.paths)


@pytest.mark.parametrize("wrapper", [ContactSensor, LidarSensor, StructuredLightSensor])
@pytest.mark.parametrize("invalid", ["relative", "/Invalid-Name", "/Missing.*"])
def test_mixed_invalid_sensor_paths_are_atomic(context: UsdContext, wrapper: type, invalid: str) -> None:
    """Reject the complete batch when any sensor path is invalid or a pattern.

    Args:
        context: Empty simulation context.
        wrapper: Sensor factory under test.
        invalid: Invalid sensor path or unmatched pattern.
    """
    arguments = TEXTURES if wrapper is StructuredLightSensor else {}
    with pytest.raises(ValueError):
        wrapper.define(context, ["/New/Sensor", invalid], **arguments)
    assert not Prim.resolve_paths(context, "/New")[0]


@pytest.mark.parametrize(
    "attribute,value",
    [
        ("isProjector", np.array([False])),
        ("inputs:texture:file", ""),
        ("projector:directionTexture:file", ""),
    ],
)
def test_structured_light_wrap_checks_every_pattern(context: UsdContext, attribute: str, value: object) -> None:
    """Reject an invalid later pattern while ignoring non-light projector children.

    Args:
        context: Empty simulation context.
        attribute: Pattern attribute to invalidate.
        value: Invalid attribute value.
    """
    cameras = StructuredLightSensor.define(
        context, ["/A", "/B"], pattern_textures=["/one.png", "/two.png"], direction_texture="/dir.exr"
    )
    context.define_prim(["/B/Projector/IgnoreMe"], "Xform")
    assert StructuredLightSensor(context, cameras.paths).get_pattern_paths() == cameras.get_pattern_paths()
    lights = cameras.get_pattern_lights()
    lights.set_attribute_values(attribute, value, indices=np.array([-1]))
    with pytest.raises(ValueError, match="Invalid structured-light projector pattern"):
        StructuredLightSensor(context, cameras.paths)


@pytest.mark.parametrize("wrapper", [CameraSensor, ContactSensor])
def test_wrapping_allows_unrelated_and_unknown_apis(context: UsdContext, tmp_path: Path, wrapper: type) -> None:
    """Wrap imported sensors with unrelated registered and unknown API metadata.

    Args:
        context: Empty stage for the selected backend.
        tmp_path: Temporary USD directory.
        wrapper: Sensor class to author and wrap.
    """
    source = make_usd_context(Backend.OPENUSD)
    source.create()
    try:
        sensor = wrapper.define(source, "/Sensor")
        sensor.apply_api("MaterialBindingAPI")
        models = sensor.get_model_schemas()
        text = source.export_to_string().replace("apiSchemas = [", 'apiSchemas = ["UnregisteredUnrelatedAPI", ', 1)
    finally:
        source.close()
    assert "UnregisteredUnrelatedAPI" in text
    path = tmp_path / "sensor.usda"
    path.write_text(text)
    context.close()
    context.create(str(path))
    sensor = wrapper(context, "/Sensor")
    assert sensor.get_model_schemas() == models
    assert sensor.has_api("MaterialBindingAPI").numpy().all()


def test_set_publication_routes_existing_sensors(context: UsdContext) -> None:
    """Change the provider, host and enablement of existing sensors' products, applying IsaacSensorPublicationAPI first.

    Args:
        context: Empty simulation context.
    """
    products = CameraSensor.define(context, ["/A", "/B"], provider=None).get_render_products()
    # Nothing to author authors nothing, not even the API.
    products.set_publication()
    np.testing.assert_array_equal(products.has_api("IsaacSensorPublicationAPI").numpy(), [[False], [False]])
    products.set_publication(provider="lite.vk")
    np.testing.assert_array_equal(products.has_api("IsaacSensorPublicationAPI").numpy(), [[True], [True]])
    assert products.get_attribute_values("isaac:sensor:provider") == ["lite.vk", "lite.vk"]
    # Each call authors only what it is given, on the selected products.
    products.set_publication(host=2, enabled=False, indices=np.array([1]))
    products.set_publication(provider="lite.gl", indices=np.array([0]))
    assert products.get_attribute_values("isaac:sensor:provider") == ["lite.gl", "lite.vk"]
    np.testing.assert_array_equal(
        products.get_attribute_values("isaac:sensor:host", indices=np.array([1])).numpy(), [[2]]
    )
    np.testing.assert_array_equal(
        products.get_attribute_values("isaac:sensor:enabled", indices=np.array([1])).numpy(), [[False]]
    )
    if context.backend == Backend.OVSTAGE:
        with pytest.raises(StatusError):
            products.get_attribute_values("isaac:sensor:host", indices=np.array([0]))
    with pytest.raises(IndexError):
        products.set_publication(enabled=True, indices=np.array([2]))
    with pytest.raises(TypeError):
        products.set_publication(host=-1)


@pytest.mark.parametrize("wrapper", [CameraSensor, LidarSensor, ImuSensor, StructuredLightSensor])
def test_publication_provider_host_and_enabled(context: UsdContext, wrapper: type) -> None:
    """Author the provider, host and enablement on every product of a new batch, and the default provider without them.

    Args:
        context: Empty simulation context.
        wrapper: Sensor class whose ``define`` binding is checked.
    """
    textures = TEXTURES if wrapper is StructuredLightSensor else {}
    products = wrapper.define(
        context, ["/A", "/B"], provider="lite.gl", host=3, enabled=False, **textures
    ).get_render_products()
    assert products.get_attribute_values("isaac:sensor:provider") == ["lite.gl", "lite.gl"]
    np.testing.assert_array_equal(products.get_attribute_values("isaac:sensor:host").numpy().reshape(-1), [3, 3])
    np.testing.assert_array_equal(products.get_attribute_values("isaac:sensor:enabled").numpy(), [[False], [False]])
    # The attributes are those of IsaacSensorPublicationAPI, which define() applies when it authors one of them.
    np.testing.assert_array_equal(products.has_api("IsaacSensorPublicationAPI").numpy(), [[True], [True]])
    plain = wrapper.define(context, "/C", **textures).get_render_products()
    # Without the keywords, the product names the class's default provider, and the host and enablement are not
    # authored: rendered sensors default to the RTX renderer's ID and physics sensors to the physics provider's token.
    default = "physics" if issubclass(wrapper, PhysicsSensor) else "full.rtx"
    assert default == wrapper.DEFAULT_PROVIDER
    assert plain.get_attribute_values("isaac:sensor:provider") == [default]
    np.testing.assert_array_equal(plain.has_api("IsaacSensorPublicationAPI").numpy(), [[True]])
    if context.backend == Backend.OPENUSD:
        # OpenUSD reads the API's fallbacks.
        np.testing.assert_array_equal(plain.get_attribute_values("isaac:sensor:host").numpy(), [[0]])
        np.testing.assert_array_equal(plain.get_attribute_values("isaac:sensor:enabled").numpy(), [[True]])
    else:
        for name in ("isaac:sensor:host", "isaac:sensor:enabled"):
            with pytest.raises(StatusError):
                plain.get_attribute_values(name)
    # provider=None authors no token, and without an attribute to author, no API either.
    untokened = wrapper.define(context, "/E", provider=None, **textures).get_render_products()
    np.testing.assert_array_equal(untokened.has_api("IsaacSensorPublicationAPI").numpy(), [[False]])
    for name in ("isaac:sensor:provider", "isaac:sensor:host", "isaac:sensor:enabled"):
        with pytest.raises(StatusError):
            untokened.get_attribute_values(name)
    with pytest.raises(TypeError):
        wrapper.define(context, "/D", host=-1, **textures)
    assert not Prim.resolve_paths(context, "/D", raise_on_mixed_paths=False)[0]
    if context.backend == Backend.OVSTAGE:
        # OVStage refuses a token with an embedded NUL, so authoring the provider fails after the prims exist.
        with pytest.raises(StatusError, match="embedded NUL"):
            wrapper.define(context, ["/F/A", "/F/B"], provider="a\0b", **textures)
        assert not Prim.resolve_paths(context, "/F", raise_on_mixed_paths=False)[0]
