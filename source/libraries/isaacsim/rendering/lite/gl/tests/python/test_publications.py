# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
"""Test OpenGL participant publication, picking and scene synchronization on an orchestration worker."""

import gc
import os
import re
import subprocess
import sys
from collections.abc import Iterator
from contextlib import closing
from pathlib import Path

import numpy as np
import pytest
from isaacsim import simulation as orchestration
from isaacsim.common.exceptions import StatusCode, StatusError
from isaacsim.common.frames import decode_frame_metadata, frame_attribute
from isaacsim.common.interfaces import ISimulationView
from isaacsim.context.local import make_local_context
from isaacsim.context.usd import Backend, UsdContext, make_usd_context
from isaacsim.rendering import manager
from isaacsim_test import SIMULATION_STAGE_HEADER, simulation_stage_header

gl = pytest.importorskip("isaacsim.rendering.lite.gl")

SCENE = SIMULATION_STAGE_HEADER + """def Cube "Cube" {
 double size = 1
}
def Camera "Camera" {
 double3 xformOp:translate = (0, 0, 5)
 uniform token[] xformOpOrder = ["xformOp:translate"]
}
def RenderVar "Color" {
 string sourceName = "LdrColor"
}
def RenderProduct "Product" {
 rel camera = </Camera>
 rel orderedVars = [</Color>]
 int2 resolution = (64, 48)
}
"""
# SCENE is in meters, as every simulation stage is, and depth images hold meters.
METERS_PER_UNIT = 1.0
# SCENE with a depth output on /Product beside its color output.
DEPTH_SCENE = (
    SCENE.replace("rel orderedVars = [</Color>]", "rel orderedVars = [</Color>, </Depth>]")
    + 'def RenderVar "Depth" {\n string sourceName = "DistanceToImagePlaneSD"\n}\n'
)
# The pixel at the center of a 64 x 48 product, as (column, row).
CENTER = (32, 24)


def _make_renderer(products: list[str], provider: str = "lite.gl") -> manager.Renderer:
    """Create a renderer participant.

    Args:
        products: RenderProduct paths to render from the start.
        provider: Renderer implementation to exercise.

    Returns:
        The renderer participant.
    """
    config = manager.RendererConfig()
    config.render_products = products
    if provider == "lite.vk":
        vk = pytest.importorskip("isaacsim.rendering.lite.vk")
        config.provider_config = vk.VkConfig()
    else:
        config.provider_config = gl.GlConfig()
    return manager.make_renderer(config)


def _pixel_pick(request_id: int, column: int, row: int, size: tuple[int, int] = (64, 48)) -> manager.PickRequest:
    """Request a pick of one pixel; OpenGL answers at the pixel's center, where a depth image samples it.

    Args:
        request_id: Identifier of the request.
        column: Pixel column.
        row: Pixel row.
        size: Product width and height.

    Returns:
        The pick request.
    """
    width, height = size
    return manager.PickRequest(request_id, column / width, row / height, (column + 1) / width, (row + 1) / height)


def _center_depth(stage: UsdContext, product: str = "/Product", variable: str = "/Depth") -> float:
    """Read the depth, in meters, at the center pixel of a product's latest depth image.

    Args:
        stage: Stage the renderer publishes to.
        product: RenderProduct path.
        variable: Depth RenderVar path.

    Returns:
        The depth at :data:`CENTER`.
    """
    column, row = CENTER
    return float(stage.read(variable, frame_attribute(product))[1].numpy()[0][row, column, 0])


@pytest.mark.parametrize("name_length", [1022, 1023])
def test_pick_path_capacity(name_length: int) -> None:
    """Return complete paths, or answer with no hits when a hit's path cannot fit its terminating byte.

    Args:
        name_length: Length of the picked prim name.
    """
    name = "C" * name_length
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(SCENE.replace('Cube "Cube"', f'Cube "{name}"'))
    try:
        with (
            orchestration.make_simulation(stage.stage_id) as simulation,
            closing(make_local_context(stage.stage_id, Backend.OVSTAGE)) as context,
        ):
            simulation.create()
            simulation.attach_participant("lite_gl", _make_renderer(["/Product"]), position=1)
            # Once the run started, a request is input to it; before, it would go to the stage, whose product has no
            # pick request attribute.
            simulation.step(20_000_000)
            manager.request_pick(context, "/Product", _pixel_pick(1, *CENTER))
            simulation.step(20_000_000)
            paths = manager.read_pick(context, "/Product").paths
            assert paths == ([f"/{name}"] if name_length == 1022 else [])
    finally:
        stage.close()


def _check_camera_motion_then_geometry_edit(diagnostic: bool) -> None:
    """Camera movement must preserve the scene cache for a subsequent geometry edit.

    Args:
        diagnostic: Whether to also write an attribute no renderer reads beside the camera move.
    """
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(DEPTH_SCENE)
    try:
        with (
            orchestration.make_simulation(stage.stage_id) as simulation,
            closing(make_local_context(stage.stage_id, Backend.OVSTAGE)) as context,
        ):
            simulation.create()
            simulation.attach_participant("lite_gl", _make_renderer(["/Product"]), position=1)
            simulation.step(20_000_000)

            if diagnostic:
                context.write("/Cube", "custom:diagnostic", (np.ones((1,), dtype=np.int64),))
            camera = np.eye(4)
            camera[3, 2] = 6.0
            context.write(["/Camera"], "omni:xform", camera.reshape(1, 4, 4))
            simulation.step(20_000_000)
            assert _center_depth(stage) == pytest.approx(5.5 * METERS_PER_UNIT, rel=1e-3)
            context.write(["/Cube"], "size", [2.0])
            simulation.step(20_000_000)
            assert _center_depth(stage) == pytest.approx(5.0 * METERS_PER_UNIT, rel=1e-3)
    finally:
        stage.close()


@pytest.mark.parametrize("diagnostic", [False, True])
def test_camera_motion_does_not_force_a_full_resync(diagnostic: bool) -> None:
    """Check depth and the incremental edit path in a fresh, profiling-enabled backend.

    Args:
        diagnostic: Whether an attribute no renderer reads is written beside the camera move.
    """
    # Profiling is cached on first use, so isolate this from other renderer tests.
    command = (
        f"import runpy; runpy.run_path({str(Path(__file__).resolve())!r})"
        f"['_check_camera_motion_then_geometry_edit']({diagnostic!r})"
    )
    result = subprocess.run(
        [sys.executable, "-c", command],
        env={**os.environ, "OVR_PROFILE_NATIVE_PHASES": "1"},
        capture_output=True,
        text=True,
        timeout=30,
        check=False,
    )
    assert result.returncode == 0, result.stderr
    modes = [
        mode
        for mode in re.findall(r"^OVRSCENECHANGE ordinal=\d+ mode=(\S+)", result.stderr, re.MULTILINE)
        if mode != "unchanged"
    ]
    # The first frame reads the whole scene, and the camera move reads only its changes. The size edit may read the
    # whole scene again.
    assert len(modes) == 3 and modes[0] == "full" and modes[1] != "full", modes


@pytest.mark.xfail(
    raises=AssertionError,
    strict=True,
    reason="OpenGL's scene mirror restructures for a new column of an attribute OpenGL does not read",
)
def test_an_attribute_opengl_does_not_read_leaves_its_mirror_alone() -> None:
    """A column no OpenGL input reads, written beside a camera move, causes no mirror rewrite."""
    command = f"import runpy; runpy.run_path({str(Path(__file__).resolve())!r})['_check_camera_motion_then_geometry_edit'](True)"
    result = subprocess.run(
        [sys.executable, "-c", command],
        env={**os.environ, "ISAACSIM_LITE_GL_PROFILE": "1"},
        capture_output=True,
        text=True,
        timeout=30,
        check=False,
    )
    if result.returncode != 0:
        pytest.fail(result.stderr[-3000:])
    # Only the first frame builds the mirror; the size edit patches one column.
    rewrites = re.findall(r"^LITEGLSCENE mirror=full ", result.stderr, re.MULTILINE)
    assert len(rewrites) == 1, result.stderr


def test_depth_is_in_meters() -> None:
    """Camera-forward depth is in meters, the units of every simulation stage, and root metadata is no mirrored prim."""
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(DEPTH_SCENE)
    try:
        with orchestration.make_simulation(stage.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("lite_gl", _make_renderer(["/Product"]), position=1)
            simulation.step(20_000_000)
            np.testing.assert_allclose(_center_depth(stage), 4.5, rtol=1e-3)
    finally:
        stage.close()


@pytest.mark.parametrize("meters_per_unit", [0.01, 2.0])
def test_a_stage_renderer_converts_depth_from_other_stage_units(meters_per_unit: float) -> None:
    """A stage renderer, which renders any OVStage stage without a simulation, scales depth by its metersPerUnit.

    Args:
        meters_per_unit: Units of the rendered stage.
    """
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(DEPTH_SCENE)
    try:
        # The context checked the convention when it created the stage; a write of the root metadata is not checked.
        stage.write("/", "usd-metadata:metersPerUnit", np.asarray([meters_per_unit]))
        config = manager.RendererConfig()
        config.render_products = ["/Product"]
        config.provider_config = gl.GlConfig()
        with manager.StageRenderer(stage.stage_id, config) as renderer:
            renderer.render()
            np.testing.assert_allclose(_center_depth(stage), 4.5 * meters_per_unit, rtol=1e-3)
    finally:
        stage.close()


@pytest.mark.parametrize("provider", ["lite.gl", "lite.vk"])
@pytest.mark.parametrize("journal", [False, True])
@pytest.mark.parametrize("light", [False, True])
def test_live_transforms_keep_attached_camera_and_picks_coherent(journal: bool, light: bool, provider: str) -> None:
    """Retain camera and mesh poses across direct updates and subsequent geometry edits.

    Args:
        journal: Whether to publish internal physics bookkeeping alongside the poses.
        light: Whether the moving rig also carries a light.
        provider: Renderer implementation to exercise.
    """
    # Parent inheritance uses the hierarchy input. Absolute world columns are
    # authoritative per node when expired history prevents proving their origin.
    scene = DEPTH_SCENE.replace(
        'def Cube "Cube" {\n double size = 1\n}',
        """def Xform "Rig" {
 custom matrix4d omni:xform = ((1,0,0,0),(0,1,0,0),(0,0,1,0),(0,0,0,1))
 def Cube "Cube" {
  double size = 1
  color3f[] primvars:displayColor = [(0.7, 0.4, 0.2)]
 }
 def Camera "Camera" {
  double3 xformOp:translate = (0, 0, 5)
  uniform token[] xformOpOrder = ["xformOp:translate"]
 }
}""",
    )
    if light:
        scene = scene.replace(
            'def Xform "Rig" {', 'def Xform "Rig" {\n def DistantLight "Light" {\n float inputs:intensity = 3000\n }'
        )
    scene += """
def DomeLight "FixtureFill" {
 float inputs:intensity = 1000
}
def RenderProduct "Attached" {
 rel camera = </Rig/Camera>
 rel orderedVars = [</Color>, </Depth>]
 int2 resolution = (64, 48)
}
def Scope "_IsaacSimTransformJournal" {
 custom uchar[] omni:isaac:transformJournal = [0]
}
"""
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(scene)
    try:
        with (
            orchestration.make_simulation(stage.stage_id) as simulation,
            closing(make_local_context(stage.stage_id, Backend.OVSTAGE)) as context,
        ):
            simulation.create()
            simulation.attach_participant(
                provider.replace(".", "_"), _make_renderer(["/Product", "/Attached"], provider), position=1
            )
            simulation.step(20_000_000)
            original = stage.read("/Color", frame_attribute("/Product"))[1].numpy()[0].copy()
            for update, offset in enumerate((2.0, -2.0, 0.0), start=1):
                world = np.eye(4)
                world[3, 0] = offset
                context.write(["/Rig"], "omni:xform", world.reshape(1, 4, 4))
                if journal:
                    context.write(
                        ["/_IsaacSimTransformJournal"],
                        "omni:isaac:transformJournal",
                        np.array([[update]], dtype=np.uint8),
                    )
                for product in ("/Attached", "/Product"):
                    manager.request_pick(context, product, _pixel_pick(update, *CENTER))
                simulation.step(20_000_000)
                # The attached camera rides the rig, so it sees the cube's top 4.5 units below wherever the rig moved.
                assert manager.read_pick(context, "/Attached").paths == ["/Rig/Cube"]
                assert _center_depth(stage, "/Attached") == pytest.approx(4.5 * METERS_PER_UNIT, rel=1e-3)
                if offset:
                    assert manager.read_pick(context, "/Product").paths == []
                    assert _center_depth(stage) == np.inf
                    assert not np.array_equal(stage.read("/Color", frame_attribute("/Product"))[1].numpy()[0], original)
                else:
                    assert manager.read_pick(context, "/Product").paths == ["/Rig/Cube"]
                    assert _center_depth(stage) == pytest.approx(4.5 * METERS_PER_UNIT, rel=1e-3)
            # A non-transform edit must recover from a stale mirror and rebuild the changed geometry.
            context.write(["/Rig/Cube"], "size", [2.0])
            for product in ("/Attached", "/Product"):
                manager.request_pick(context, product, _pixel_pick(4, *CENTER))
            simulation.step(20_000_000)
            for product in ("/Attached", "/Product"):
                assert manager.read_pick(context, product).paths == ["/Rig/Cube"], product
                assert _center_depth(stage, product) == pytest.approx(4.0 * METERS_PER_UNIT, rel=1e-3), product
            # A transform-only move right after the rebuild follows the rig: the attached camera still sees the cube,
            # the fixed one does not.
            world = np.eye(4)
            world[3, 0] = 2.0
            context.write(["/Rig"], "omni:xform", world.reshape(1, 4, 4))
            for product in ("/Attached", "/Product"):
                manager.request_pick(context, product, _pixel_pick(5, *CENTER))
            simulation.step(20_000_000)
            assert manager.read_pick(context, "/Attached").paths == ["/Rig/Cube"]
            assert manager.read_pick(context, "/Product").paths == []
            assert _center_depth(stage, "/Attached") == pytest.approx(4.0 * METERS_PER_UNIT, rel=1e-3)
            assert _center_depth(stage) == np.inf
    finally:
        stage.close()


@pytest.mark.parametrize("journal", [False, True])
@pytest.mark.parametrize("light", [False, True])
def test_picks_do_not_take_transform_frames_off_the_incremental_path(journal: bool, light: bool) -> None:
    """A frame that moves the rig and carries picks reads only its changes, never the whole scene.

    Args:
        journal: Whether to publish internal physics bookkeeping alongside the poses.
        light: Whether a moving light requires the batched mirror fallback.
    """
    result = _run_in_fresh_process(
        "test_live_transforms_keep_attached_camera_and_picks_coherent",
        journal,
        light,
        "lite.gl",
        OVR_PROFILE_NATIVE_PHASES="1",
    )
    assert result.returncode == 0, result.stderr[-3000:]
    changes = [
        (int(ordinal), mode)
        for ordinal, mode in re.findall(r"^OVRSCENECHANGE ordinal=(\d+) mode=(\S+)", result.stderr, re.MULTILINE)
        if mode != "unchanged"
    ]
    modes = [mode for _, mode in changes]
    # The synthetic bookkeeping bytes are not a physics journal. The first frame builds the scene; the three rig moves
    # with their picks, the size edit and the last move read only their changes.
    assert len(modes) >= 6 and modes[0] == "full", modes
    assert set(modes[1:4]) <= {"transform", "delta"} and set(modes[5:]) <= {"transform", "delta"}, modes
    # The rig moves publish their poses directly, so the size edit may rebuild the renderer's mirror from what the
    # frames retained, which reports a full change; the acquisitions below show it does not read the stage. The
    # renderer reads the stage completely only up to the first rig move: for the scene, the stage input record's first
    # appearance and the run's start, whose writes the record cannot account for.
    acquisitions = [
        int(ordinal) for ordinal in re.findall(r"^OVRSCENEACQUIRE ordinal=(\d+)", result.stderr, re.MULTILINE)
    ]
    assert acquisitions and max(acquisitions) <= changes[1][0], (acquisitions, changes)


def test_picks_leave_rig_moves_transform_only() -> None:
    """Pick requests and their answers are renderer output, so each frame that moves the rig is a transform update."""
    result = _run_in_fresh_process(
        "test_live_transforms_keep_attached_camera_and_picks_coherent",
        False,
        False,
        "lite.gl",
        OVR_PROFILE_NATIVE_PHASES="1",
    )
    if result.returncode != 0:
        pytest.fail(result.stderr[-3000:])
    modes = [
        mode
        for mode in re.findall(r"^OVRSCENECHANGE ordinal=\d+ mode=(\S+)", result.stderr, re.MULTILINE)
        if mode != "unchanged"
    ]
    # The first frame builds the scene, and the three rig moves with their picks update transforms only.
    assert modes[1:4] == ["transform"] * 3, modes


@pytest.mark.parametrize("provider", ["lite.gl", "lite.vk"])
def test_native_instances_keep_logical_placement_after_pose_and_geometry_edits(provider: str) -> None:
    """Render distinct native placements without drawing their unplaced prototype.

    Args:
        provider: Renderer implementation to exercise.
    """
    scene = DEPTH_SCENE.replace(
        'def Cube "Cube" {\n double size = 1\n}',
        """def Xform "Source" {
 double3 xformOp:translate = (10, 0, 0)
 uniform token[] xformOpOrder = ["xformOp:translate"]
 def Cube "Shape" {
  double size = 1
 }
}
def Xform "Left" (
 instanceable = true
 prepend references = </Source>
) {
 double3 xformOp:translate = (-2, 0, 0)
 uniform token[] xformOpOrder = ["xformOp:translate"]
}
def Xform "Right" (
 instanceable = true
 prepend references = </Source>
) {
 double3 xformOp:translate = (2, 0, 1)
 uniform token[] xformOpOrder = ["xformOp:translate"]
}""",
    )
    for name, x in (("Left", -2), ("Right", 2)):
        scene += f"""
def Camera "{name}Eye" {{
 double3 xformOp:translate = ({x}, 0, 5)
 uniform token[] xformOpOrder = ["xformOp:translate"]
}}
def RenderProduct "{name}View" {{
 rel camera = </{name}Eye>
 rel orderedVars = [</Color>, </Depth>]
 int2 resolution = (64, 48)
}}
"""
    products = ["/Product", "/LeftView", "/RightView"]
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(scene)
    try:
        with (
            orchestration.make_simulation(stage.stage_id) as simulation,
            closing(make_local_context(stage.stage_id, Backend.OVSTAGE)) as context,
        ):
            simulation.create()
            simulation.attach_participant(provider.replace(".", "_"), _make_renderer(products, provider), position=1)
            # Once the run started, a request is input to it; before, it would go to the stage, whose product has no
            # pick request attribute.
            simulation.step(20_000_000)
            for request, expected in enumerate(
                (
                    ([], ["/Left/Shape"], ["/Right/Shape"]),
                    (["/Left/Shape"], [], ["/Right/Shape"]),
                    (["/Left/Shape"], [], ["/Right/Shape"]),
                ),
                start=1,
            ):
                if request == 2:
                    context.write(["/Left"], "omni:xform", np.eye(4).reshape(1, 4, 4))
                elif request == 3:
                    context.write(["/Source/Shape"], "size", [2.0])
                for product in products:
                    manager.request_pick(context, product, _pixel_pick(request, *CENTER))
                simulation.step(20_000_000)
                for product, paths in zip(products, expected, strict=True):
                    assert manager.read_pick(context, product).paths == paths, product
                # Live writes to the source prim do not recompose its USD references.
                # Reconstructing backend geometry must nevertheless retain Left's authored pose.
                if request == 3:
                    assert float(stage.read("/Source/Shape", "size")[0].numpy().reshape(-1)[0]) == 2.0
                near = 4.5
                far = 3.5
                assert _center_depth(stage, products[0]) == (
                    np.inf if request == 1 else pytest.approx(near * METERS_PER_UNIT, rel=1e-3)
                )
                assert _center_depth(stage, products[1]) == (
                    pytest.approx(near * METERS_PER_UNIT, rel=1e-3) if request == 1 else np.inf
                )
                assert _center_depth(stage, products[2]) == pytest.approx(far * METERS_PER_UNIT, rel=1e-3)
    finally:
        stage.close()


def _check_material_light_and_camera_value_edits() -> None:
    """Keep resident geometry while shared input changes material, light, and camera values."""
    scene = SCENE.replace(
        " double size = 1",
        " double size = 1\n rel material:binding = </Material>",
    ).replace(
        'def Camera "Camera" {',
        'def Camera "Camera" {\n float focalLength = 50\n float horizontalAperture = 20.955',
    )
    scene += """
def Material "Material" {
 token outputs:surface.connect = </Material/Surface.outputs:surface>
 def Shader "Surface" {
  uniform token info:id = "UsdPreviewSurface"
  color3f inputs:diffuseColor = (1, 0, 0)
  token outputs:surface
 }
}
def DomeLight "Dome" {
 float inputs:intensity = 1000
}
"""
    scene += """
# Keep this network populated before the live binding edit.
def Cube "BlueSource" {
 double size = 1
 rel material:binding = </BlueMaterial>
 double3 xformOp:translate = (20, 0, 0)
 uniform token[] xformOpOrder = ["xformOp:translate"]
}
def Material "BlueMaterial" {
 token outputs:surface.connect = </BlueMaterial/Surface.outputs:surface>
 def Shader "Surface" {
  uniform token info:id = "UsdPreviewSurface"
  color3f inputs:diffuseColor = (0, 0, 1)
  token outputs:surface
 }
}
"""
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(scene)
    try:
        with (
            orchestration.make_simulation(stage.stage_id) as simulation,
            closing(make_local_context(stage.stage_id, Backend.OVSTAGE)) as context,
        ):
            simulation.create()
            simulation.attach_participant("lite_gl", _make_renderer(["/Product"]), position=1)
            simulation.step(20_000_000)
            original = stage.read("/Color", frame_attribute("/Product"))[1].numpy()[0].copy()
            assert original[24, 32, 0] > original[24, 32, 1]
            print("VALUE_EDITS_START", file=sys.stderr, flush=True)
            context.write(["/Material/Surface"], "inputs:diffuseColor", np.array([[0, 1, 0]], dtype=np.float32))
            simulation.step(20_000_000)
            green = stage.read("/Color", frame_attribute("/Product"))[1].numpy()[0].copy()
            assert green[24, 32, 1] > green[24, 32, 0]
            context.write(["/Dome"], "inputs:intensity", np.array([2000], dtype=np.float32))
            simulation.step(20_000_000)
            brighter = stage.read("/Color", frame_attribute("/Product"))[1].numpy()[0].copy()
            assert not np.array_equal(green, brighter)
            context.write(["/Camera"], "focalLength", np.array([35], dtype=np.float32))
            simulation.step(20_000_000)
            wider = stage.read("/Color", frame_attribute("/Product"))[1].numpy()[0].copy()
            assert not np.array_equal(brighter, wider)
            print("VALUE_EDITS_END", file=sys.stderr, flush=True)
            context.write(["/Cube"], "size", [2.0])
            simulation.step(20_000_000)
            larger = stage.read("/Color", frame_attribute("/Product"))[1].numpy()[0]
            assert not np.array_equal(wider, larger)
            context.write(["/Cube"], "material:binding", [["/BlueMaterial"]])
            simulation.step(20_000_000)
            rebound = stage.read("/Color", frame_attribute("/Product"))[1].numpy()[0]
            assert rebound[24, 32, 2] > rebound[24, 32, 1]
    finally:
        stage.close()


def test_material_light_and_camera_value_edits_reuse_resident_geometry() -> None:
    """Changed shader/light values and camera optics refresh without a GL geometry rebuild."""
    result = _run_in_fresh_process("_check_material_light_and_camera_value_edits", ISAACSIM_LITE_GL_PROFILE="1")
    assert result.returncode == 0, result.stderr[-5000:]
    values, geometry = result.stderr.split("VALUE_EDITS_START", 1)[1].split("VALUE_EDITS_END", 1)
    assert "LITEGLPROF rebuild " not in values, values
    assert "LITEGLPROF rebuild " in geometry, geometry
    assert "LITEGLSCENE mirror=columns" in geometry, geometry
    assert "LITEGLSCENE mirror=full" not in geometry, geometry


def _check_population_update_notification(provider: str) -> None:
    """Exercise a population notification through the providers' public C ABI.

    Args:
        provider: Renderer implementation to exercise.
    """
    import ctypes

    import isaacsim.usd.ovstage
    import ovstage
    from ovrtx._src import bindings

    if provider == "lite.gl":
        path = gl.GlConfig().library
    else:
        vk = pytest.importorskip("isaacsim.rendering.lite.vk")
        path = vk.provider_library()
    api = ctypes.CDLL(str(path))
    pointer = ctypes.POINTER
    handle = pointer(bindings.ovrtx_renderer_t)
    functions = {
        "initialize": (bindings.ovrtx_result_t, [pointer(bindings.ovrtx_config_t)]),
        "shutdown": (bindings.ovrtx_result_t, []),
        "get_last_error": (bindings.ovx_string_t, []),
        "create_renderer": (bindings.ovrtx_result_t, [pointer(bindings.ovrtx_config_t), pointer(handle)]),
        "detach_ovstage": (bindings.ovrtx_result_t, [handle]),
        "destroy_renderer": (bindings.ovrtx_result_t, [handle]),
        "attach_ovstage": (bindings.ovrtx_result_t, [handle, ctypes.c_void_p]),
        "update_from_stage": (bindings.ovrtx_enqueue_result_t, [handle, ctypes.c_int64]),
        "step_with_stage": (
            bindings.ovrtx_enqueue_result_t,
            [
                handle,
                bindings.ovrtx_render_product_set_t,
                ctypes.c_double,
                ctypes.c_int64,
                pointer(bindings.ovrtx_step_result_handle_t),
            ],
        ),
        "fetch_results": (
            bindings.ovrtx_result_t,
            [
                handle,
                bindings.ovrtx_step_result_handle_t,
                bindings.ovrtx_timeout_t,
                pointer(bindings.ovrtx_render_product_set_outputs_t),
            ],
        ),
        "destroy_results": (bindings.ovrtx_result_t, [handle, bindings.ovrtx_step_result_handle_t]),
        "map_render_var_output": (
            bindings.ovrtx_result_t,
            [
                handle,
                bindings.ovrtx_render_var_output_handle_t,
                pointer(bindings.ovrtx_map_output_description_t),
                bindings.ovrtx_timeout_t,
                pointer(bindings.ovrtx_render_var_output_t),
            ],
        ),
        "unmap_render_var_output": (
            bindings.ovrtx_result_t,
            [handle, bindings.ovrtx_render_var_output_map_handle_t, bindings.ovrtx_cuda_sync_t],
        ),
    }
    for name, (result, args) in functions.items():
        function = getattr(api, "ovrtx_" + name)
        function.restype = result
        function.argtypes = args
    config = bindings.ovrtx_config_t([])
    assert api.ovrtx_initialize(ctypes.byref(config)).status == 0
    scene = simulation_stage_header(timeCodesPerSecond=1) + """    def Cube "Cube" {
     double size.timeSamples = {0:1, 1:3}
    }
    def Camera "Camera" {
     double3 xformOp:translate = (0,0,5)
     uniform token[] xformOpOrder = ["xformOp:translate"]
    }
    def RenderVar "Depth" {
     string sourceName = "DistanceToImagePlaneSD"
    }
    def RenderProduct "Product" {
     rel camera = </Camera>
     rel orderedVars = [</Depth>]
     int2 resolution = (64,48)
    }
    """
    with ovstage.Stage("population-notification") as stage:
        ovstage.population.open_usd_from_string_with_desc(
            stage,
            scene,
            # OVStage orders writes by signed ordinals, so data and frames can come before ordinal one.
            ordinal=-1,
            time=0,
            descs=ovstage.population.Desc(
                domains=ovstage.PopulationDomain.RENDERING, stage_metadata_paths=["metersPerUnit"]
            ),
        )
        stage.advance_write_floor(-1).wait()
        renderer = handle()
        assert api.ovrtx_create_renderer(ctypes.byref(config), ctypes.byref(renderer)).status == 0
        try:
            assert api.ovrtx_attach_ovstage(renderer, isaacsim.usd.ovstage.get_stage_pointer(stage)).status == 0

            def depth(ordinal: int) -> float:
                assert api.ovrtx_update_from_stage(renderer, ordinal).status == 0
                names = (bindings.ovx_string_t * 1)(bindings.ovx_string_t("/Product"))
                products = bindings.ovrtx_render_product_set_t(names, 1)
                result = bindings.ovrtx_step_result_handle_t()
                assert api.ovrtx_step_with_stage(renderer, products, 1 / 60, ordinal, ctypes.byref(result)).status == 0
                try:
                    outputs = bindings.ovrtx_render_product_set_outputs_t()
                    assert (
                        api.ovrtx_fetch_results(
                            renderer, result, bindings.ovrtx_timeout_t(0), ctypes.byref(outputs)
                        ).status
                        == 0
                    )
                    assert outputs.output_count == 1 and outputs.outputs[0].output_frame_count == 1
                    frame = outputs.outputs[0].output_frames[0]
                    assert frame.render_var_count == 1
                    mapped = bindings.ovrtx_render_var_output_t()
                    assert (
                        api.ovrtx_map_render_var_output(
                            renderer,
                            frame.output_render_vars[0].output_handle,
                            ctypes.byref(bindings.ovrtx_map_output_description_t(1, None)),
                            bindings.ovrtx_timeout_t(0),
                            ctypes.byref(mapped),
                        ).status
                        == 0
                    )
                    try:
                        assert mapped.num_tensors == 1
                        tensor = mapped.tensors[0].dl.contents
                        assert tensor.dtype.code.value == 2 and tensor.dtype.bits == 32
                        assert tuple(tensor.shape[i] for i in range(tensor.ndim)) == (48, 64, 1)
                        data = ctypes.cast(tensor.data + tensor.byte_offset, pointer(ctypes.c_float))
                        return float(data[24 * 64 + 32])
                    finally:
                        assert (
                            api.ovrtx_unmap_render_var_output(
                                renderer, mapped.map_handle, bindings.ovrtx_cuda_sync_t()
                            ).status
                            == 0
                        )
                finally:
                    assert api.ovrtx_destroy_results(renderer, result).status == 0

            # Frames render at ordinals at and before zero too.
            earliest = depth(-1)
            stage.advance_write_floor(0).wait()
            zero = depth(0)
            stage.advance_write_floor(1).wait()
            before = depth(1)
            ovstage.population.update_from_usd_time(stage, ordinal=2, time=1)
            stage.advance_write_floor(2).wait()
            after = depth(2)
            print("POPULATION", provider, "before", before, "after", after, flush=True)
        finally:
            assert api.ovrtx_detach_ovstage(renderer).status == 0, str(api.ovrtx_get_last_error())
            cleaned = api.ovrtx_destroy_renderer(renderer)
            assert cleaned.status == 0, str(api.ovrtx_get_last_error())
    assert api.ovrtx_shutdown().status == 0
    np.testing.assert_allclose([earliest, zero, before, after], [4.5, 4.5, 4.5, 3.5], rtol=1e-3)


@pytest.mark.parametrize("provider", ["lite.gl", "lite.vk"])
def test_population_update_notification_refreshes_time_sampled_geometry(provider: str) -> None:
    """A population edit can omit change-range rows; its notification must reacquire current input.

    Args:
        provider: Renderer implementation to exercise.
    """
    result = _run_in_fresh_process("_check_population_update_notification", provider)
    assert result.returncode == 0, result.stdout + result.stderr[-5000:]


def _check_sparse_geometry_edit(edit: str) -> None:
    """Change an existing geometry column without rewriting the other mirror columns.

    Args:
        edit: Whether to change visibility or mesh points.
    """
    scene = DEPTH_SCENE.replace(" double size = 1", ' double size = 1\n token visibility = "inherited"')
    if edit == "points":
        scene = scene.replace(
            'def Cube "Cube" {\n double size = 1\n token visibility = "inherited"\n}',
            """def Mesh "Cube" {
 point3f[] points = [(-0.5,-0.5,0), (0.5,-0.5,0), (0.5,0.5,0), (-0.5,0.5,0)]
 int[] faceVertexCounts = [4]
 int[] faceVertexIndices = [0,1,2,3]
 uniform token subdivisionScheme = "none"
}""",
        )
    scene += '\ndef DomeLight "Dome" {\n float inputs:intensity = 1000\n}\n'
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(scene)
    try:
        with (
            orchestration.make_simulation(stage.stage_id) as simulation,
            closing(make_local_context(stage.stage_id, Backend.OVSTAGE)) as context,
        ):
            simulation.create()
            simulation.attach_participant("lite_gl", _make_renderer(["/Product"]), position=1)
            simulation.step(20_000_000)
            original = stage.read("/Color", frame_attribute("/Product"))[1].numpy()[0].copy()
            assert _center_depth(stage) == pytest.approx((5.0 if edit == "points" else 4.5) * METERS_PER_UNIT, rel=1e-3)
            print("GEOMETRY_EDIT_START", file=sys.stderr, flush=True)
            if edit == "points":
                points = np.array([[[9.5, -0.5, 0], [10.5, -0.5, 0], [10.5, 0.5, 0], [9.5, 0.5, 0]]], dtype=np.float32)
                context.write(["/Cube"], "points", points)
            else:
                context.write(["/Cube"], "visibility", ["invisible"])
            simulation.step(20_000_000)
            assert _center_depth(stage) == np.inf
            changed = stage.read("/Color", frame_attribute("/Product"))[1].numpy()[0]
            assert not np.array_equal(original, changed)
    finally:
        stage.close()


@pytest.mark.parametrize("edit", ["visibility", "points"])
def test_geometry_value_edits_patch_the_private_mirror(edit: str) -> None:
    """Rebuild changed GL geometry while retaining unchanged private mirror columns.

    Args:
        edit: Whether to change visibility or mesh points.
    """
    result = _run_in_fresh_process("_check_sparse_geometry_edit", edit, ISAACSIM_LITE_GL_PROFILE="1")
    assert result.returncode == 0, result.stdout + result.stderr[-5000:]
    changes = result.stderr.split("GEOMETRY_EDIT_START", 1)[1]
    assert "LITEGLSCENE mirror=columns" in changes, changes
    assert "LITEGLSCENE mirror=full" not in changes, changes
    assert "LITEGLPROF rebuild " in changes, changes


def _check_sparse_transform_consumers() -> None:
    """Move one mesh among stationary meshes and back; depth and picks follow it, and an unchanged frame keeps it."""
    scene = DEPTH_SCENE
    for index in range(8):
        scene += f"""
def Cube "Stationary{index}" {{
 double size = 1
 double3 xformOp:translate = ({10 + index * 3}, 0, 0)
 uniform token[] xformOpOrder = ["xformOp:translate"]
}}
"""
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(scene)
    try:
        with (
            orchestration.make_simulation(stage.stage_id) as simulation,
            closing(make_local_context(stage.stage_id, Backend.OVSTAGE)) as context,
        ):
            simulation.create()
            simulation.attach_participant("lite_gl", _make_renderer(["/Product"]), position=1)
            simulation.step(20_000_000)
            assert _center_depth(stage) == pytest.approx(4.5 * METERS_PER_UNIT, rel=1e-3)
            print("SPARSE_TRANSFORMS_START", file=sys.stderr, flush=True)
            world = np.eye(4)
            world[3, 0] = 3.0
            context.write(["/Cube"], "omni:xform", world.reshape(1, 4, 4))
            manager.request_pick(context, "/Product", _pixel_pick(1, *CENTER))
            simulation.step(20_000_000)
            assert manager.read_pick(context, "/Product").paths == []
            assert _center_depth(stage) == np.inf
            print("SPARSE_TRANSFORMS_END", file=sys.stderr, flush=True)
            print("UNCHANGED_TRANSFORMS_START", file=sys.stderr, flush=True)
            simulation.step(20_000_000)
            assert _center_depth(stage) == np.inf
            print("UNCHANGED_TRANSFORMS_END", file=sys.stderr, flush=True)
            context.write(["/Cube"], "omni:xform", np.eye(4).reshape(1, 4, 4))
            manager.request_pick(context, "/Product", _pixel_pick(2, *CENTER))
            simulation.step(20_000_000)
            assert manager.read_pick(context, "/Product").paths == ["/Cube"]
            assert _center_depth(stage) == pytest.approx(4.5 * METERS_PER_UNIT, rel=1e-3)
    finally:
        stage.close()


def test_moving_one_mesh_among_stationary_meshes_writes_no_mirror_column() -> None:
    """Move one mesh among stationary meshes, with a pick: the mirror writes at most worlds, and nothing when unchanged.

    The pick's request and result are RenderProduct attributes that OpenGL does not mirror, so they restructure nothing.
    """
    result = _run_in_fresh_process("_check_sparse_transform_consumers", ISAACSIM_LITE_GL_PROFILE="1")
    assert result.returncode == 0, result.stdout + result.stderr[-5000:]
    phases = {
        phase: result.stderr.split(f"{phase}_TRANSFORMS_START", 1)[1].split(f"{phase}_TRANSFORMS_END", 1)[0]
        for phase in ("SPARSE", "UNCHANGED")
    }
    assert "LITEGLSCENE mirror=full" not in phases["SPARSE"], phases["SPARSE"]
    assert "LITEGLSCENE mirror=columns" not in phases["SPARSE"], phases["SPARSE"]
    assert "LITEGLSCENE mirror=" not in phases["UNCHANGED"], phases["UNCHANGED"]


@pytest.mark.parametrize("provider", ["lite.gl", "lite.vk"])
def test_a_client_write_of_the_derived_world_matrix_still_moves_the_prim(provider: str) -> None:
    """A client's write of ``omni:fabric:worldMatrix`` still moves the prim, in the stage and in the render.

    Writing ``omni:fabric:worldMatrix`` is deprecated: OVStage derives it, and poses belong in ``omni:xform`` and
    ``omni:resetXformStack``. The simulation keeps accepting the write for compatibility with clients that still send
    it, so the prim's derived world and its rendered placement follow the written matrix.

    Args:
        provider: Renderer implementation to exercise.
    """
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(DEPTH_SCENE)
    try:
        with (
            orchestration.make_simulation(stage.stage_id) as simulation,
            closing(make_local_context(stage.stage_id, Backend.OVSTAGE)) as context,
        ):
            simulation.create()
            simulation.attach_participant(
                provider.replace(".", "_"), _make_renderer(["/Product"], provider), position=1
            )
            simulation.step(20_000_000)
            assert _center_depth(stage) == pytest.approx(4.5 * METERS_PER_UNIT, rel=1e-3)
            for request, offset in enumerate((3.0, 0.0), start=1):
                world = np.eye(4)
                world[3, 0] = offset
                context.write(["/Cube"], "omni:fabric:worldMatrix", world.reshape(1, 4, 4))
                manager.request_pick(context, "/Product", _pixel_pick(request, *CENTER))
                simulation.step(20_000_000)
                moved = offset != 0.0
                assert manager.read_pick(context, "/Product").paths == ([] if moved else ["/Cube"])
                # Later steps keep the written world rather than deriving it again from the prim's local transform.
                for later_steps in range(3):
                    if later_steps:
                        simulation.step(20_000_000)
                    derived = np.asarray(context.read(["/Cube"], "omni:fabric:worldMatrix")).reshape(4, 4)
                    np.testing.assert_allclose(derived, world)
                    expected = np.inf if moved else pytest.approx(4.5 * METERS_PER_UNIT, rel=1e-3)
                    assert _center_depth(stage) == expected
    finally:
        stage.close()


def test_camera_lens_resolution_and_requested_products_update_the_rendered_products() -> None:
    """Render camera moves, lens and resolution edits, and changes to the requested products."""
    scene = DEPTH_SCENE.replace('def Camera "Camera" {', 'def Camera "Camera" {\n float focalLength = 50')
    scene += """
def Camera "OtherCamera" {
 double3 xformOp:translate = (2, 0, 5)
 uniform token[] xformOpOrder = ["xformOp:translate"]
}
def RenderProduct "Other" {
 rel camera = </OtherCamera>
 rel orderedVars = [</Color>, </Depth>]
 int2 resolution = (64, 48)
}
"""
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(scene)
    try:
        with (
            orchestration.make_simulation(stage.stage_id) as simulation,
            closing(make_local_context(stage.stage_id, Backend.OVSTAGE)) as context,
        ):
            simulation.create()
            renderer = _make_renderer(["/Product"])
            simulation.attach_participant("lite_gl", renderer, position=1)
            simulation.step(20_000_000)
            simulation.step(20_000_000)
            world = np.eye(4)
            world[3, 2] = 6
            context.write(["/Camera"], "omni:xform", world.reshape(1, 4, 4))
            simulation.step(20_000_000)
            assert _center_depth(stage) == pytest.approx(5.5 * METERS_PER_UNIT, rel=1e-3)
            simulation.step(20_000_000)
            original = stage.read("/Depth", frame_attribute("/Product"))[1].numpy()[0].copy()
            context.write(["/Camera"], "focalLength", np.array([35], dtype=np.float32))
            simulation.step(20_000_000)
            wider = stage.read("/Depth", frame_attribute("/Product"))[1].numpy()[0]
            assert np.count_nonzero(np.isfinite(wider)) < np.count_nonzero(np.isfinite(original))
            assert _center_depth(stage) == pytest.approx(5.5 * METERS_PER_UNIT, rel=1e-3)
            simulation.step(20_000_000)
            context.write(["/Product"], "resolution", np.array([[80, 60]], dtype=np.int32))
            simulation.step(20_000_000)
            resized = stage.read("/Depth", frame_attribute("/Product"))[1].numpy()[0]
            assert resized.shape == (60, 80, 1)
            assert float(resized[30, 40, 0]) == pytest.approx(5.5 * METERS_PER_UNIT, rel=1e-3)
            simulation.step(20_000_000)
            renderer.add_product("/Other")
            renderer.set_product_enabled("/Other", True)
            renderer.set_product_enabled("/Product", False)
            simulation.step(20_000_000)
            assert _center_depth(stage, "/Other") == np.inf
            simulation.step(20_000_000)
            renderer.set_product_enabled("/Product", True)
            simulation.step(20_000_000)
            assert _center_depth(stage, "/Other") == np.inf
            resized = stage.read("/Depth", frame_attribute("/Product"))[1].numpy()[0]
            assert resized.shape == (60, 80, 1)
            assert float(resized[30, 40, 0]) == pytest.approx(5.5 * METERS_PER_UNIT, rel=1e-3)
            renderer.set_product_enabled("/Other", False)
            simulation.step(20_000_000)
    finally:
        stage.close()


def _published(stage: object, product: str = "/Product") -> tuple[object, object] | None:
    """Return a product's newest publication metadata and pixels, or None before it publishes or after retirement."""
    from isaacsim.common.exceptions import StatusCode, StatusError

    try:
        values = stage.read("/Color", frame_attribute(product))
    except StatusError as error:
        if (error.code == StatusCode.INVALID_ARGUMENT and "absent" in error.details) or error.code in (
            StatusCode.NOT_FOUND,
            StatusCode.OUT_OF_RANGE,
        ):
            return None
        raise
    return decode_frame_metadata(values[0]), values[1]


# Cubes of several heights on a ground slab, seen from straight above by a full product and a cropped one, in
# meters. Depth is flat across the cube tops and the ground, which face the camera; past the slab's sides the camera
# sees nothing.
TERRACE_SCENE = (
    SIMULATION_STAGE_HEADER
    + """def Cube "Ground" {
 double size = 1
 double3 xformOp:translate = (0, 0, -0.1)
 double3 xformOp:scale = (6.5, 6.5, 0.2)
 uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:scale"]
}
def Camera "Camera" {
 double3 xformOp:translate = (0, 0, 20)
 uniform token[] xformOpOrder = ["xformOp:translate"]
}
def RenderVar "Depth" {
 string sourceName = "DistanceToImagePlaneSD"
}
def RenderVar "CroppedDepth" {
 string sourceName = "DistanceToImagePlaneSD"
}
def RenderProduct "Product" {
 rel camera = </Camera>
 rel orderedVars = [</Depth>]
 int2 resolution = (320, 240)
}
def RenderProduct "Cropped" {
 rel camera = </Camera>
 rel orderedVars = [</CroppedDepth>]
 int2 resolution = (320, 240)
 float4 dataWindowNDC = (0.25, 0.2, 0.75, 0.9)
}
"""
    + "".join(f"""def Cube "Block_{row}_{column}" {{
 double size = 0.8
 double3 xformOp:translate = ({column * 1.5 - 3}, {row * 1.5 - 2.25}, {0.4 + 0.5 * ((row + column) % 4)})
 uniform token[] xformOpOrder = ["xformOp:translate"]
}}
""" for row in range(4) for column in range(5))
)


def test_depth_images_place_each_surface_where_picks_find_it() -> None:
    """Depth images, cropped or not, hold in meters the distance of the surface picks find at a pixel, or +inf."""
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(TERRACE_SCENE)
    try:
        with (
            orchestration.make_simulation(stage.stage_id) as simulation,
            closing(make_local_context(stage.stage_id, Backend.OVSTAGE)) as context,
        ):
            simulation.create()
            simulation.attach_participant("lite_gl", _make_renderer(["/Product", "/Cropped"]), position=1)
            simulation.step(20_000_000)
            depth = stage.read("/Depth", frame_attribute("/Product"))[1].numpy()[0][..., 0]
            cropped = stage.read("/CroppedDepth", frame_attribute("/Cropped"))[1].numpy()[0][..., 0]
            height, width = depth.shape
            # The crop keeps the window's whole pixel rows and columns: x in [80, 240) and y in [48, 216).
            np.testing.assert_array_equal(cropped, depth[48:216, 80:240])
            # Every pixel sees a surface 17.7 to 20 m away, or nothing.
            finite = np.isfinite(depth)
            assert np.all(finite | (depth == np.inf))
            assert 0 < np.count_nonzero(~finite) < depth.size // 2
            assert np.all((depth[finite] > 17.6) & (depth[finite] < 20.1))
            # Pick inside each surface: the top of every cube, the ground between cubes and the empty corner. The default
            # camera's 20.955 mm horizontal aperture and 50 mm focal length place a point at (x, y) and distance d from
            # the camera focal * x / d pixels right of the image center and focal * y / d pixels above it.
            focal = (width / 2) / (20.955 / 2 / 50)
            surfaces = [
                (f"/Block_{row}_{column}", column * 1.5 - 3, row * 1.5 - 2.25, 0.8 + 0.5 * ((row + column) % 4))
                for row in range(4)
                for column in range(5)
            ]
            surfaces.append(("/Ground", -0.75, 0.0, 0.0))
            for request_id, (path, x, y, top) in enumerate(surfaces, start=1):
                distance = 20.0 - top
                column, row = int(width / 2 + focal * x / distance), int(height / 2 - focal * y / distance)
                manager.request_pick(context, "/Product", _pixel_pick(request_id, column, row, (width, height)))
                simulation.step(20_000_000)
                assert manager.read_pick(context, "/Product").paths == [path], (row, column)
                # 24-bit depth resolves about 0.05% of the distance; surfaces here sit at least 0.5 m apart.
                assert depth[row, column] == pytest.approx(distance, rel=1e-3), (row, column, path)
            manager.request_pick(context, "/Product", _pixel_pick(len(surfaces) + 1, 0, 0, (width, height)))
            simulation.step(20_000_000)
            assert manager.read_pick(context, "/Product").paths == []
            assert depth[0, 0] == np.inf
    finally:
        stage.close()


def _check_anti_aliased_silhouettes() -> None:
    """Check that silhouette pixels blend by coverage, against a reference product four times as large."""
    scene = (
        SCENE.replace(
            'def Cube "Cube" {\n double size = 1\n}',
            'def Cube "Cube" {\n double size = 1\n float3 xformOp:rotateXYZ = (0, 0, 17)\n'
            ' uniform token[] xformOpOrder = ["xformOp:rotateXYZ"]\n}',
        ).replace("int2 resolution = (64, 48)", "int2 resolution = (256, 192)")
        + """
def RenderProduct "Reference" {
 rel camera = </Camera>
 rel orderedVars = [</Color>]
 int2 resolution = (1024, 768)
}
"""
    )
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(scene)
    try:
        with orchestration.make_simulation(stage.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("lite_gl", _make_renderer(["/Product", "/Reference"]), position=1)
            simulation.step(20_000_000)
            luminance = _published(stage)[1].numpy()[0][..., :3].astype(np.float64).mean(axis=-1)
            reference = _published(stage, "/Reference")[1].numpy()[0][..., :3].astype(np.float64).mean(axis=-1)
        coverage = reference.reshape(192, 4, 256, 4).mean(axis=(1, 3))
        # The top face is lit evenly against a black background, so luminance over the face's value is coverage.
        face = np.median(luminance[luminance > 0])
        coverage /= face
        rendered = luminance / face
        edge = (coverage > 0.05) & (coverage < 0.95)
        assert np.count_nonzero(edge) > 100
        assert np.abs(rendered[edge] - coverage[edge]).mean() < 0.15
        # Four samples give quarter steps of coverage, and the edges cross all of them.
        levels = {round(value * 4) for value in rendered[edge]}
        assert {1, 2, 3} <= levels, levels
        np.testing.assert_allclose(rendered[coverage <= 0.0], 0.0, atol=0.02)
        np.testing.assert_allclose(rendered[coverage >= 0.99], 1.0, atol=0.05)
    finally:
        stage.close()


def test_render_targets_stay_within_the_portable_limits() -> None:
    """Each axis may reach 16384 pixels, and the multisampled target may hold 64 Mi samples."""
    products = {"/Widest": (16384, 8), "/TooWide": (16385, 8), "/TooManySamples": (4097, 4096)}
    scene = SCENE + "".join(f"""def RenderProduct "{path[1:]}" {{
 rel camera = </Camera>
 rel orderedVars = [</Color>]
 int2 resolution = ({width}, {height})
}}
""" for path, (width, height) in products.items())
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(scene)
    try:
        with orchestration.make_simulation(stage.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("lite_gl", _make_renderer(list(products)), position=1)
            simulation.step(20_000_000)
            assert _published(stage, "/Widest")[1].shape == (1, 8, 16384, 4)
            # A rejected product publishes an empty error row instead of pixels.
            for path in ("/TooWide", "/TooManySamples"):
                assert _published(stage, path)[1].numpy().size == 0, path
    finally:
        stage.close()


def _run_in_fresh_process(function_name: str, *args: object, **environment: str) -> subprocess.CompletedProcess:
    """Run a module-level function in a fresh process, where OpenGL selects its rendering device and profiling anew.

    Args:
        function_name: Name of the module-level function to run.
        *args: Arguments for the function; each must round-trip through ``repr``.
        **environment: Variables to add to the process environment.

    Returns:
        The finished process; OpenGL logs its device selection to standard error.
    """
    command = f"import runpy; runpy.run_path({str(Path(__file__).resolve())!r})[{function_name!r}](*{args!r})"
    return subprocess.run(
        [sys.executable, "-c", command],
        env={**os.environ, **environment},
        capture_output=True,
        text=True,
        timeout=300,
        check=False,
    )


# OpenGL logs this when it renders on Mesa's software rasterizer, which takes one sample per pixel.
SOFTWARE_RENDERING = "SOFTWARE rendering"


def test_silhouettes_are_anti_aliased() -> None:
    """Silhouette pixels blend by how much of each pixel the surface covers, and covered pixels stay exact."""
    result = _run_in_fresh_process("_check_anti_aliased_silhouettes")
    if SOFTWARE_RENDERING in result.stderr:
        pytest.skip("OpenGL renders on a software rasterizer here, which does not multisample")
    assert result.returncode == 0, result.stderr[-3000:]


def _check_single_sample_rendering() -> None:
    """Render silhouettes and depth on a context that renders single-sample, in a process forcing software rendering.

    Software rasterizers shade differently from one Mesa release to the next, so the check reads coverage only: a
    reference product three times as large has a sample at the center of each output pixel, and a single-sample
    render covers exactly the pixels whose center sample the reference covers.
    """
    scene = (
        SCENE.replace(
            'def Cube "Cube" {\n double size = 1\n}',
            'def Cube "Cube" {\n double size = 1\n float3 xformOp:rotateXYZ = (0, 0, 17)\n'
            ' uniform token[] xformOpOrder = ["xformOp:rotateXYZ"]\n}',
        ).replace("int2 resolution = (64, 48)", "int2 resolution = (256, 192)")
        + """
def RenderProduct "Reference" {
 rel camera = </Camera>
 rel orderedVars = [</Color>]
 int2 resolution = (768, 576)
}
"""
    )
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(scene)
    try:
        with orchestration.make_simulation(stage.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("lite_gl", _make_renderer(["/Product", "/Reference"]), position=1)
            simulation.step(20_000_000)
            covered = _published(stage)[1].numpy()[0][..., :3].any(axis=-1)
            reference = _published(stage, "/Reference")[1].numpy()[0][..., :3].any(axis=-1)
        assert np.count_nonzero(covered) > 1000
        # Pixel centers that land on an edge may round either way; four samples per pixel add about a hundred here.
        assert np.count_nonzero(covered != reference[1::3, 1::3]) <= 8
    finally:
        stage.close()
    test_depth_images_place_each_surface_where_picks_find_it()


@pytest.mark.skipif(
    sys.platform != "linux", reason="ISAACSIM_LITE_GL_FORCE_SOFTWARE selects Mesa's software EGL device only on Linux"
)
def test_software_rendering_takes_one_sample_per_pixel() -> None:
    """A software rasterizer renders without multisampling, including the depth output."""
    result = _run_in_fresh_process("_check_single_sample_rendering", ISAACSIM_LITE_GL_FORCE_SOFTWARE="1")
    if "no Mesa software EGL device found" in result.stderr:
        pytest.skip("Mesa's software EGL device is unavailable")
    assert result.returncode == 0, result.stderr[-3000:]
    assert SOFTWARE_RENDERING in result.stderr


def test_point_picking_uses_each_products_camera() -> None:
    """Answer each product's pick with its own camera, and reject regions outside the product."""
    extra = """
def Camera "OtherCamera" {
 double3 xformOp:translate = (4, 0, 5)
 uniform token[] xformOpOrder = ["xformOp:translate"]
}
def RenderProduct "OtherProduct" {
 rel camera = </OtherCamera>
 rel orderedVars = [</Color>]
 int2 resolution = (64, 48)
}
"""
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(DEPTH_SCENE + extra)
    try:
        with (
            orchestration.make_simulation(stage.stage_id) as simulation,
            closing(make_local_context(stage.stage_id, Backend.OVSTAGE)) as context,
        ):
            simulation.create()
            simulation.attach_participant("lite_gl", _make_renderer(["/Product", "/OtherProduct"]), position=1)
            # Once the run started, a request is input to it; before, it would go to the stage, whose product has no
            # pick request attribute.
            simulation.step(20_000_000)
            for product in ("/Product", "/OtherProduct"):
                manager.request_pick(context, product, _pixel_pick(1, *CENTER))
            simulation.step(20_000_000)
            assert manager.read_pick(context, "/Product").paths == ["/Cube"]
            assert _center_depth(stage) == pytest.approx(4.5 * METERS_PER_UNIT, rel=1e-3)
            assert manager.read_pick(context, "/OtherProduct").paths == []
            for region in [(float("nan"), 0.5, 0.6, 0.6), (0.5, 0.5, 0.6, 1.1)]:
                with pytest.raises(StatusError) as invalid:
                    manager.request_pick(context, "/Product", manager.PickRequest(2, *region))
                assert invalid.value.code == StatusCode.INVALID_ARGUMENT
    finally:
        stage.close()


def test_products_can_be_created_and_retired_after_startup() -> None:
    """An empty renderer accepts on-demand products and releases its last frame on removal."""
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(SCENE)
    try:
        renderer = _make_renderer([])
        with orchestration.make_simulation(stage.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("lite_gl", renderer, position=1)
            simulation.step(20_000_000)
            assert _published(stage) is None
            renderer.add_product("/Product")
            simulation.step(20_000_000)
            assert _published(stage) is None
            renderer.set_product_enabled("/Product", True)
            simulation.step(20_000_000)
            assert _published(stage)[1].shape[1:3] == (48, 64)
            renderer.remove_product("/Product")
            simulation.step(20_000_000)
            assert _published(stage) is None
            renderer.add_product("/Product")
            renderer.set_product_enabled("/Product", True)
            simulation.step(20_000_000)
            assert _published(stage)[1].shape[1:3] == (48, 64)
    finally:
        stage.close()


@pytest.mark.parametrize("provider", ["lite.gl", "lite.vk"])
def test_edits_while_the_last_product_is_removed_reach_its_next_frame(provider: str) -> None:
    """Steps skipped while a renderer has no product leave no edit behind when a product renders again.

    Args:
        provider: Renderer implementation to exercise.
    """
    if provider == "lite.vk":
        pytest.importorskip("isaacsim.rendering.lite.vk")
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(DEPTH_SCENE)
    try:
        renderer = _make_renderer(["/Product"], provider)
        with (
            orchestration.make_simulation(stage.stage_id) as simulation,
            closing(make_local_context(stage.stage_id, Backend.OVSTAGE)) as context,
        ):
            simulation.create()
            simulation.attach_participant("renderer", renderer, position=1)
            simulation.step(20_000_000)
            before = _center_depth(stage)
            assert before < np.inf
            # A geometry edit, then a move, each authored while the renderer has no product and skips its steps.
            renderer.remove_product("/Product")
            simulation.step(20_000_000)
            context.write(["/Cube"], "size", [2.0])
            simulation.step(20_000_000)
            simulation.step(20_000_000)
            renderer.add_product("/Product")
            renderer.set_product_enabled("/Product", True)
            simulation.step(20_000_000)
            assert _center_depth(stage) == pytest.approx(before - 0.5 * METERS_PER_UNIT, rel=1e-3)
            renderer.remove_product("/Product")
            simulation.step(20_000_000)
            moved = np.eye(4)
            moved[3, 0] = 10.0
            context.write(["/Cube"], "omni:xform", moved.reshape(1, 4, 4))
            simulation.step(20_000_000)
            renderer.add_product("/Product")
            renderer.set_product_enabled("/Product", True)
            simulation.step(20_000_000)
            assert _center_depth(stage) == np.inf
    finally:
        stage.close()


def test_failed_publication_does_not_hide_other_products() -> None:
    """An incompatible output attribute leaves other products usable."""
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(SCENE + """
def RenderProduct "Second" {
    rel camera = </Camera>
    rel orderedVars = [</Color>]
    int2 resolution = (32, 24)
}
""")
    try:
        stage.write("/Color", frame_attribute("/Product"), ["incompatible token storage"])
        with orchestration.make_simulation(stage.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("lite_gl", _make_renderer(["/Product", "/Second"]), position=1)
            simulation.step(20_000_000)
            first, pixels = _published(stage, "/Second")
            assert pixels.shape[1:] == (24, 32, 4)
            simulation.step(20_000_000)
            assert _published(stage, "/Second")[0].output_ordinal > first.output_ordinal
    finally:
        stage.close()


@pytest.mark.parametrize("requests,disabled", [((), False), ((0,), False), ((2, 4), False), ((0, 2), True)])
def test_reactive_renderer_publishes_only_requested_frames(requests: tuple[int, ...], disabled: bool) -> None:
    """Render actual requests, including time zero, and leave idle periods without new publications.

    Args:
        requests: Producer activation indices that request a rendered frame.
        disabled: Whether the product has no rendering demand even when a request arrives.
    """
    from isaacsim.common.interfaces import RationalRate
    from isaacsim.simulation import PythonParticipant

    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(SCENE)
    try:
        renderer = _make_renderer(["/Product"])
        renderer.set_product_enabled("/Product", not disabled)
        expected = [index * 10_000_000 for index in requests] if not disabled else []
        activations = []
        captured = []

        def produce(view: ISimulationView) -> Iterator[None]:
            index = 0
            while True:
                if index in requests:
                    view.write("/Cube", "captureRequest", [index])
                    view.write("/Cube", "captureSequence", [index + 1])
                index += 1
                yield

        def capture(view: ISimulationView) -> Iterator[None]:
            while True:
                time = consumer.activation.time
                activations.append(time)
                if time != 0 or 0 in expected:
                    metadata, pixels, error, _ = view.read("/Color", frame_attribute("/Product"))
                    frame = decode_frame_metadata(metadata)
                    assert frame.time == time
                    assert pixels.numpy().shape == (1, 48, 64, 4)
                    assert pixels.numpy().dtype == np.uint8
                    assert error.numpy().size == 0
                    captured.append((time, frame.output_ordinal))
                yield

        consumer = PythonParticipant(capture)
        with (
            orchestration.make_simulation(
                stage.stage_id, startup_timeout_ns=420_000_000_000, activation_timeout_ns=420_000_000_000
            ) as simulation,
            closing(make_local_context(stage.stage_id, Backend.OVSTAGE)) as context,
        ):
            simulation.create()
            simulation.attach_participant("requests", PythonParticipant(produce, rate=RationalRate(100)), position=1)
            simulation.attach_participant(
                "renderer", renderer, position=2, reactive=True, trigger_producers=["requests"]
            )
            simulation.attach_participant(
                "capture", consumer, position=3, reactive=True, trigger_producers=["renderer"]
            )
            simulation.step(1)
            if 0 not in expected:
                with pytest.raises(StatusError) as missing:
                    context.read("/Color", frame_attribute("/Product"))
                assert missing.value.code == StatusCode.INVALID_ARGUMENT and "absent" in missing.value.details
            simulation.step(60_000_000)
            assert [time for time, _ in captured] == expected
            assert activations == [0] + [time for time in expected if time != 0]
            if expected:
                metadata = context.read("/Color", frame_attribute("/Product"))[0]
                assert decode_frame_metadata(metadata).output_ordinal == captured[-1][1]
            simulation.step(50_000_000)
            assert [time for time, _ in captured] == expected
            assert activations == [0] + [time for time in expected if time != 0]
            if expected:
                metadata = context.read("/Color", frame_attribute("/Product"))[0]
                assert decode_frame_metadata(metadata).output_ordinal == captured[-1][1]
    finally:
        stage.close()


@pytest.mark.parametrize("retire_on", ["trigger", "close"])
def test_reactive_removal_retires_output_on_next_request_or_close(
    retire_on: str,
) -> None:
    """Retain idle output until safe retirement while preserving arrays already held by readers.

    Args:
        retire_on: Whether a later request or shutdown retires the removed product.
    """
    from isaacsim.common.interfaces import RationalRate
    from isaacsim.simulation import PythonParticipant

    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(SCENE)
    try:
        renderer = _make_renderer(["/Product"])

        def produce(view: ISimulationView) -> Iterator[None]:
            index = 0
            while True:
                if index in (0, 3):
                    view.write("/Cube", "captureRequest", [index])
                index += 1
                yield

        with (
            orchestration.make_simulation(
                stage.stage_id, startup_timeout_ns=420_000_000_000, activation_timeout_ns=420_000_000_000
            ) as simulation,
            closing(make_local_context(stage.stage_id, Backend.OVSTAGE)) as context,
        ):
            simulation.create()
            simulation.attach_participant(
                "requests",
                PythonParticipant(produce, rate=RationalRate(100)),
                position=1,
            )
            simulation.attach_participant(
                "renderer",
                renderer,
                position=2,
                reactive=True,
                trigger_producers=["requests"],
            )
            simulation.step(1)
            frame = context.read("/Color", frame_attribute("/Product"))
            saved = frame[1].numpy().copy()
            ordinal = decode_frame_metadata(frame[0]).output_ordinal
            renderer.remove_product("/Product")
            simulation.step(20_000_000)
            idle = context.read("/Color", frame_attribute("/Product"))
            assert decode_frame_metadata(idle[0]).output_ordinal == ordinal
            if retire_on == "trigger":
                simulation.step(20_000_000)
                with pytest.raises(StatusError) as retired:
                    context.read("/Color", frame_attribute("/Product"))
                assert retired.value.code == StatusCode.INVALID_ARGUMENT and "absent" in retired.value.details
        with pytest.raises(StatusError) as retired:
            stage.read("/Color", frame_attribute("/Product"))
        assert retired.value.code == StatusCode.INVALID_ARGUMENT and "absent" in retired.value.details
        np.testing.assert_array_equal(frame[1].numpy(), saved)
    finally:
        stage.close()


def _renderer_threads() -> set[int]:
    """Return the ids of this process's OpenGL renderer worker threads, with the threads they started.

    Returns:
        Thread ids named ``opengl-renderer``; threads a worker starts, such as the GL driver's, inherit the name.
    """
    return {
        int(task.name)
        for task in Path("/proc/self/task").iterdir()
        if (task / "comm").read_text().strip() == "opengl-renderer"
    }


@pytest.mark.skipif(sys.platform != "linux", reason="Renderer worker threads are named only on Linux")
def test_a_renderer_taken_over_from_a_closed_participant_renders_only_the_new_stage() -> None:
    """Take over a closed participant's renderer and render a new stage exactly as a newly created renderer would.

    The first participant renders a cube, then closes. The next one takes over its renderer and worker thread for a
    stage without the cube; a third participant, created while the second holds them, renders the same scene on new
    ones, from a stage of its own. Leftover geometry or products from the first stage would make the two images differ.
    """

    def render(scene: str) -> tuple[object, object, object, object]:
        stage = make_usd_context(Backend.OVSTAGE)
        stage.create_from_string(scene)
        renderer = _make_renderer(["/Product"])
        simulation = orchestration.make_simulation(stage.stage_id)
        simulation.create()
        simulation.attach_participant("lite_gl", renderer, position=1)
        simulation.step(20_000_000)
        return stage, simulation, renderer, make_local_context(stage.stage_id, Backend.OVSTAGE)

    def close(world: tuple[object, object, object, object]) -> None:
        world[3].close()
        world[1].close()
        world[0].close()

    def pick_center(world: tuple[object, object, object, object]) -> list[str]:
        # The run already started, so the request is input to its next step.
        manager.request_pick(world[3], "/Product", _pixel_pick(1, *CENTER))
        world[1].step(20_000_000)
        return manager.read_pick(world[3], "/Product").paths

    empty = SCENE.replace('def Cube "Cube" {\n double size = 1\n}\n', "")
    assert empty != SCENE
    # Free participants earlier tests left in reference cycles, so only live or idle workers remain named.
    gc.collect()
    first = render(SCENE)
    try:
        assert pick_center(first) == ["/Cube"]
        cube = np.array(_published(first[3])[1])
        # An earlier test may have left an idle worker, which the first participant took over.
        workers = _renderer_threads()
    finally:
        close(first)
    taken_over = render(empty)
    created = None
    try:
        assert _renderer_threads() == workers
        created = render(empty)
        both = _renderer_threads()
        assert both > workers
        reused = np.array(_published(taken_over[3])[1])
        assert np.array_equal(reused, np.array(_published(created[3])[1]))
        assert not np.array_equal(reused, cube)
        assert pick_center(taken_over) == []
    finally:
        if created is not None:
            close(created)
        close(taken_over)
    # Only one closed renderer stays idle, whichever closed first; the other stops once its participant is gone.
    del first, taken_over, created
    gc.collect()
    remaining = _renderer_threads()
    assert remaining < both and len(remaining) == len(workers)
