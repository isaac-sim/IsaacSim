# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
"""Render physics transform journals without missing scene edits made between physics publications."""

import os
import re
import subprocess
import sys
from contextlib import closing
from pathlib import Path

import numpy as np
import pytest
from isaacsim import simulation as orchestration
from isaacsim.common.frames import decode_frame_metadata, frame_attribute
from isaacsim.context.local import make_local_context
from isaacsim.context.usd import Backend, UsdContext, make_usd_context
from isaacsim.rendering import manager, registration

gl = pytest.importorskip("isaacsim.rendering.lite.gl")
pytest.importorskip("isaacsim.physics_engines.physx")
from isaacsim.physics.manager import PhysicsConfig, make_physics  # noqa: E402
from isaacsim_test import SIMULATION_STAGE_HEADER

SCENE = SIMULATION_STAGE_HEADER + """def PhysicsScene "PhysicsScene" {}
def Cube "Body" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsCollisionAPI", "PhysicsMassAPI"]) {
 double size = 1
 float physics:mass = 1
 double3 xformOp:translate = (6, 0, 0)
 uniform token[] xformOpOrder = ["xformOp:translate"]
}
def Cube "Marker" {
 double size = 1
 double3 xformOp:translate = (20, 0, 0)
 uniform token[] xformOpOrder = ["xformOp:translate"]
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
STEP_NS = 16_666_667
SENSOR_RENDER_TIMEOUT_NS = 420_000_000_000
SENSOR_PROFILE_TIMEOUT = 600


def _make_renderer(products: list[str], library: str = "lite.gl") -> manager.Renderer:
    """Create a renderer participant, OpenGL by default.

    Args:
        products: RenderProduct paths to render from the start.
        library: Renderer library, as :func:`_library_config` takes it.

    Returns:
        The renderer participant.
    """
    config = manager.RendererConfig()
    config.render_products = products
    config.provider_config = _library_config(library)
    return manager.make_renderer(config)


def _edit_between_physics_steps() -> tuple[list[float], list[list[str]]]:
    """Step falling physics three times, then edit a marker's transform and its size before the next two physics steps.

    Returns:
        The depth at the image center and the prims picked there on the last plain step, after the transform edit,
        and after the size edit.
    """
    scene = SCENE.replace("rel orderedVars = [</Color>]", "rel orderedVars = [</Color>, </Depth>]").replace(
        'def RenderProduct "Product"',
        'def RenderVar "Depth" {\n string sourceName = "DistanceToImagePlaneSD"\n}\ndef RenderProduct "Product"',
    )
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(scene)
    depths = []
    picks = []
    try:
        physics_config = PhysicsConfig()
        physics_config.engine = "physx"
        with (
            orchestration.make_simulation(stage.stage_id) as simulation,
            closing(make_local_context(stage.stage_id, Backend.OVSTAGE)) as context,
        ):
            simulation.create()
            simulation.attach_participant("physics", make_physics(physics_config), position=1)
            simulation.attach_participant("lite_gl", _make_renderer(["/Product"]), position=2)

            def step_and_probe(request_id: int) -> None:
                # Pick the center pixel, where the depth image is read; the step's render answers the pick.
                request = manager.PickRequest(request_id, 32 / 64, 24 / 48, 33 / 64, 25 / 48)
                manager.request_pick(context, "/Product", request)
                simulation.step(STEP_NS)
                depths.append(float(stage.read("/Depth", frame_attribute("/Product"))[1].numpy()[0][24, 32, 0]))
                picks.append(manager.read_pick(context, "/Product").paths)

            for _ in range(2):
                simulation.step(STEP_NS)
            # The falling body publishes a journal every step; the marker stays outside the view.
            step_and_probe(1)
            # Author through the local transform input; world matrices are derived from it when sealed.
            context.write(["/Marker"], "omni:xform", np.eye(4).reshape(1, 4, 4))
            step_and_probe(2)
            context.write(["/Marker"], "size", [2.0])
            step_and_probe(3)
            simulation.stop()
    finally:
        stage.close()
    return depths, picks


def test_edits_before_a_physics_publication_reach_the_rendered_frame() -> None:
    """Journal-driven frames still apply transform and geometry edits written before the physics step."""
    (before, moved, resized), picks = _edit_between_physics_steps()
    assert before == np.inf
    # Only the marker can reach the image center: the body starts 6 units to the side and falls outside the view.
    assert moved == pytest.approx(4.5, rel=1e-3)
    assert resized == pytest.approx(4.0, rel=1e-3)
    assert picks == [[], ["/Marker"], ["/Marker"]]


def test_edits_before_a_physics_publication_keep_their_frames_off_the_journal() -> None:
    """Plain physics frames apply the journal, and a frame that also carries edits reads them from the stage."""
    modes = _refresh_modes("_edit_between_physics_steps")
    # The first frame builds the scene; the plain physics frames after it apply the journal.
    assert len(modes) >= 4, modes
    assert modes[0] == "full" and "journal" in modes[1:-2], modes
    # The transform and size edits are not journal entries, so the last two frames read the stage.
    assert "journal" not in modes[-2:], modes


def _refresh_modes(function_name: str, *args: str, timeout: int = 120) -> list[str]:
    """Run a module-level function in a fresh process and return the provider core's scene update for each step.

    Args:
        function_name: Name of the module-level function to run.
        *args: String arguments for the function.
        timeout: Child process timeout in seconds.

    Returns:
        The updates in step order: "journal" for a step that applied the physics transform journal, and otherwise the
        scene change the step read: "full", "delta", "transform" or "unchanged".
    """
    profile = _profile(function_name, *args, native_phases=True, timeout=timeout)
    pattern = r"^OVRJOURNAL ordinal=\d+ entries=|^OVRSCENECHANGE ordinal=\d+ mode=(\S+)"
    return [match.group(1) or "journal" for match in re.finditer(pattern, profile, re.MULTILINE)]


def _profile(
    function_name: str, *args: str, native_phases: bool = False, verify_worlds: bool = False, timeout: int = 120
) -> str:
    """Run a module-level function in a fresh process with OpenGL profiling and return its standard error.

    Profiling is cached on first use, so its output can only be read from a process that starts with it enabled.

    Args:
        function_name: Name of the module-level function to run.
        *args: String arguments for the function.
        native_phases: Whether the provider core also prints its scene decisions (``OVR_PROFILE_NATIVE_PHASES``).
        verify_worlds: Whether the provider core compares its transform graph's worlds with the stage's
            (``OVR_VERIFY_NATIVE_WORLDS``).
        timeout: Child process timeout in seconds.

    Returns:
        The process's standard error.
    """
    env = {**os.environ, "ISAACSIM_LITE_GL_PROFILE": "1"}
    if native_phases:
        env["OVR_PROFILE_NATIVE_PHASES"] = "1"
    if verify_worlds:
        env["OVR_VERIFY_NATIVE_WORLDS"] = "1"
    command = f"import runpy; runpy.run_path({str(Path(__file__).resolve())!r})[{function_name!r}](*{args!r})"
    result = subprocess.run(
        [sys.executable, "-c", command],
        env=env,
        capture_output=True,
        text=True,
        timeout=timeout,
        check=False,
    )
    assert result.returncode == 0, result.stderr[-2000:]
    return result.stderr


def _step_with_an_unrendered_var() -> None:
    """Step physics while OpenGL renders a product that also lists a RenderVar it does not produce."""
    scene = SCENE.replace("rel orderedVars = [</Color>]", "rel orderedVars = [</Color>, </Normals>]").replace(
        'def RenderProduct "Product"',
        'def RenderVar "Normals" {\n string sourceName = "NormalSD"\n}\ndef RenderProduct "Product"',
    )
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(scene)
    try:
        physics_config = PhysicsConfig()
        physics_config.engine = "physx"
        with orchestration.make_simulation(stage.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("physics", make_physics(physics_config), position=1)
            simulation.attach_participant("lite_gl", _make_renderer(["/Product"]), position=2)
            for _ in range(6):
                simulation.step(STEP_NS)
            simulation.stop()
    finally:
        stage.close()


def test_rows_for_unrendered_vars_keep_physics_frames_incremental() -> None:
    """The renderer's own rows for a RenderVar it skips are output, so they do not force full scene refreshes."""
    modes = _refresh_modes("_step_with_an_unrendered_var")
    # The first frame builds the scene; every later physics frame applies the journal.
    assert len(modes) >= 4, modes
    assert "full" not in modes[2:], modes
    assert "journal" in modes, modes


def _step_with_sensor_output(library: str) -> None:
    """Verify that the selected rasterizer keeps publishing readable images of a static scene.

    Args:
        library: Rasterizer name accepted by :func:`_library_config`.
    """
    from isaacsim.common.interfaces import RationalRate
    from isaacsim.sensors.outputs import read_output_frames
    from isaacsim.sensors.participant import make_participant
    from isaacsim.sensors.rendered import make_render_provider

    scene = SCENE.replace(
        'def Camera "Camera" {',
        'def Camera "Camera" (prepend apiSchemas = ["OmniSensorGenericCameraCoreAPI"]) {',
    ).replace(
        'def RenderProduct "Product" {',
        f'def RenderProduct "Product" {{\n token isaac:sensor:provider = "{library}"',
    )
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(scene)
    try:
        camera = make_participant(
            context=stage,
            rate=RationalRate(30),
            name="camera",
            providers={library: make_render_provider(_library_config(library).library)},
        )
        with (
            orchestration.make_simulation(
                stage.stage_id,
                startup_timeout_ns=SENSOR_RENDER_TIMEOUT_NS,
                activation_timeout_ns=SENSOR_RENDER_TIMEOUT_NS,
            ) as simulation,
            closing(make_local_context(stage.stage_id, Backend.OVSTAGE)) as context,
        ):
            simulation.create()
            simulation.attach_participant("camera", camera, position=1)
            last_id = -1
            for _ in range(4):
                simulation.step(2 * STEP_NS)
                frame = read_output_frames(context, "/Color").frames[0]
                assert frame.valid
                assert frame.frame_id > last_id
                assert frame.field().numpy().shape == (48, 64, 4)
                last_id = frame.frame_id
    finally:
        stage.close()


@pytest.mark.parametrize("library", ["lite.gl", "lite.vk"])
def test_sensor_output_keeps_the_raster_scene_unchanged(library: str) -> None:
    """Exclude live camera output from raster scene updates while keeping it readable on the stage.

    Args:
        library: Rasterizer name accepted by :func:`_library_config`.
    """
    pytest.importorskip("isaacsim.sensors.participant")
    pytest.importorskip("isaacsim.sensors.rendered")
    if library == "lite.vk":
        pytest.importorskip("isaacsim.rendering.lite.vk")
    modes = _refresh_modes("_step_with_sensor_output", library, timeout=SENSOR_PROFILE_TIMEOUT)
    # The scene is static. Each later capture sees the preceding frame's metadata and pixels on the RenderVar.
    assert len(modes) >= 4, modes
    assert modes[0] == "full", modes
    assert set(modes[1:]) == {"unchanged"}, modes


def _step_beside_another_renderer() -> None:
    """Step physics while OpenGL and a Vulkan renderer each render their own product of one stage.

    A library attaches one renderer to a stage at a time, as OVRTX does, so the other renderer is of another library.
    """
    import isaacsim.rendering.lite.vk as vk

    scene = SCENE + """def RenderVar "OtherColor" {
 string sourceName = "LdrColor"
}
def RenderProduct "Other" {
 rel camera = </Camera>
 rel orderedVars = [</OtherColor>]
 int2 resolution = (64, 48)
}
"""
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(scene)
    try:
        other = manager.RendererConfig()
        other.render_products = ["/Other"]
        other.provider_config = vk.VkConfig()
        renderers = [_make_renderer(["/Product"]), manager.make_renderer(other)]
        physics_config = PhysicsConfig()
        physics_config.engine = "physx"
        with orchestration.make_simulation(stage.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("physics", make_physics(physics_config), position=1)
            simulation.attach_participant("first", renderers[0], position=2)
            simulation.attach_participant("second", renderers[1], position=3)
            for _ in range(6):
                simulation.step(STEP_NS)
            simulation.stop()
    finally:
        stage.close()


def test_frames_another_renderer_publishes_keep_physics_frames_incremental() -> None:
    """Another renderer's frames are output, so they do not force full scene refreshes of this renderer."""
    pytest.importorskip("isaacsim.rendering.lite.vk")
    modes = _refresh_modes("_step_beside_another_renderer")
    # OpenGL builds the scene on its first frame; every later physics frame applies the journal.
    assert len(modes) >= 4, modes
    assert "full" not in modes[2:], modes
    assert "journal" in modes, modes


# One rigid body carrying nested Xforms, two shapes, a native instance, its own camera, a light and a rect light two
# levels down. The camera looks down at the cube, so as the body falls everything it carries keeps the same pose
# relative to the camera.
RIG_SCENE = SIMULATION_STAGE_HEADER + """def PhysicsScene "PhysicsScene" {}
def Xform "Rig" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"]) {
 float physics:mass = 1
 double3 xformOp:translate = (0, 0, 20)
 uniform token[] xformOpOrder = ["xformOp:translate"]
 def Xform "Arm" {
  double3 xformOp:translate = (0, 0, -1)
  uniform token[] xformOpOrder = ["xformOp:translate"]
  def Xform "Mount" {
   double3 xformOp:translate = (0, 0, -2)
   uniform token[] xformOpOrder = ["xformOp:translate"]
   def Cube "Target" (prepend apiSchemas = ["PhysicsCollisionAPI"]) {
    double size = 1
   }
   def RectLight "Panel" {
    float inputs:intensity = 4000
    float inputs:width = 0.5
    float inputs:height = 0.25
    double3 xformOp:translate = (0.3, -0.3, 1.2)
    uniform token[] xformOpOrder = ["xformOp:translate"]
   }
  }
 }
 def Sphere "Bob" {
  double radius = 0.2
  double3 xformOp:translate = (0.8, 0, -3)
  uniform token[] xformOpOrder = ["xformOp:translate"]
 }
 def Xform "Copy" (
  instanceable = true
  prepend references = </Prototype>
 ) {
  double3 xformOp:translate = (-0.75, 0, -3)
  uniform token[] xformOpOrder = ["xformOp:translate"]
 }
 def Camera "Eye" {
  double3 xformOp:translate = (0, 0, 1.5)
  uniform token[] xformOpOrder = ["xformOp:translate"]
 }
 def SphereLight "Lamp" {
  float inputs:intensity = 20000
  float inputs:radius = 0.05
  double3 xformOp:translate = (0, 0.4, -1)
  uniform token[] xformOpOrder = ["xformOp:translate"]
 }
}
def Xform "Prototype" {
 double3 xformOp:translate = (40, 0, 0)
 uniform token[] xformOpOrder = ["xformOp:translate"]
 def Cube "Shape" {
  double size = 0.3
 }
}
def Cube "Ground" {
 double size = 1
 double3 xformOp:translate = (0, 0, -50)
 uniform token[] xformOpOrder = ["xformOp:translate"]
}
def RenderVar "Color" {
 string sourceName = "LdrColor"
}
def RenderVar "Depth" {
 string sourceName = "DistanceToImagePlaneSD"
}
def RenderProduct "Product" {
 rel camera = </Rig/Eye>
 rel orderedVars = [</Color>, </Depth>]
 int2 resolution = (64, 48)
}
def RenderVar "ReferenceColor" {
 string sourceName = "LdrColor"
}
def RenderVar "ReferenceDepth" {
 string sourceName = "DistanceToImagePlaneSD"
}
def RenderProduct "Reference" {
 rel camera = </Rig/Eye>
 rel orderedVars = [</ReferenceColor>, </ReferenceDepth>]
 int2 resolution = (64, 48)
}
"""


# Variants of the rig scene:
#   * "pinned": the products view the rig from a camera below a resetXformStack Xform inside the body, beside a light
#     there; neither may follow the body.
#   * "two-bodies": a second falling body carries its own cube and light into the first body's view.
#   * "rotated-instances": the prototype's colliding cube is offset within it and a second, rotated instance shares it,
#     so an instance mesh's world (its proxy's world) depends on the order the instance and prototype transforms compose in.
RIG_SCENES = {
    "carried": RIG_SCENE,
    "pinned": RIG_SCENE.replace(
        """ def SphereLight "Lamp" {""",
        """ def Xform "Pinned" {
  double3 xformOp:translate = (0, 0, 25)
  uniform token[] xformOpOrder = ["!resetXformStack!", "xformOp:translate"]
  def Camera "Still" {
  }
  def SphereLight "PinnedLamp" {
   float inputs:intensity = 200000
   float inputs:radius = 0.1
   double3 xformOp:translate = (0.6, 0.6, -6.5)
   uniform token[] xformOpOrder = ["xformOp:translate"]
  }
 }
 def SphereLight "Lamp" {""",
    ).replace("rel camera = </Rig/Eye>", "rel camera = </Rig/Pinned/Still>"),
    "rotated-instances": RIG_SCENE.replace(
        """def Xform "Prototype" {
 double3 xformOp:translate = (40, 0, 0)
 uniform token[] xformOpOrder = ["xformOp:translate"]
 def Cube "Shape" {
  double size = 0.3
 }
}""",
        """def Xform "Prototype" {
 double3 xformOp:translate = (40, 0, 0)
 uniform token[] xformOpOrder = ["xformOp:translate"]
 def Cube "Shape" (prepend apiSchemas = ["PhysicsCollisionAPI"]) {
  double size = 0.3
  double3 xformOp:translate = (0.1, 0.2, 0)
  uniform token[] xformOpOrder = ["xformOp:translate"]
 }
}""",
    ).replace(
        """ def Camera "Eye" {""",
        """ def Xform "Turned" (
  instanceable = true
  prepend references = </Prototype>
 ) {
  double3 xformOp:translate = (0.6, 0.4, -3.2)
  double3 xformOp:rotateXYZ = (0, 0, -20)
  uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:rotateXYZ"]
 }
 def Camera "Eye" {""",
    ),
    "two-bodies": RIG_SCENE.replace(
        """def Xform "Prototype" {""",
        """def Xform "Other" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"]) {
 float physics:mass = 1
 double3 xformOp:translate = (0.6, 0.3, 20)
 uniform token[] xformOpOrder = ["xformOp:translate"]
 def Cube "Passenger" (prepend apiSchemas = ["PhysicsCollisionAPI"]) {
  double size = 0.4
  double3 xformOp:translate = (0, 0, -3)
  uniform token[] xformOpOrder = ["xformOp:translate"]
 }
 def SphereLight "OtherLamp" {
  float inputs:intensity = 20000
  float inputs:radius = 0.05
  double3 xformOp:translate = (0, 0, -2)
  uniform token[] xformOpOrder = ["xformOp:translate"]
 }
}
def Xform "Prototype" {""",
    ),
}


# The rig scene plus a world-fixed overview camera 25 m up, which sees the rig's absolute pose: everything the carried
# camera sees rides the body, so only a fixed camera shows whether a teleport of the body took effect. It is parented
# under the body behind a resetXformStack, so it also checks that a camera whose transform stack is reset under a
# moving body stays world-fixed.
OVERVIEW_SCENE = (
    RIG_SCENE.replace(
        """ def SphereLight "Lamp" {""",
        """ def Xform "Overlook" {
  double3 xformOp:translate = (0, 0, 25)
  uniform token[] xformOpOrder = ["!resetXformStack!", "xformOp:translate"]
  def Camera "Camera" {
  }
 }
 def SphereLight "Lamp" {""",
    )
    + """def RenderVar "OverviewDepth" {
 string sourceName = "DistanceToImagePlaneSD"
}
def RenderProduct "Overview" {
 rel camera = </Rig/Overlook/Camera>
 rel orderedVars = [</OverviewDepth>]
 int2 resolution = (64, 48)
}
"""
)


def _capture_journal_frames(stage: UsdContext) -> dict[str, tuple[np.ndarray, np.ndarray]]:
    """Return copies of the journal renderer's latest color and depth frames, as (metadata, values) per RenderVar.

    Args:
        stage: Stage the journal renderer publishes /Product to.

    Returns:
        The frames of /Color and /Depth.
    """
    captured = {}
    for var in ("/Color", "/Depth"):
        values = stage.read(var, frame_attribute("/Product"))
        captured[var] = (values[0].numpy().copy(), values[1].numpy()[0].copy())
    return captured


def _library_config(library: str) -> registration.ProviderConfig:
    """Return the settings of a renderer library.

    Args:
        library: ``"lite.gl"``, or ``"lite.vk"`` for the other renderer of the same provider core.

    Returns:
        The library's default settings.
    """
    if library == "lite.vk":
        from isaacsim.rendering.lite import vk

        return vk.VkConfig()
    return gl.GlConfig()


def _assert_matches_a_fresh_reference(
    stage: UsdContext, journal: dict[str, tuple[np.ndarray, np.ndarray]], library: str = "lite.gl"
) -> None:
    """Check that the journal renderer's last frames match a fresh renderer's full rebuild of the same scene.

    One library attaches one renderer to a stage at a time, as OVRTX does, so the reference renders only after the
    simulation, and with it the journal renderer, has closed. The manager keeps the closed renderer idle and hands it to
    the next renderer whose settings have the same type, so the reference names the library through the generic
    configuration: it then gets a renderer of its own.

    Args:
        stage: Stage the journal renderer rendered.
        journal: The journal renderer's last frames, from :func:`_capture_journal_frames`.
        library: The journal renderer's library, as :func:`_library_config` takes it; the reference uses the same one.
    """
    # The reference's frames stay readable only while it is open.
    config = manager.RendererConfig()
    config.render_products = ["/Reference"]
    config.provider_config = registration.ProviderConfig(_library_config(library).library)
    with manager.StageRenderer(stage.stage_id, config) as reference:
        reference.render()
        # Color may differ by one level of rounding; depth in meters must agree closely.
        for journal_var, reference_var, tolerance in (
            ("/Color", "/ReferenceColor", 1.0),
            ("/Depth", "/ReferenceDepth", 1e-3),
        ):
            journal_metadata, journal_values = journal[journal_var]
            reference_values = stage.read(reference_var, frame_attribute("/Reference"))
            reference_capture = decode_frame_metadata(reference_values[0])
            # Closing the simulation publishes after the journal frame, so the reference reads a later ordinal. Nothing
            # writes the scene after the last step; a change there could only fail this comparison, not hide a bug.
            assert reference_capture.input_ordinal >= decode_frame_metadata(journal_metadata).output_ordinal
            np.testing.assert_allclose(
                journal_values.astype(np.float64), reference_values[1].numpy()[0].astype(np.float64), atol=tolerance
            )


# A falling body, a marker over a ground slab, and a shadow-casting sun, seen from above by the journal renderer's
# product and by a reference product.
SHADOW_SCENE = SIMULATION_STAGE_HEADER + """def PhysicsScene "PhysicsScene" {}
def Cube "Body" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsCollisionAPI", "PhysicsMassAPI"]) {
 double size = 0.5
 float physics:mass = 1
 double3 xformOp:translate = (3, 3, 8)
 uniform token[] xformOpOrder = ["xformOp:translate"]
}
def Cube "Ground" {
 double size = 1
 double3 xformOp:translate = (0, 0, -0.1)
 double3 xformOp:scale = (30, 30, 0.2)
 uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:scale"]
}
def Cube "Marker" {
 double size = 1
 double3 xformOp:translate = (0, 0, 1.5)
 uniform token[] xformOpOrder = ["xformOp:translate"]
}
def DistantLight "Sun" {
 float inputs:intensity = 3000
 float3 xformOp:rotateXYZ = (35, 25, 0)
 uniform token[] xformOpOrder = ["xformOp:rotateXYZ"]
}
def Camera "Camera" {
 double3 xformOp:translate = (0, 0, 14)
 uniform token[] xformOpOrder = ["xformOp:translate"]
}
def RenderVar "Color" {
 string sourceName = "LdrColor"
}
def RenderVar "Depth" {
 string sourceName = "DistanceToImagePlaneSD"
}
def RenderProduct "Product" {
 rel camera = </Camera>
 rel orderedVars = [</Color>, </Depth>]
 int2 resolution = (128, 96)
}
def RenderVar "ReferenceColor" {
 string sourceName = "LdrColor"
}
def RenderVar "ReferenceDepth" {
 string sourceName = "DistanceToImagePlaneSD"
}
def RenderProduct "Reference" {
 rel camera = </Camera>
 rel orderedVars = [</ReferenceColor>, </ReferenceDepth>]
 int2 resolution = (128, 96)
}
"""


@pytest.mark.parametrize("edit", ["transform", "size"])
def test_a_mesh_edited_between_physics_steps_matches_a_full_rebuild(edit: str) -> None:
    """A mesh edited before a physics step renders, with its shadow, as a fresh renderer's full rebuild does.

    Args:
        edit: "transform" moves the mesh, which the journal frame applies with the proven pose; "size" changes its
            geometry, which refreshes the whole scene.
    """
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(SHADOW_SCENE)
    try:
        physics_config = PhysicsConfig()
        physics_config.engine = "physx"
        with (
            orchestration.make_simulation(stage.stage_id) as simulation,
            closing(make_local_context(stage.stage_id, Backend.OVSTAGE)) as context,
        ):
            simulation.create()
            simulation.attach_participant("physics", make_physics(physics_config), position=1)
            simulation.attach_participant("lite_gl", _make_renderer(["/Product"]), position=2)
            for _ in range(3):
                simulation.step(STEP_NS)
            if edit == "transform":
                moved = np.eye(4)
                moved[3, :3] = (-3.0, -2.0, 2.5)
                context.write(["/Marker"], "omni:xform", moved.reshape(1, 4, 4))
            else:
                context.write(["/Marker"], "size", [2.5])
            simulation.step(STEP_NS)
            journal = _capture_journal_frames(stage)
            simulation.stop()
        _assert_matches_a_fresh_reference(stage, journal)
    finally:
        stage.close()


@pytest.mark.parametrize("library", ["lite.gl", "lite.vk"])
@pytest.mark.parametrize("variant", list(RIG_SCENES))
def test_cameras_and_lights_carried_by_a_body_match_a_full_rebuild(variant: str, library: str) -> None:
    """Everything a falling body carries renders at the pose a fresh renderer's full rebuild derives.

    Args:
        variant: Key of the rig scene in ``RIG_SCENES``.
        library: Renderer library, as :func:`_library_config` takes it.
    """
    if library == "lite.vk":
        pytest.importorskip("isaacsim.rendering.lite.vk")
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(RIG_SCENES[variant])
    try:
        physics_config = PhysicsConfig()
        physics_config.engine = "physx"
        with orchestration.make_simulation(stage.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("physics", make_physics(physics_config), position=1)
            simulation.attach_participant("renderer", _make_renderer(["/Product"], library), position=2)
            for _ in range(30):
                simulation.step(STEP_NS)
            depth = stage.read("/Depth", frame_attribute("/Product"))[1].numpy()[0]
            if variant == "pinned":
                # The pinned camera stays put, so the falling cube below it has moved away but is still in view.
                assert 6.0 < depth[24, 32, 0] < 20.0
            else:
                # The camera rides the body, so the cube below it stays at the same depth while everything falls.
                assert depth[24, 32, 0] == pytest.approx(4.0, rel=1e-3)

            simulation.step(STEP_NS)
            journal = _capture_journal_frames(stage)
            simulation.stop()
        _assert_matches_a_fresh_reference(stage, journal, library)
    finally:
        stage.close()


def _step_sensor_rig(scenario: str, library: str) -> None:
    """Capture the rig before and after resizing the shape under its camera.

    Args:
        scenario: Use ``"physics"`` for an owner edit to the falling rig or ``"animated"`` for time-sampled USD.
        library: Rasterizer name accepted by :func:`_library_config`.
    """
    from isaacsim.common.interfaces import RationalRate
    from isaacsim.sensors.outputs import read_output_frames
    from isaacsim.sensors.participant import make_participant
    from isaacsim.sensors.rendered import make_render_provider

    scene = (
        RIG_SCENES["rotated-instances"]
        .split('def RenderVar "ReferenceColor"', 1)[0]
        .replace('def Camera "Eye" {', 'def Camera "Eye" (prepend apiSchemas = ["OmniSensorGenericCameraCoreAPI"]) {')
        .replace(
            'def RenderProduct "Product" {',
            f'def RenderProduct "Product" {{\n token isaac:sensor:provider = "{library}"',
        )
    )
    if scenario == "animated":
        scene = scene.replace('upAxis = "Z"', 'upAxis = "Z"\n    timeCodesPerSecond = 24').replace(
            "    double size = 1\n   }", "    double size.timeSamples = {0: 1, 4: 1, 6: 2}\n   }"
        )
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(scene)
    try:
        camera = make_participant(
            context=stage,
            rate=RationalRate(30),
            name="camera",
            providers={library: make_render_provider(_library_config(library).library)},
        )
        with (
            orchestration.make_simulation(
                stage.stage_id,
                startup_timeout_ns=SENSOR_RENDER_TIMEOUT_NS,
                activation_timeout_ns=SENSOR_RENDER_TIMEOUT_NS,
            ) as simulation,
            closing(make_local_context(stage.stage_id, Backend.OVSTAGE)) as context,
        ):
            simulation.create()
            if scenario == "animated":
                from isaacsim.usd.ovstage import UsdAnimationConfig, make_usd_animation

                animation_config = UsdAnimationConfig()
                animation_config.rate = RationalRate(30)
                simulation.attach_participant("animation", make_usd_animation(animation_config), position=1)
            else:
                physics_config = PhysicsConfig()
                physics_config.engine = "physx"
                simulation.attach_participant("physics", make_physics(physics_config), position=1)
            simulation.attach_participant("camera", camera, position=2)
            for _ in range(2 if scenario == "animated" else 8):
                simulation.step(2 * STEP_NS)
            before = read_output_frames(context, "/Depth").frames[0]
            assert before.valid
            assert before.field().numpy()[24, 32, 0] == pytest.approx(4.0, rel=1e-3)
            if scenario == "animated":
                for _ in range(7):
                    simulation.step(2 * STEP_NS)
            else:
                context.write(["/Rig/Arm/Mount/Target"], "size", [2.0])
                simulation.step(2 * STEP_NS)
            after = read_output_frames(context, "/Depth").frames[0]
            assert after.valid and after.frame_id > before.frame_id
            assert after.field().numpy()[24, 32, 0] == pytest.approx(3.5, rel=1e-3)
    finally:
        stage.close()


@pytest.mark.parametrize("library", ["lite.gl", "lite.vk"])
def test_sensor_physics_frames_use_certified_windows_and_apply_scene_edits(library: str) -> None:
    """Reuse certified transform windows without dropping geometry edits from the captured image.

    Args:
        library: Rasterizer name accepted by :func:`_library_config`.
    """
    pytest.importorskip("isaacsim.sensors.participant")
    pytest.importorskip("isaacsim.sensors.rendered")
    if library == "lite.vk":
        pytest.importorskip("isaacsim.rendering.lite.vk")
    profile = _profile("_step_sensor_rig", "physics", library, native_phases=True, timeout=SENSOR_PROFILE_TIMEOUT)
    windows = re.findall(r"^OVRJOURNALWINDOW ordinal=(\d+) declared=1 ", profile, re.MULTILINE)
    assert len(windows) >= 2, profile
    updates = re.findall(r"^OVRSCENECHANGE ordinal=(\d+) mode=(\w+)", profile, re.MULTILINE)
    assert all((ordinal, "transform") in updates for ordinal in windows), profile
    # The final image reflects a geometry edit, so its step cannot use a certified pose-only window.
    assert updates[-1][0] not in windows, profile


@pytest.mark.parametrize("library", ["lite.gl", "lite.vk"])
def test_sensor_frames_read_the_snapshot_after_usd_animation(library: str) -> None:
    """Read uncertified USD animation samples that have no range history into the sensor image.

    Args:
        library: Rasterizer name accepted by :func:`_library_config`.
    """
    pytest.importorskip("isaacsim.sensors.participant")
    pytest.importorskip("isaacsim.sensors.rendered")
    if library == "lite.vk":
        pytest.importorskip("isaacsim.rendering.lite.vk")
    profile = _profile("_step_sensor_rig", "animated", library, native_phases=True, timeout=SENSOR_PROFILE_TIMEOUT)
    updates = re.findall(r"^OVRSTEPDIAG ordinal=(\d+) cache_valid=1 snapshot_due=1 notified=1 ", profile, re.MULTILINE)
    # The initial scene build has no cached snapshot and cannot count as evidence for the fallback.
    assert len(updates) >= 2, profile
    assert "declared=1" not in profile, profile


def _step_rig(variant: str, library: str = "lite.gl") -> None:
    """Step a rig scene with one renderer.

    Args:
        variant: Key of the rig scene in ``RIG_SCENES``.
        library: Renderer library, as :func:`_library_config` takes it.
    """
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(RIG_SCENES[variant])
    try:
        physics_config = PhysicsConfig()
        physics_config.engine = "physx"
        with orchestration.make_simulation(stage.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("physics", make_physics(physics_config), position=1)
            simulation.attach_participant("renderer", _make_renderer(["/Product"], library), position=2)
            for _ in range(8):
                simulation.step(STEP_NS)
            simulation.stop()
    finally:
        stage.close()


@pytest.mark.parametrize("library", ["lite.gl", "lite.vk"])
@pytest.mark.parametrize("variant", list(RIG_SCENES))
def test_a_body_carrying_cameras_lights_and_an_instance_moves_them_directly(variant: str, library: str) -> None:
    """Physics frames of a body that carries a camera, lights and a native instance move them without a scene read.

    Only physics writes each frame, so the simulation certifies it and the provider core declares the journal's bodies
    as its changes. The instance's meshes, whose proxies have no local matrix, then move through direct publication,
    in OpenGL without its mirror.

    Args:
        variant: Key of the rig scene in ``RIG_SCENES``.
        library: Renderer library, as :func:`_step_rig` takes it.
    """
    if library == "lite.vk":
        pytest.importorskip("isaacsim.rendering.lite.vk")
    profile = _profile("_step_rig", variant, library, native_phases=True, verify_worlds=True)
    changes = re.findall(r"^OVRSCENECHANGE ordinal=\d+ mode=(\S+) .* direct=(\d)", profile, re.MULTILINE)
    declared = re.findall(r"^OVRJOURNALWINDOW ordinal=\d+ declared=(\d)", profile, re.MULTILINE)
    assert len(changes) >= 8, changes
    # After the first frame reads the scene, the bodies only move.
    assert changes[2:] == [("transform", "1")] * len(changes[2:]), changes
    assert declared and set(declared) == {"1"}, declared
    # The transform graph's worlds match the stage's on every frame, up to rounding. What each renderer draws from them
    # is compared with a fresh rebuild in test_cameras_and_lights_carried_by_a_body_match_a_full_rebuild.
    deviations = re.findall(r"^OVRNATIVEWORLD .*max-relative=(\S+)", profile, re.MULTILINE)
    assert len(deviations) == len(changes), deviations
    assert max(float(value) for value in deviations) < 1e-12, deviations


@pytest.mark.parametrize(
    "refresh",
    ["none", "before-pause", "while-paused", "then-move-eye", "then-move-body", "move-body-then-refresh"],
)
def test_a_carried_camera_keeps_its_pose_while_physics_is_paused(refresh: str) -> None:
    """Frames with no new physics publication keep rendering a carried camera from the body's last pose.

    Args:
        refresh: When an unrelated geometry edit forces a full scene refresh: never, on the last physics step, or
            while physics is paused. The remaining cases refresh while paused and add an authored edit newer than
            the body's last physics pose: "then-move-eye" raises the camera by one meter relative to the body,
            "then-move-body" then teleports the body, and "move-body-then-refresh" teleports it before the refresh.
            The camera and the cube below it ride the body, so a teleport keeps their depth; a world-fixed overview
            camera checks that the teleport took effect, and a final comparison with a fresh full rebuild checks the
            whole image.
    """
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(OVERVIEW_SCENE)
    try:
        physics_config = PhysicsConfig()
        physics_config.engine = "physx"
        with (
            orchestration.make_simulation(stage.stage_id) as simulation,
            closing(make_local_context(stage.stage_id, Backend.OVSTAGE)) as context,
        ):
            simulation.create()
            simulation.attach_participant("physics", make_physics(physics_config), position=1)
            simulation.attach_participant("lite_gl", _make_renderer(["/Product", "/Overview"]), position=2)
            for _ in range(30):
                simulation.step(STEP_NS)
            if refresh == "before-pause":
                context.write(["/Ground"], "size", [2.0])
                simulation.step(STEP_NS)
            simulation.suspend_participant("physics")
            # While paused the overview sees the body where physics left it, until a teleport moves it.
            paused_overview = stage.read("/OverviewDepth", frame_attribute("/Overview"))[1].numpy()[0][24, 32, 0]
            # The cube's top starts 7.5 m below the fixed camera and has fallen about 1.2 m: physics moved the body,
            # and the camera did not ride it (it would then see the cube 27.5 m away).
            assert 8.0 < paused_overview < 10.0, paused_overview
            expected = 4.0
            teleport = np.eye(4)
            # The cube's top is 2.5 m below the body, so the overview camera 25 m up sees it 17.5 m away.
            teleport[3, :3] = (0.0, 0.0, 10.0)
            teleported = False
            for step in range(5):
                if refresh == "move-body-then-refresh" and step == 1:
                    context.write(["/Rig"], "omni:xform", teleport.reshape(1, 4, 4))
                    teleported = True
                if refresh in ("while-paused", "then-move-eye", "then-move-body") and step == 1:
                    context.write(["/Ground"], "size", [2.0])
                if refresh == "move-body-then-refresh" and step == 2:
                    context.write(["/Ground"], "size", [2.0])
                if refresh == "then-move-body" and step == 3:
                    context.write(["/Rig"], "omni:xform", teleport.reshape(1, 4, 4))
                    teleported = True
                if refresh == "then-move-eye" and step == 3:
                    eye = np.eye(4)
                    eye[3, :3] = (0.0, 0.0, 2.5)
                    context.write(["/Rig/Eye"], "omni:xform", eye.reshape(1, 4, 4))
                    expected = 5.0
                simulation.step(STEP_NS)
                depth = stage.read("/Depth", frame_attribute("/Product"))[1].numpy()[0]
                assert depth[24, 32, 0] == pytest.approx(expected, rel=1e-3), step
                overview = stage.read("/OverviewDepth", frame_attribute("/Overview"))[1].numpy()[0]
                assert overview[24, 32, 0] == pytest.approx(17.5 if teleported else paused_overview, rel=1e-3), step
            simulation.step(STEP_NS)
            journal = _capture_journal_frames(stage)
            simulation.stop()
        _assert_matches_a_fresh_reference(stage, journal)
    finally:
        stage.close()
