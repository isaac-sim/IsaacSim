# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Render the frames of viewports a client creates, edits and removes while the world plays as a fresh renderer does."""

from __future__ import annotations

from collections.abc import Iterator

import numpy as np
import pytest
from isaacsim.application.host import RendererMode, ViewportSpec, World, attach_viewports
from isaacsim.application.host.impl.world import NativeParticipant
from isaacsim.common.exceptions import StatusError
from isaacsim.common.frames import decode_frame_metadata, frame_attribute
from isaacsim.context.usd import Backend, make_usd_context
from isaacsim.rendering import manager, registration
from isaacsim.simulation import RationalRate
from isaacsim_test import SIMULATION_STAGE_HEADER

# isaacsim.rendering.lite.gl is not a dependency of this group; manager and registration are.
gl = pytest.importorskip("isaacsim.rendering.lite.gl")

RESOLUTION = (64, 48)
INITIAL = ViewportSpec(index=0, product="/Viewers/Initial/Product", camera="/Viewers/Initial/Camera")
PANE = ViewportSpec(index=1, product="/Viewers/Pane/Product", camera="/Viewers/Pane/Camera", resolution=RESOLUTION)
MODE = RendererMode("lite.gl", "OpenGL")


def _viewer(name: str, marker: dict[str, str] | None = None, camera_z: float = 10.0) -> str:
    """Author a viewport subtree: a camera above the origin, its color product, and a marker cube the template carries.

    Args:
        name: Name of the subtree under /Viewers.
        marker: Marker cube attribute values, as USDA value text by name; None for a subtree without a marker.
        camera_z: Height of the camera, which looks down at the origin.

    Returns:
        USDA text of the subtree.
    """
    root = f"/Viewers/{name}"
    marker_text = ""
    if marker is not None:
        values = "".join(f"  {declaration} = {value}\n" for declaration, value in marker.items())
        marker_text = f"""
 def Cube "Marker" {{
  double size = 1
  double3 xformOp:translate = (2, 0, 0)
  uniform token[] xformOpOrder = ["xformOp:translate"]
{values} }}"""
    return f"""
def Scope "{name}" {{
 def Camera "Camera" {{
  double3 xformOp:translate = (0, 0, {camera_z})
  uniform token[] xformOpOrder = ["xformOp:translate"]
 }}
 def RenderProduct "Product" {{
  rel camera = <{root}/Camera>
  rel orderedVars = [<{root}/Product/LdrColor>]
  uniform int2 resolution = ({RESOLUTION[0]}, {RESOLUTION[1]})
  def RenderVar "LdrColor" {{
   uniform string sourceName = "LdrColor"
  }}
 }}{marker_text}
}}"""


# The template's marker is hidden; a clone shows its marker once a client makes it visible.
HIDDEN = {"token visibility": '"invisible"', "color3f[] primvars:displayColor": "[(0, 0, 1)]"}


def _scene(*viewers: str) -> str:
    """Author a red cube under a light, and the viewport subtrees under /Viewers.

    Args:
        *viewers: Viewport subtrees, from :func:`_viewer`.

    Returns:
        USDA text of the root layer.
    """
    return SIMULATION_STAGE_HEADER + f"""def Cube "Cube" {{
 double size = 1
 color3f[] primvars:displayColor = [(1, 0, 0)]
}}
def DistantLight "Light" {{
 float inputs:intensity = 3000
}}
def Scope "Viewers" {{{"".join(viewers)}
}}
"""


@pytest.fixture
def world(request: pytest.FixtureRequest, monkeypatch: pytest.MonkeyPatch) -> Iterator[World]:
    """Open a playing world whose OpenGL renderer renders the initial viewport, with a template for client viewports.

    Args:
        request: Its parameter, when given, is the value of ``OVR_LARGE_SCENE``.
        monkeypatch: Sets ``OVR_LARGE_SCENE`` for the test.

    Yields:
        The open world.
    """
    large = getattr(request, "param", None)
    if large is None:
        monkeypatch.delenv("OVR_LARGE_SCENE", raising=False)
    else:
        monkeypatch.setenv("OVR_LARGE_SCENE", large)
    config = manager.RendererConfig()
    config.render_products = [INITIAL.product]
    config.provider_config = gl.GlConfig()
    config.cpu_readback = True
    config.gpu_presentation = False
    renderer = manager.make_renderer(config)
    opened = World.open(
        _scene(_viewer("Template", HIDDEN), _viewer("Initial")),
        scene="viewport_frames",
        rate=RationalRate(60),
        participants=lambda: [NativeParticipant("viewport", renderer, 100)],
    )
    try:
        attach_viewports(
            opened, renderers={MODE: renderer}, viewport_specs=[INITIAL], viewport_template="/Viewers/Template"
        )
        yield opened
    finally:
        opened.close()


def _step_until(world: World, *pending: object) -> None:
    """Step simulation frames until every future in ``pending`` completed, then raise any of their failures.

    Args:
        world: Playing world.
        *pending: Futures of viewport operations and scene commands.
    """
    for _ in range(20):
        if all(future.done() for future in pending):
            break
        world.step_simulation_frame()
    for future in pending:
        future.result(timeout=5)


def _frame(world: World, spec: ViewportSpec, previous: int) -> tuple[int, np.ndarray]:
    """Return a viewport's newest color frame, once the renderer published one after a previous frame.

    Args:
        world: Playing world.
        spec: Viewport whose product to read.
        previous: Output ordinal of the previous frame read, or 0.

    Returns:
        The frame's output ordinal and its color channels.
    """
    var = f"{spec.product}/LdrColor"
    for _ in range(4):
        try:
            frame = world.published.read(var, frame_attribute(spec.product))
        except StatusError:
            frame = None
        if frame is not None:
            ordinal = decode_frame_metadata(frame[0]).output_ordinal
            if ordinal > previous:
                return ordinal, np.asarray(frame[1].numpy()[0])[..., :3].copy()
        world.step_simulation_frame()
    pytest.fail(f"{spec.product} published no frame after output ordinal {previous}")


def _step_until_removed(world: World, prim: str) -> None:
    """Step simulation frames until a removal the world published took ``prim`` off the stage.

    Args:
        world: Playing world.
        prim: Path of the removed prim.
    """
    for _ in range(20):
        world.step_simulation_frame()
        try:
            world.published.read(prim, "omni:xform")
        except StatusError:
            return
    pytest.fail(f"{prim} is still on the stage")


def _fresh(text: str, products: list[str]) -> dict[str, np.ndarray]:
    """Render a stage authored from ``text`` with a new OpenGL renderer.

    The world's renderer has OpenGL's own settings type, so naming the library through the generic configuration gives
    the reference a renderer of its own rather than a closed one of the world's.

    Args:
        text: USDA text of the stage.
        products: RenderProducts to render.

    Returns:
        The color channels of each product's frame.
    """
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(text)
    try:
        config = manager.RendererConfig()
        config.render_products = products
        config.provider_config = registration.ProviderConfig(gl.GlConfig().library)
        with manager.StageRenderer(stage.stage_id, config) as reference:
            reference.render()
            return {
                product: np.asarray(stage.read(f"{product}/LdrColor", frame_attribute(product))[1].numpy()[0])[
                    ..., :3
                ].copy()
                for product in products
            }
    finally:
        stage.close()


@pytest.mark.parametrize("world", [None, "1"], ids=["automatic", "large_scene"], indirect=True)
def test_a_client_viewport_and_its_edits_render_as_a_fresh_renderer_until_it_is_removed(world: World) -> None:
    """Clone a viewport subtree while the world plays, edit the clone over the next frames, then remove it.

    The clone adds prims to the stage while frames are being rendered; the edits after it change only values of the
    prims it added, which later frames must read as well. Each frame matches what a new renderer renders of a stage
    authored with the same values, also the initial viewport's after the removal.

    Args:
        world: Playing world, under the automatic notification contract of a small or a large scene.
    """
    template = _viewer("Template", HIDDEN)
    initial = _viewer("Initial")
    # A host presents a paused frame before it plays.
    world.step_frame()
    for _ in range(3):
        world.step_simulation_frame()
    previous = {INITIAL.product: 0, PANE.product: 0}

    def check(*viewers: str) -> dict[str, np.ndarray]:
        """Compare the viewports' next frames with a new renderer's frames of a stage authored with ``viewers``."""
        specs = [INITIAL, PANE] if viewers else [INITIAL]
        expected = _fresh(_scene(template, initial, *viewers), [spec.product for spec in specs])
        for spec in specs:
            previous[spec.product], image = _frame(world, spec, previous[spec.product])
            np.testing.assert_allclose(
                image.astype(np.float64), expected[spec.product].astype(np.float64), atol=1.0, err_msg=spec.product
            )
        return expected

    check()
    created = world.create_viewport(PANE)
    _step_until(world, created)
    world.set_render_product_enabled(PANE.product, True)
    marker = "/Viewers/Pane/Marker"
    shown = {**HIDDEN, "token visibility": '"inherited"'}
    green = {**shown, "color3f[] primvars:displayColor": "[(0, 1, 0)]"}
    check(_viewer("Pane", HIDDEN))
    # The clone's marker appears in both viewports, then turns green.
    for attribute, value, marker_values in (
        ("visibility", ["inherited"], shown),
        ("primvars:displayColor", np.array([[0.0, 1.0, 0.0]], dtype=np.float32), green),
    ):
        _step_until(
            world, world.commands.submit(marker, attribute, lambda view, a=attribute, v=value: view.write(marker, a, v))
        )
        check(_viewer("Pane", marker_values))
    # The clone's camera moves closer, so only its viewport's cube grows.
    closer = np.eye(4)
    closer[3, 2] = 6.0
    _step_until(
        world,
        world.commands.submit(
            PANE.camera, "omni:xform", lambda view: view.write(PANE.camera, "omni:xform", closer.reshape(1, 4, 4))
        ),
    )
    expected = check(_viewer("Pane", green, camera_z=6.0))
    assert not np.array_equal(expected[INITIAL.product], expected[PANE.product])
    # The removal takes the marker out of the initial viewport again.
    world.published.read(PANE.camera, "omni:xform")
    world.remove_viewport(PANE)
    _step_until_removed(world, PANE.camera)
    check()
