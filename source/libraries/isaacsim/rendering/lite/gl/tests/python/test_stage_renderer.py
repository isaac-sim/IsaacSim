# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
"""Local producer publication through the same frame contract used by participants."""

from collections.abc import Iterator

import numpy as np
import pytest
from isaacsim.client.prims import Camera, Prim
from isaacsim.client.prims.render import RenderProduct, RenderVar
from isaacsim.common.exceptions import StatusCode, StatusError
from isaacsim.common.frames import decode_frame_metadata, frame_attribute
from isaacsim.context.local import LocalContext, make_local_context
from isaacsim.rendering import manager

gl = pytest.importorskip("isaacsim.rendering.lite.gl")


def make_config(products: list[str]) -> manager.RendererConfig:
    """Configure an OpenGL renderer.

    Args:
        products: RenderProduct paths to render.

    Returns:
        The renderer configuration.
    """
    config = manager.RendererConfig()
    config.render_products = products
    config.provider_config = gl.GlConfig()
    return config


def make_stage_renderer(stage: LocalContext) -> manager.StageRenderer:
    """Render the viewport product of a context with OpenGL, without a simulation.

    Args:
        stage: Context whose stage to render.

    Returns:
        The stage renderer.
    """
    return manager.StageRenderer(stage.stage_id, make_config(["/Render/ViewportProduct"]))


def define_output(stage: LocalContext, resolution: tuple[int, int] = (32, 24)) -> None:
    """Author the default viewport camera, raw LdrColor RenderVar and RenderProduct.

    Args:
        stage: Context to author.
        resolution: RenderProduct width and height.
    """
    camera = Camera.define(stage, "/ViewportCamera")
    camera.set_local_poses(translations=[0, 0, 7])
    var = RenderVar.define(stage, "/Render/Vars/LdrColor", source_names="LdrColor")
    var.set_data_types("color4f")
    product = RenderProduct.define(stage, "/Render/ViewportProduct")
    product.set_camera_paths("/ViewportCamera")
    product.set_ordered_var_paths([["/Render/Vars/LdrColor"]])
    product.set_resolutions(list(resolution))


def test_direct_render_publication_ordinals_and_retained_storage() -> None:
    """Publish sealed output snapshots and keep the first capture alive across resize and shutdown."""
    stage = make_local_context()
    stage.create()
    define_output(stage, resolution=(32, 24))
    stage.finalize()
    product = "/Render/ViewportProduct"
    variable = "/Render/Vars/LdrColor"
    try:
        with make_stage_renderer(stage) as renderer:
            assert renderer.render() is None
            held = stage.read(variable, frame_attribute(product))
            assert held[1].shape[1:] == (24, 32, 4)
            assert decode_frame_metadata(held[0]).output_ordinal > decode_frame_metadata(held[0]).input_ordinal
            first_pixels = held[1].numpy()[0].copy()
            retained = [held]
            for _ in range(5):
                renderer.render()
                captured = stage.read(variable, frame_attribute(product))
                assert captured[1].ptr not in {frame[1].ptr for frame in retained}
                retained.append(captured)
            Prim(stage, product).set_attribute_values("resolution", np.asarray([[48, 36]], dtype=np.int32))
            renderer.render()
            current = stage.read(variable, frame_attribute(product))
            assert current[1].shape[1:] == (36, 48, 4)
            assert decode_frame_metadata(current[0]).output_ordinal > decode_frame_metadata(held[0]).output_ordinal
            assert decode_frame_metadata(current[0]).input_ordinal >= decode_frame_metadata(held[0]).output_ordinal
            stored = stage.read(variable, frame_attribute(product))
            assert decode_frame_metadata(stored[0]).output_ordinal == decode_frame_metadata(current[0]).output_ordinal
            assert np.array_equal(held[1].numpy()[0], first_pixels)
        for frame in retained:
            assert np.array_equal(frame[1].numpy()[0], first_pixels)
    finally:
        stage.close()
    assert np.array_equal(held[1].numpy()[0], first_pixels)
    with pytest.raises(StatusError, match="closed") as closed:
        renderer.render()
    assert closed.value.code == StatusCode.PRECONDITION_FAILED


def test_standalone_renderer_cannot_publish_into_scheduler_timeline() -> None:
    """Standalone rendering must never publish into a timeline owned by orchestration."""
    from isaacsim import simulation as orchestration

    def idle(view: object) -> Iterator[None]:
        """Run without reading or writing anything."""
        while True:
            yield

    stage = make_local_context()
    stage.create()
    define_output(stage, resolution=(8, 8))
    stage.finalize()
    try:
        with make_stage_renderer(stage) as renderer:
            with orchestration.make_simulation(stage.stage_id) as simulation:
                simulation.create()
                # Any scheduled participant makes the scheduler own the timeline. It is not a renderer, since the
                # library attaches one renderer to a stage at a time.
                simulation.attach_participant("idle", orchestration.PythonParticipant(idle), position=1)
                # The scheduler still owns its next ordinal.
                stage.write(
                    "/Render/ViewportProduct",
                    "resolution",
                    np.asarray([[16, 16]], dtype=np.int32),
                )
                simulation.step(1_000_000)
                simulation.play()
                with pytest.raises(StatusError, match="exclusive use") as failure:
                    renderer.render()
                assert failure.value.code == StatusCode.PRECONDITION_FAILED
    finally:
        stage.close()


def test_renderer_keeps_its_stage_open_until_closed() -> None:
    """The context cannot free the native stage while a renderer still uses it."""
    context = make_local_context()
    context.create()
    define_output(context, resolution=(8, 8))
    context.finalize()
    try:
        with make_stage_renderer(context) as renderer:
            renderer.render()
            with pytest.raises(StatusError):
                context.close()
            renderer.render()
        context.close()
        assert not context.is_simulating
    finally:
        if context.stage_id != -1:
            context.close()


def test_frame_publications_do_not_hide_subsequent_scene_edits() -> None:
    """Skipping the renderer's own publications must still discover other authors' transforms."""
    from isaacsim.client.prims import Xform
    from isaacsim.client.stage import Stage

    context = make_local_context()
    context.create()
    define_output(context, resolution=(64, 48))
    Stage(context).define_prim("/Cube", "Cube")
    context.finalize()
    try:
        with make_stage_renderer(context) as renderer:
            renderer.render()
            attribute = frame_attribute("/Render/ViewportProduct")
            first = context.read("/Render/Vars/LdrColor", attribute)[1].numpy().copy()
            renderer.render()
            Xform(context, "/Cube").set_world_poses(positions=[20, 0, 0])
            renderer.render()
            moved = context.read("/Render/Vars/LdrColor", attribute)[1].numpy().copy()
            assert not np.array_equal(first, moved)
            Xform(context, "/Cube").set_world_poses(positions=[0, 0, 0])
            renderer.render()
            restored = context.read("/Render/Vars/LdrColor", attribute)[1].numpy()
            np.testing.assert_array_equal(first, restored)
    finally:
        context.close()
